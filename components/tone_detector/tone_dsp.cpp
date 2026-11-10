#include "tone_dsp.h"

#include <cmath>

namespace esphome {
namespace tone_detector {

static constexpr float PI_F = 3.14159265358979f;

// Minimum noise floor (≈ -100 dBFS). Without it, if the microphone delivers
// digital silence (zeros), the noise would tend to 0 and any whisper would
// count as "strong".
static constexpr float NOISE_MIN = 1e-5f;

// Coefficients of the noise exponential moving average (from the original sketch).
static constexpr float NOISE_KEEP = 0.95f;
static constexpr float NOISE_NEW = 0.05f;

// Width (in bins, on each side) of the "peak zone" used for tonality.
// With a Hamming window the main lobe spans ±2 bins, so ±2 captures almost
// all the energy of a pure tone even when it falls between two bins.
static constexpr int PEAK_HALF_WIDTH = 2;

// =============================================================================
//  FFT
// =============================================================================
Fft::Fft() {
  for (size_t k = 0; k < N / 2; k++) {
    const float angle = 2.0f * PI_F * static_cast<float>(k) / static_cast<float>(N);
    this->cos_[k] = cosf(angle);
    this->sin_[k] = -sinf(angle);  // negative sign: W = e^{-jθ} (forward FFT)
  }
}

void Fft::transform(float *re, float *im) const {
  // 1) Bit-reversal permutation.
  //    The iterative "decimation in time" Cooley-Tukey algorithm needs its
  //    input in this order to produce its output in natural order.
  for (size_t i = 1, j = 0; i < N; i++) {
    size_t bit = N >> 1;
    for (; j & bit; bit >>= 1)
      j ^= bit;
    j ^= bit;
    if (i < j) {
      float t = re[i];
      re[i] = re[j];
      re[j] = t;
      t = im[i];
      im[i] = im[j];
      im[j] = t;
    }
  }

  // 2) log2(N) butterfly stages. Each stage combines pairs of size-len/2
  //    sub-FFTs into size-len FFTs.
  for (size_t len = 2; len <= N; len <<= 1) {
    const size_t half = len >> 1;
    const size_t step = N / len;  // stride through the twiddle table
    for (size_t start = 0; start < N; start += len) {
      for (size_t k = 0; k < half; k++) {
        const float wr = this->cos_[k * step];
        const float wi = this->sin_[k * step];
        const size_t a = start + k;
        const size_t b = a + half;
        // t = W · x[b]  (complex multiplication)
        const float tr = re[b] * wr - im[b] * wi;
        const float ti = re[b] * wi + im[b] * wr;
        // Butterfly: x[a], x[b] = x[a] + t, x[a] - t
        re[b] = re[a] - tr;
        im[b] = im[a] - ti;
        re[a] += tr;
        im[a] += ti;
      }
    }
  }
}

// =============================================================================
//  BlockAnalyzer
// =============================================================================
void BlockAnalyzer::configure(float sample_rate, float min_hz, float max_hz) {
  this->sample_rate_ = sample_rate;
  this->bin_hz_ = sample_rate / static_cast<float>(N);

  // Range of bins to inspect: [ceil(min/bin), floor(max/bin)], limited to
  // the useful half of the spectrum (bins 1 .. N/2-1; bin 0 is DC).
  size_t k_min = static_cast<size_t>(ceilf(min_hz / this->bin_hz_));
  size_t k_max = static_cast<size_t>(floorf(max_hz / this->bin_hz_));
  if (k_min < 1)
    k_min = 1;
  if (k_max > N / 2 - 1)
    k_max = N / 2 - 1;
  if (k_max <= k_min)
    k_max = k_min + 1;
  this->k_min_ = k_min;
  this->k_max_ = k_max;

  // Hamming window: w[n] = 0.54 − 0.46·cos(2πn/(N−1)).
  // Reduces "spectral leakage": without a window, a tone that doesn't land
  // exactly on a bin smears across the whole spectrum and tonality comes out low.
  for (size_t n = 0; n < N; n++) {
    this->window_[n] = 0.54f - 0.46f * cosf(2.0f * PI_F * static_cast<float>(n) / static_cast<float>(N - 1));
  }
  this->noise_valid_ = false;
}

BlockResult BlockAnalyzer::analyze(const int16_t *samples, const DetectorParams &params, float learned_hz) {
  BlockResult r;

  // --- 1) Mean (DC component). Subtracted so it doesn't inflate the RMS or bin 0.
  int32_t sum = 0;  // 1024 · 32767 fits easily in 32 bits
  for (size_t n = 0; n < N; n++)
    sum += samples[n];
  const float mean = static_cast<float>(sum) / static_cast<float>(N);

  // --- 2) RMS (unwindowed, to measure the real loudness) and FFT input
  //        (windowed). Normalized to full scale: ±32768 → ±1.
  constexpr float SCALE = 1.0f / 32768.0f;
  float acc = 0.0f;
  for (size_t n = 0; n < N; n++) {
    const float x = (static_cast<float>(samples[n]) - mean) * SCALE;
    acc += x * x;
    this->re_[n] = x * this->window_[n];
    this->im_[n] = 0.0f;
  }
  r.rms = sqrtf(acc / static_cast<float>(N));

  // --- 3) FFT.
  this->fft_.transform(this->re_, this->im_);

  // --- 4) Power |X[k]|² over the range (plus a 1-bin margin on each side
  //        for interpolation). Stored in re_[] to avoid another 4 KB buffer:
  //        at this point we no longer need the real part.
  const size_t lo = this->k_min_ - 1;  // k_min_ >= 1, so lo >= 0
  const size_t hi = this->k_max_ + 1;  // k_max_ <= N/2-1, so hi <= N/2
  for (size_t k = lo; k <= hi; k++) {
    this->re_[k] = this->re_[k] * this->re_[k] + this->im_[k] * this->im_[k];
  }
  float *power = this->re_;

  float total = 0.0f;
  size_t k_peak = this->k_min_;
  float p_peak = -1.0f;
  for (size_t k = this->k_min_; k <= this->k_max_; k++) {
    total += power[k];
    if (power[k] > p_peak) {
      p_peak = power[k];
      k_peak = k;
    }
  }

  // --- 5) Tonality = energy(peak ± 2 bins) / total energy of the range.
  //        Pure tone → close to 1. White noise → ≈ 0.05.
  float peak_energy = 0.0f;
  {
    const int k0 = static_cast<int>(k_peak);
    for (int k = k0 - PEAK_HALF_WIDTH; k <= k0 + PEAK_HALF_WIDTH; k++) {
      if (k >= static_cast<int>(this->k_min_) && k <= static_cast<int>(this->k_max_))
        peak_energy += power[k];
    }
  }
  r.tonality = total > 0.0f ? peak_energy / total : 0.0f;

  // --- 6) Parabolic peak interpolation (on log-power).
  //        A bin is 15.6 Hz wide; fitting a parabola to the 3 neighboring
  //        bins estimates the frequency within ~1 Hz instead of ±7.8 Hz.
  //        That keeps the learned frequency stable.
  float delta = 0.0f;
  {
    const float eps = 1e-20f;
    const float a = logf(power[k_peak - 1] + eps);
    const float b = logf(power[k_peak] + eps);
    const float c = logf(power[k_peak + 1] + eps);
    const float denom = a - 2.0f * b + c;
    if (denom < 0.0f) {  // only if it's a real maximum (concave parabola)
      delta = 0.5f * (a - c) / denom;
      if (delta > 0.5f)
        delta = 0.5f;
      if (delta < -0.5f)
        delta = -0.5f;
    }
  }
  r.peak_hz = (static_cast<float>(k_peak) + delta) * this->bin_hz_;

  // --- 7) Noise floor and the "strong" decision.
  if (!this->noise_valid_) {
    // First block: no reference yet, so take it as the noise.
    this->noise_ = r.rms > NOISE_MIN ? r.rms : NOISE_MIN;
    this->noise_valid_ = true;
  }
  r.noise = this->noise_;
  r.strong = r.rms > this->noise_ * params.volume_factor;
  if (!r.strong) {
    // Only "normal" blocks update the noise; otherwise the doorbell tone
    // itself would raise the floor and mask itself.
    this->noise_ = NOISE_KEEP * this->noise_ + NOISE_NEW * r.rms;
    if (this->noise_ < NOISE_MIN)
      this->noise_ = NOISE_MIN;
  }

  // --- 8) Hit?
  const bool tonal = r.tonality > params.min_tonality;
  const bool near_learned = learned_hz <= 0.0f || fabsf(r.peak_hz - learned_hz) <= params.freq_tolerance;
  r.hit = r.strong && tonal && near_learned;
  return r;
}

// =============================================================================
//  HitHistory
// =============================================================================
void HitHistory::push(float hz_or_zero) {
  this->values_[this->head_] = hz_or_zero;
  this->head_ = (this->head_ + 1) % SIZE;
}

void HitHistory::clear() {
  for (auto &v : this->values_)
    v = 0.0f;
  this->head_ = 0;
}

int HitHistory::dominant(float tolerance, float &freq_out) const {
  // For each hit, count how many other hits fall within ±tolerance of it.
  // The one with the most "neighbors" defines the dominant frequency; we
  // return the average of those neighbors (more stable than a single value).
  // 24×24 = 576 comparisons: negligible.
  int best_count = 0;
  float best_freq = 0.0f;
  for (size_t i = 0; i < SIZE; i++) {
    const float fi = this->values_[i];
    if (fi <= 0.0f)
      continue;
    int count = 0;
    float sum = 0.0f;
    for (size_t j = 0; j < SIZE; j++) {
      const float fj = this->values_[j];
      if (fj > 0.0f && fabsf(fj - fi) <= tolerance) {
        count++;
        sum += fj;
      }
    }
    if (count > best_count) {
      best_count = count;
      best_freq = sum / static_cast<float>(count);
    }
  }
  freq_out = best_freq;
  return best_count;
}

}  // namespace tone_detector
}  // namespace esphome
