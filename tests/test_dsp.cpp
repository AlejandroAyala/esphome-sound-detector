// Host-side (not on the ESP32) test of the DSP core.
//
//   c++ -std=c++17 -O2 -I components/tone_detector \
//       tests/test_dsp.cpp components/tone_detector/tone_dsp.cpp -o /tmp/test_dsp && /tmp/test_dsp
//
// Checks: FFT vs direct DFT, pure-tone tonality vs noise, peak interpolation,
// and a full noise → doorbell → detection sequence.

#include "tone_dsp.h"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>

using namespace esphome::tone_detector;

static int failures = 0;
#define CHECK(cond, ...)                         \
  do {                                           \
    if (!(cond)) {                               \
      std::printf("  FAIL: " __VA_ARGS__);      \
      std::printf("   [%s:%d]\n", __FILE__, __LINE__); \
      failures++;                                \
    }                                            \
  } while (0)

static constexpr size_t N = BlockAnalyzer::N;
static constexpr float FS = 16000.0f;
static std::mt19937 rng(1234);

// Generates a block: tone (full-scale amplitude) + Gaussian noise + DC.
static std::vector<int16_t> make_block(float freq, float amp, float noise_amp, size_t offset, float dc = 0.0f) {
  std::normal_distribution<float> gauss(0.0f, 1.0f);
  std::vector<int16_t> out(N);
  for (size_t n = 0; n < N; n++) {
    float t = static_cast<float>(offset + n) / FS;
    float x = dc + amp * sinf(2.0f * 3.14159265f * freq * t) + noise_amp * gauss(rng);
    x = std::fmax(-1.0f, std::fmin(1.0f, x));
    out[n] = static_cast<int16_t>(x * 32767.0f);
  }
  return out;
}

static void test_fft_vs_dft() {
  std::printf("FFT vs direct DFT\n");
  static Fft fft;
  std::uniform_real_distribution<float> u(-1.0f, 1.0f);
  std::vector<float> re(N), im(N), x(N);
  for (size_t n = 0; n < N; n++) {
    x[n] = u(rng);
    re[n] = x[n];
    im[n] = 0.0f;
  }
  fft.transform(re.data(), im.data());
  double max_err = 0;
  for (size_t k : {0u, 1u, 7u, 64u, 255u, 511u, 512u, 900u}) {
    double sr = 0, si = 0;
    for (size_t n = 0; n < N; n++) {
      double a = -2.0 * M_PI * static_cast<double>(k * n) / N;
      sr += x[n] * cos(a);
      si += x[n] * sin(a);
    }
    max_err = std::fmax(max_err, std::fabs(sr - re[k]));
    max_err = std::fmax(max_err, std::fabs(si - im[k]));
  }
  std::printf("  max error = %.2e\n", max_err);
  CHECK(max_err < 1e-3, "FFT error %.3e too large\n", max_err);
}

static void test_tone_and_noise() {
  std::printf("Tonality and interpolation\n");
  static BlockAnalyzer an;
  an.configure(FS, 300.0f, 4000.0f);
  DetectorParams p;

  // Tone that does NOT land on an exact bin (1234 Hz = bin 78.98), with DC and noise.
  auto blk = make_block(1234.0f, 0.3f, 0.005f, 0, 0.1f);
  auto r = an.analyze(blk.data(), p, 0);
  std::printf("  tone 1234 Hz → peak %.1f Hz, tonality %.3f, rms %.4f\n", r.peak_hz, r.tonality, r.rms);
  CHECK(std::fabs(r.peak_hz - 1234.0f) < 3.0f, "peak %.1f far from 1234\n", r.peak_hz);
  CHECK(r.tonality > 0.8f, "tonality %.3f too low for a pure tone\n", r.tonality);
  CHECK(std::fabs(r.rms - 0.3f / std::sqrt(2.0f)) < 0.01f, "RMS %.4f (DC not removed properly?)\n", r.rms);

  // Pure white noise.
  an.reset_noise();
  auto nb = make_block(0, 0, 0.1f, 0);
  r = an.analyze(nb.data(), p, 0);
  std::printf("  white noise → tonality %.3f\n", r.tonality);
  CHECK(r.tonality < 0.1f, "tonality %.3f too high for noise\n", r.tonality);
}

// Simulates the component's state machine (without ESPHome).
struct SimResult {
  int detected_block{-1};
  float freq{0};
};
static SimResult simulate(float tone_hz, float learned_hz, int quiet_blocks, int tone_blocks) {
  static BlockAnalyzer an;
  an.configure(FS, 300.0f, 4000.0f);
  HitHistory hist;
  DetectorParams p;
  SimResult res;
  size_t offset = 0;
  for (int b = 0; b < quiet_blocks + tone_blocks; b++, offset += N) {
    const bool tone = b >= quiet_blocks;
    auto blk = make_block(tone ? tone_hz : 0, tone ? 0.05f : 0.0f, 0.002f, offset);
    auto r = an.analyze(blk.data(), p, learned_hz);
    hist.push(r.hit ? r.peak_hz : 0.0f);
    float f;
    int n = hist.dominant(p.freq_tolerance, f);
    if (n >= p.hits_required && res.detected_block < 0) {
      res.detected_block = b - quiet_blocks;
      res.freq = f;
    }
  }
  return res;
}

static void test_sequence() {
  std::printf("Full sequence\n");
  // Learn: no previous frequency, 2100 Hz tone for 1.5 s.
  auto r = simulate(2100.0f, 0.0f, 30, 24);
  std::printf("  learn: detected at tone block %d, f=%.1f Hz\n", r.detected_block, r.freq);
  CHECK(r.detected_block >= 7 && r.detected_block <= 9, "should detect at the 8th block (got %d)\n",
        r.detected_block);
  CHECK(std::fabs(r.freq - 2100.0f) < 3.0f, "learned f %.1f\n", r.freq);

  // Listen with the correct frequency.
  r = simulate(2100.0f, 2101.0f, 30, 24);
  CHECK(r.detected_block >= 0, "did not detect with the learned frequency\n");

  // Listen with a DIFFERENT frequency: must not trigger.
  r = simulate(1500.0f, 2100.0f, 30, 24);
  CHECK(r.detected_block < 0, "triggered on a different frequency\n");

  // Noise only: nothing.
  r = simulate(0.0f, 0.0f, 60, 0);
  CHECK(r.detected_block < 0, "triggered on noise\n");
}

static void bench() {
  static BlockAnalyzer an;
  an.configure(FS, 300.0f, 4000.0f);
  DetectorParams p;
  auto blk = make_block(1000.0f, 0.2f, 0.01f, 0);
  const int iters = 2000;
  auto t0 = std::chrono::steady_clock::now();
  float sink = 0;
  for (int i = 0; i < iters; i++)
    sink += an.analyze(blk.data(), p, 0).tonality;
  auto t1 = std::chrono::steady_clock::now();
  double us = std::chrono::duration<double, std::micro>(t1 - t0).count() / iters;
  std::printf("Benchmark (host): %.1f µs per block (%.0f)\n", us, sink > 0 ? 1.0 : 0.0);
}

int main() {
  test_fft_vs_dft();
  test_tone_and_noise();
  test_sequence();
  bench();
  if (failures) {
    std::printf("\n%d FAILURES\n", failures);
    return 1;
  }
  std::printf("\nAll OK\n");
  return 0;
}
