#pragma once
// =============================================================================
//  tone_dsp.h — Signal-processing core of the intercom detector.
//
//  This file does NOT depend on ESPHome on purpose: that way it can be
//  compiled and tested on a computer (see tests/test_dsp.cpp) with synthetic
//  signals, and the ESPHome glue (tone_detector.*) stays separate from the math.
//
//  Flow per block of 1024 samples (64 ms at 16 kHz):
//
//    int16 PCM ──► remove DC ──► RMS ──► Hamming window ──► FFT ──► |X[k]|²
//                                 │                                  │
//                                 ▼                                  ▼
//                    strong? (RMS > noise·factor)     peak in [fmin,fmax], tonality
//                                 │                                  │
//                                 └──────────────► hit? ◄────────────┘
//                                                    │
//                                     HitHistory (24 blocks ≈ 1.5 s)
//                                                    │
//                               ≥ N hits around the same frequency?
// =============================================================================

#include <cstddef>
#include <cstdint>

namespace esphome {
namespace tone_detector {

// ---------------------------------------------------------------------------
//  Complex radix-2 FFT, iterative and in-place, fixed size N.
//
//  Why a custom one instead of esp-dsp?
//   - Cost: N=1024 → 5120 butterflies. On the ESP32 (single-precision FPU,
//     240 MHz) that is ~1–2 ms per block; the budget is 64 ms (a new block
//     every 64 ms), i.e. <3 % CPU. esp-dsp (with Xtensa assembly) would be
//     ~4x faster, but that gain doesn't matter here.
//   - Zero dependencies: esp-dsp comes in through the IDF Component Manager
//     and its version/integration with ESPHome changes over time; a ~40-line
//     FFT doesn't break on an update.
//   - It can be tested on the host (the test compares it to a direct DFT).
//   If overlapping blocks or a higher sample rate were ever needed, esp-dsp
//   would be the natural next step.
// ---------------------------------------------------------------------------
class Fft {
 public:
  static constexpr size_t N = 1024;
  static constexpr size_t LOG2N = 10;

  Fft();
  /// Transforms (re, im) in place. Both arrays must have N elements.
  void transform(float *re, float *im) const;

 private:
  // Table of twiddle factors W_N^k = e^{-j2πk/N} for k < N/2, computed once
  // (avoids calling sin/cos inside the loop).
  float cos_[N / 2];
  float sin_[N / 2];
};

/// Live-tunable parameters (they come from the `number` entities).
struct DetectorParams {
  float min_tonality{0.35f};    ///< minimum energy(peak±2)/energy(range)
  float volume_factor{4.0f};    ///< "strong" if RMS > noise × factor
  float freq_tolerance{40.0f};  ///< Hz, for comparing peaks with each other
  int hits_required{8};         ///< matching hits needed within the window
};

/// Result of analyzing one block (useful for logs and tests).
struct BlockResult {
  float rms{0};        ///< RMS of the DC-free block, in full-scale units (0..1)
  float noise{0};      ///< noise floor *before* updating it with this block
  float peak_hz{0};    ///< peak frequency (interpolated)
  float tonality{0};   ///< 0..1
  bool strong{false};  ///< RMS > noise × factor
  bool hit{false};     ///< strong && tonal && (near the learned one, if any)
};

// ---------------------------------------------------------------------------
//  BlockAnalyzer: everything that happens within ONE block, plus the noise
//  floor state (the only thing carried over from one block to the next).
// ---------------------------------------------------------------------------
class BlockAnalyzer {
 public:
  static constexpr size_t N = Fft::N;

  /// Sets the search range. Call before analyze().
  void configure(float sample_rate, float min_hz, float max_hz);

  /// Analyzes N 16-bit PCM samples. `learned_hz` = 0 means "no learned
  /// frequency" (no frequency filtering).
  BlockResult analyze(const int16_t *samples, const DetectorParams &params, float learned_hz);

  /// Forgets the noise floor (re-estimated from the next blocks).
  void reset_noise() { this->noise_valid_ = false; }
  float noise() const { return this->noise_; }
  float bin_hz() const { return this->bin_hz_; }

 private:
  Fft fft_;
  float window_[N];  // precomputed Hamming window
  float re_[N];
  float im_[N];

  float sample_rate_{16000.0f};
  float bin_hz_{16000.0f / N};  // 15.625 Hz per bin at 16 kHz
  size_t k_min_{0};
  size_t k_max_{0};

  float noise_{0};
  bool noise_valid_{false};
};

// ---------------------------------------------------------------------------
//  HitHistory: circular buffer with the frequency of each recent block.
//  A 0 means "this block was not a hit". 24 blocks ≈ 1.5 s.
// ---------------------------------------------------------------------------
class HitHistory {
 public:
  static constexpr size_t SIZE = 24;

  void push(float hz_or_zero);
  void clear();

  /// Finds the "dominant" frequency: the one with the most hits within
  /// ±tolerance. Returns how many hits support it and writes their average
  /// frequency to `freq_out`.
  int dominant(float tolerance, float &freq_out) const;

 private:
  float values_[SIZE]{};
  size_t head_{0};
};

}  // namespace tone_detector
}  // namespace esphome
