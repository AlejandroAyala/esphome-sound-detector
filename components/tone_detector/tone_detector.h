#pragma once
// =============================================================================
//  tone_detector — ESPHome component that listens to the microphone and
//  detects a sustained tone (the intercom's doorbell). See tone_dsp.h for
//  the algorithm.
//
//  Threading model (important so ESPHome is never blocked):
//
//   mic_task (FreeRTOS, priority 23)           ESPHome loop() (main task)
//   ─────────────────────────────────          ───────────────────────────────────
//   callback every ~16 ms, 256 samples     ─►  RingBuffer  ─►  reads 1024-sample
//   ONLY copies bytes (fast, no FFT)           (8 KB)          blocks and runs the FFT
//
//   The microphone callback runs in the microphone's task: running the FFT
//   there could drop I2S audio. Running it in a task of our own would need
//   mutexes to publish states. Running it in loop() (~1–2 ms every 64 ms) is
//   the simplest and safest option: every entity is published from the main
//   thread, as ESPHome expects.
// =============================================================================

#include "esphome/core/automation.h"
#include "esphome/core/component.h"
#include "esphome/core/helpers.h"
#include "esphome/core/preferences.h"

#include "esphome/components/binary_sensor/binary_sensor.h"
#include "esphome/components/button/button.h"
#include "esphome/components/microphone/microphone_source.h"
#include "esphome/components/number/number.h"
#include "esphome/components/ring_buffer/ring_buffer.h"
#include "esphome/components/sensor/sensor.h"

#include "tone_dsp.h"

#include <atomic>
#include <memory>

namespace esphome::tone_detector {

/// Parameters tunable live through `number` entities.
enum class Param : uint8_t {
  MIN_TONALITY = 0,
  VOLUME_FACTOR,
  FREQ_TOLERANCE,
  HITS_REQUIRED,
};

class ToneDetector;

// --- number entity: writes the value into the detector and saves it to flash.
class ToneDetectorNumber : public number::Number, public Parented<ToneDetector> {
 public:
  void set_param(Param param) { this->param_ = param; }
  void set_initial_value(float value) { this->initial_value_ = value; }
  /// Loads the saved (or initial) value and applies it. Called by ToneDetector::setup().
  void restore();

 protected:
  void control(float value) override;

  Param param_{Param::MIN_TONALITY};
  float initial_value_{0};
  ESPPreferenceObject pref_;
};

// --- "Learn" button entity.
class ToneDetectorLearnButton : public button::Button, public Parented<ToneDetector> {
 protected:
  void press_action() override;
};

class ToneDetector : public Component {
 public:
  // ---------------- ESPHome lifecycle ----------------
  void setup() override;
  void loop() override;
  void dump_config() override;
  // After the microphone and preferences are ready.
  float get_setup_priority() const override { return setup_priority::DATA - 1.0f; }

  // ---------------- configuration (from __init__.py) ----------------
  void set_microphone_source(microphone::MicrophoneSource *source) { this->mic_source_ = source; }
  void set_frequency_range(float min_hz, float max_hz) {
    this->min_hz_ = min_hz;
    this->max_hz_ = max_hz;
  }
  void set_cooldown(uint32_t ms) { this->cooldown_ms_ = ms; }
  void set_hold_time(uint32_t ms) { this->hold_ms_ = ms; }
  void set_learn_timeout(uint32_t ms) { this->learn_timeout_ms_ = ms; }
  void set_warmup_blocks(uint32_t n) { this->warmup_blocks_ = n; }

  void set_detected_binary_sensor(binary_sensor::BinarySensor *s) { this->detected_ = s; }
  void set_learned_frequency_sensor(sensor::Sensor *s) { this->learned_sensor_ = s; }
  void add_number(ToneDetectorNumber *n) { this->numbers_.push_back(n); }

  /// Applies a parameter (called by the number entities).
  void set_param(Param param, float value);

  // ---------------- public actions ----------------
  /// Clears the learned frequency and enters learning mode.
  void start_learning();
  bool is_learning() const { return this->learning_; }
  float get_learned_frequency() const { return this->learned_hz_; }

  // ---------------- callbacks for YAML triggers ----------------
  template<typename F> void add_on_mode_change_callback(F &&cb) { this->mode_callbacks_.add(std::forward<F>(cb)); }
  template<typename F> void add_on_learned_callback(F &&cb) { this->learned_callbacks_.add(std::forward<F>(cb)); }

 protected:
  void process_block_();
  void on_tone_confirmed_(float freq_hz, int hits);
  void finish_learning_(float freq_hz);
  void publish_learned_();

  // Audio source (converts to 16 bit / 1 channel for us).
  microphone::MicrophoneSource *mic_source_{nullptr};
  bool mic_started_{false};

  // Bridge between the microphone task and loop().
  std::unique_ptr<ring_buffer::RingBuffer> ring_;
  std::atomic<uint32_t> dropped_chunks_{0};  // written by mic_task, read by loop()
  uint32_t dropped_reported_{0};

  // DSP. ~16 KB of buffers and tables: allocated on the heap in setup().
  std::unique_ptr<BlockAnalyzer> analyzer_;
  HitHistory history_;
  DetectorParams params_;
  int16_t block_[BlockAnalyzer::N];

  float min_hz_{300.0f};
  float max_hz_{4000.0f};
  uint32_t warmup_blocks_{16};  // ~1 s: lets the PDM mic and the noise floor settle
  uint32_t blocks_processed_{0};

  // Learning state.
  bool learning_{false};
  float learned_hz_{0.0f};     // 0 = no frequency
  float previous_hz_{0.0f};    // backup for the learning timeout
  uint32_t learn_started_ms_{0};
  uint32_t learn_timeout_ms_{120000};
  ESPPreferenceObject learned_pref_;

  // Alerts.
  uint32_t cooldown_ms_{30000};
  uint32_t hold_ms_{5000};
  uint32_t last_alert_ms_{0};
  bool alerted_once_{false};
  bool initial_mode_reported_{false};

  // Compute-time statistics (to verify we don't block loop()).
  uint32_t stat_us_sum_{0};
  uint32_t stat_us_max_{0};
  uint32_t stat_blocks_{0};
  uint32_t stat_last_ms_{0};

  // Entities.
  binary_sensor::BinarySensor *detected_{nullptr};
  sensor::Sensor *learned_sensor_{nullptr};
  std::vector<ToneDetectorNumber *> numbers_;

  CallbackManager<void()> mode_callbacks_;
  CallbackManager<void(float)> learned_callbacks_;
};

// --- YAML triggers: on_mode_change / on_learned
class ModeChangeTrigger : public Trigger<> {
 public:
  explicit ModeChangeTrigger(ToneDetector *parent) {
    parent->add_on_mode_change_callback([this]() { this->trigger(); });
  }
};

class LearnedTrigger : public Trigger<float> {
 public:
  explicit LearnedTrigger(ToneDetector *parent) {
    parent->add_on_learned_callback([this](float hz) { this->trigger(hz); });
  }
};

}  // namespace esphome::tone_detector
