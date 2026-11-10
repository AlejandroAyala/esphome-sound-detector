#include "tone_detector.h"

#include "esphome/core/hal.h"
#include "esphome/core/log.h"

#include <cmath>
#include <new>

namespace esphome::tone_detector {

static const char *const TAG = "tone_detector";

// One block = 1024 16-bit samples = 2048 bytes.
static constexpr size_t BLOCK_BYTES = BlockAnalyzer::N * sizeof(int16_t);
// 4-block RingBuffer (8 KB ≈ 256 ms). Absorbs normal loop pauses (WiFi,
// API, logs). If the loop blocks for longer (e.g. the HTTP POST without
// internet), whole audio chunks are dropped and a warning is logged.
static constexpr size_t RING_BYTES = 4 * BLOCK_BYTES;
// At most 2 blocks per loop() pass: if we fall behind, we catch up
// gradually without hogging the loop (~2–4 ms max).
static constexpr int MAX_BLOCKS_PER_LOOP = 2;
// How often the CPU-time statistics are logged.
static constexpr uint32_t STATS_INTERVAL_MS = 60000;
// Preference key for the learned frequency (changing the suffix invalidates
// what was saved, in case the format ever changes).
static const char *const LEARNED_PREF_KEY = "tone_detector.learned_hz.v1";

// =============================================================================
//  Helper entities
// =============================================================================
void ToneDetectorNumber::restore() {
  // make_entity_preference uses the entity's object_id as the NVS key, so
  // each number gets its own "slot" in flash.
  this->pref_ = this->make_entity_preference<float>();
  float value;
  if (!this->pref_.load(&value) || !std::isfinite(value))
    value = this->initial_value_;
  value = clamp(value, this->traits.get_min_value(), this->traits.get_max_value());
  this->parent_->set_param(this->param_, value);
  this->publish_state(value);
}

void ToneDetectorNumber::control(float value) {
  // Called by ESPHome when the user changes the value (HA or web).
  this->parent_->set_param(this->param_, value);
  this->publish_state(value);
  // save() doesn't write to flash right away: writes are batched per
  // preferences -> flash_write_interval (60 s by default) so moving a
  // slider doesn't wear out the flash.
  this->pref_.save(&value);
}

void ToneDetectorLearnButton::press_action() { this->parent_->start_learning(); }

// =============================================================================
//  ToneDetector
// =============================================================================
void ToneDetector::setup() {
  if (this->mic_source_ == nullptr) {
    ESP_LOGE(TAG, "No microphone source");
    this->mark_failed();
    return;
  }

  // --- DSP: ~16 KB (FFT + window + tables). nothrow: if RAM runs out, mark
  //     the component as failed instead of aborting.
  this->analyzer_.reset(new (std::nothrow) BlockAnalyzer());
  if (!this->analyzer_) {
    ESP_LOGE(TAG, "Out of memory for the analyzer");
    this->mark_failed();
    return;
  }
  uint32_t sample_rate = this->mic_source_->get_audio_stream_info().get_sample_rate();
  if (sample_rate == 0)
    sample_rate = 16000;  // the config validates 16 kHz; this is just a safeguard
  this->analyzer_->configure(static_cast<float>(sample_rate), this->min_hz_, this->max_hz_);

  // --- mic_task → loop() bridge. INTERNAL_FIRST: the ATOM has no PSRAM.
  this->ring_ = ring_buffer::RingBuffer::create(RING_BYTES, ring_buffer::RingBuffer::MemoryPreference::INTERNAL_FIRST);
  if (!this->ring_) {
    ESP_LOGE(TAG, "Could not create the ring buffer");
    this->mark_failed();
    return;
  }

  // --- Parameters: each number restores its saved (or initial) value.
  for (auto *n : this->numbers_)
    n->restore();

  // --- Learned frequency from flash.
  this->learned_pref_ = global_preferences->make_preference<float>(fnv1_hash(LEARNED_PREF_KEY), true);
  float saved = 0.0f;
  if (this->learned_pref_.load(&saved) && std::isfinite(saved) && saved > 0.0f) {
    this->learned_hz_ = saved;
    this->previous_hz_ = saved;
    this->learning_ = false;
    ESP_LOGI(TAG, "Restored learned frequency: %.1f Hz", saved);
  } else {
    // First boot: we don't know what to look for, so start in learning mode.
    this->learning_ = true;
    this->learn_started_ms_ = millis();
    ESP_LOGI(TAG, "No saved frequency: LEARNING mode");
  }
  this->publish_learned_();
  if (this->detected_ != nullptr)
    this->detected_->publish_initial_state(false);

  // --- Microphone callback. It runs in mic_task, NOT in the loop!
  //     We only copy bytes into the ring buffer. No logs, no entities.
  //     write_partial=false: either the whole chunk fits or it's dropped
  //     entirely, so the 2-byte samples never get misaligned.
  this->mic_source_->add_data_callback([this](const std::vector<uint8_t> &data) {
    if (this->ring_->write_without_replacement(data.data(), data.size(), 0, false) == 0)
      this->dropped_chunks_.fetch_add(1, std::memory_order_relaxed);
  });
}

void ToneDetector::loop() {
  // The microphone is started here, not in setup(): start() takes a
  // semaphore that the microphone creates in ITS setup(); by loop() every
  // setup() has run.
  if (!this->mic_started_) {
    this->mic_source_->start();
    this->mic_started_ = true;
    this->stat_last_ms_ = millis();
  }
  // Report the initial mode once (so the YAML can set the LED).
  if (!this->initial_mode_reported_) {
    this->initial_mode_reported_ = true;
    this->mode_callbacks_.call();
  }

  // Audio lost to a slow loop() (normal during the ntfy POST).
  const uint32_t dropped = this->dropped_chunks_.load(std::memory_order_relaxed);
  if (dropped != this->dropped_reported_) {
    ESP_LOGW(TAG, "Dropped %" PRIu32 " audio chunks (loop busy)", dropped - this->dropped_reported_);
    this->dropped_reported_ = dropped;
  }

  // Process the complete blocks available.
  for (int i = 0; i < MAX_BLOCKS_PER_LOOP; i++) {
    if (this->ring_->available() < BLOCK_BYTES)
      break;
    if (this->ring_->read(this->block_, BLOCK_BYTES, 0) != BLOCK_BYTES)
      break;
    const uint32_t t0 = micros();
    this->process_block_();
    const uint32_t dt = micros() - t0;
    this->stat_us_sum_ += dt;
    this->stat_blocks_++;
    if (dt > this->stat_us_max_)
      this->stat_us_max_ = dt;
  }

  const uint32_t now = millis();

  // Learning timeout: if "Learn" was pressed by accident (or the doorbell
  // never rang), go back to the previous frequency. If there never was one,
  // stay in learning mode (nothing to go back to).
  if (this->learning_ && this->learn_timeout_ms_ > 0 && this->previous_hz_ > 0.0f &&
      now - this->learn_started_ms_ > this->learn_timeout_ms_) {
    ESP_LOGW(TAG, "Learning timeout: restoring %.1f Hz", this->previous_hz_);
    this->learning_ = false;
    this->learned_hz_ = this->previous_hz_;
    this->history_.clear();
    this->publish_learned_();
    this->mode_callbacks_.call();
  }

  // CPU statistics: confirms in the log that the FFT doesn't weigh on the loop.
  if (now - this->stat_last_ms_ >= STATS_INTERVAL_MS && this->stat_blocks_ > 0) {
    ESP_LOGD(TAG, "DSP: %" PRIu32 " blocks, %" PRIu32 " us avg, %" PRIu32 " us max; noise=%.5f",
             this->stat_blocks_, this->stat_us_sum_ / this->stat_blocks_, this->stat_us_max_,
             this->analyzer_->noise());
    this->stat_blocks_ = 0;
    this->stat_us_sum_ = 0;
    this->stat_us_max_ = 0;
    this->stat_last_ms_ = now;
  }
}

void ToneDetector::process_block_() {
  this->blocks_processed_++;

  // Warm-up: the first blocks after the PDM mic starts contain transients.
  // Meanwhile, the noise floor tracks the current block (reset_noise → the
  // next analyze() takes it as the reference).
  const bool warming_up = this->blocks_processed_ <= this->warmup_blocks_;
  if (warming_up)
    this->analyzer_->reset_noise();

  const BlockResult r = this->analyzer_->analyze(this->block_, this->params_, this->learned_hz_);
  if (warming_up) {
    this->history_.push(0.0f);
    return;
  }

  // Calibration log: "strong" blocks only (otherwise it'd be 15 lines/s).
  if (r.strong) {
    ESP_LOGD(TAG, "peak=%7.1f Hz  tonality=%.2f  rms=%.5f  noise=%.5f (x%.1f)%s", r.peak_hz, r.tonality, r.rms,
             r.noise, r.noise > 0 ? r.rms / r.noise : 0.0f, r.hit ? "  HIT" : "");
  }

  this->history_.push(r.hit ? r.peak_hz : 0.0f);
  float freq;
  const int hits = this->history_.dominant(this->params_.freq_tolerance, freq);
  if (hits >= this->params_.hits_required)
    this->on_tone_confirmed_(freq, hits);
}

void ToneDetector::on_tone_confirmed_(float freq_hz, int hits) {
  // Empty the history: N fresh hits are needed for another event.
  this->history_.clear();

  if (this->learning_) {
    this->finish_learning_(freq_hz);
    return;
  }

  const uint32_t now = millis();
  if (this->alerted_once_ && now - this->last_alert_ms_ < this->cooldown_ms_) {
    ESP_LOGI(TAG, "Tone %.1f Hz confirmed but in cooldown (%" PRIu32 " s left)", freq_hz,
             (this->cooldown_ms_ - (now - this->last_alert_ms_)) / 1000);
    return;
  }
  this->alerted_once_ = true;
  this->last_alert_ms_ = now;
  ESP_LOGI(TAG, "*** INTERCOM *** %.1f Hz (%d hits)", freq_hz, hits);

  if (this->detected_ != nullptr) {
    this->detected_->publish_state(true);
    // The binary_sensor stays ON for `hold_time`, then returns to OFF.
    // set_timeout runs on ESPHome's scheduler (non-blocking).
    this->set_timeout("hold", this->hold_ms_, [this]() { this->detected_->publish_state(false); });
  }
}

void ToneDetector::finish_learning_(float freq_hz) {
  this->learning_ = false;
  this->learned_hz_ = freq_hz;
  this->previous_hz_ = freq_hz;
  this->learned_pref_.save(&freq_hz);
  // sync(): write to flash NOW, without waiting for flash_write_interval, so
  // a power cut right afterwards doesn't lose what was learned.
  global_preferences->sync();
  ESP_LOGI(TAG, "LEARNED frequency: %.1f Hz (saved to flash)", freq_hz);
  this->publish_learned_();
  this->learned_callbacks_.call(freq_hz);
  this->mode_callbacks_.call();
}

void ToneDetector::start_learning() {
  // Keep the previous one so we can go back to it (timeout). If we were
  // already learning, don't overwrite the backup with 0.
  if (!this->learning_)
    this->previous_hz_ = this->learned_hz_;
  this->learning_ = true;
  // "Clearing" the frequency happens in RAM only: if power is cut while
  // learning, the previous frequency saved in flash is used after reboot.
  this->learned_hz_ = 0.0f;
  this->learn_started_ms_ = millis();
  this->history_.clear();
  ESP_LOGI(TAG, "LEARNING mode: ring the intercom");
  this->publish_learned_();
  this->mode_callbacks_.call();
}

void ToneDetector::publish_learned_() {
  if (this->learned_sensor_ != nullptr)
    this->learned_sensor_->publish_state(this->learned_hz_ > 0.0f ? this->learned_hz_ : NAN);
}

void ToneDetector::set_param(Param param, float value) {
  switch (param) {
    case Param::MIN_TONALITY:
      this->params_.min_tonality = value;
      break;
    case Param::VOLUME_FACTOR:
      this->params_.volume_factor = value;
      break;
    case Param::FREQ_TOLERANCE:
      this->params_.freq_tolerance = value;
      break;
    case Param::HITS_REQUIRED:
      this->params_.hits_required = clamp<int>(static_cast<int>(lroundf(value)), 1, HitHistory::SIZE);
      break;
  }
  ESP_LOGD(TAG, "Parameters: tonality>%.2f, factor=%.1f, tolerance=%.0f Hz, hits=%d", this->params_.min_tonality,
           this->params_.volume_factor, this->params_.freq_tolerance, this->params_.hits_required);
}

void ToneDetector::dump_config() {
  ESP_LOGCONFIG(TAG,
                "Tone detector:\n"
                "  Range: %.0f - %.0f Hz (%.2f Hz/bin)\n"
                "  Minimum tonality: %.2f\n"
                "  Volume factor: %.1f\n"
                "  Tolerance: %.0f Hz\n"
                "  Hits required: %d of %u\n"
                "  Cooldown: %" PRIu32 " ms, ON for %" PRIu32 " ms\n"
                "  Learning timeout: %" PRIu32 " ms\n"
                "  Mode: %s, frequency: %.1f Hz",
                this->min_hz_, this->max_hz_, this->analyzer_ ? this->analyzer_->bin_hz() : 0.0f,
                this->params_.min_tonality, this->params_.volume_factor, this->params_.freq_tolerance,
                this->params_.hits_required, (unsigned) HitHistory::SIZE, this->cooldown_ms_, this->hold_ms_,
                this->learn_timeout_ms_, this->learning_ ? "LEARNING" : "LISTENING", this->learned_hz_);
  LOG_BINARY_SENSOR("  ", "Detected", this->detected_);
  LOG_SENSOR("  ", "Learned frequency", this->learned_sensor_);
  for (auto *n : this->numbers_)
    LOG_NUMBER("  ", "Parameter", n);
}

}  // namespace esphome::tone_detector
