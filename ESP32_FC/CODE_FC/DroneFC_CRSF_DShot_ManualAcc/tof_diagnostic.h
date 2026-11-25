#pragma once
#include <stdint.h>
#include <math.h>

enum TofDiagnosticStatus : uint8_t {
  TOF_WAIT = 0, TOF_CANDIDATE, TOF_STABLE_EXPERIMENTAL, TOF_GAP,
  TOF_INVALID, TOF_JUMP, TOF_STALE
};

enum TofProjectionStatus : uint8_t {
  TOF_PROJECTION_WAIT = 0, TOF_PROJECTION_EXPERIMENTAL,
  TOF_PROJECTION_NO_ATTITUDE, TOF_PROJECTION_TILT
};

struct TofDiagnosticResult {
  uint64_t time_us;
  uint32_t frame_count;
  uint8_t quality;
  uint8_t status;
  float raw_m;
  float median_m;
  float spread_m;
  float projected_m;
  bool projection_available;
  uint8_t projection_status;
};

class TofDiagnostic {
 public:
  static const unsigned WINDOW = 5;
  static const uint64_t MAX_AGE_US = 200000;
  static constexpr float MAX_SPREAD_M = 0.15f;

  void update(uint64_t time_us, uint32_t frame_count, uint32_t errors,
              float distance_m, uint8_t quality, bool sensor_status, uint64_t now_us) {
    if (have_previous_ && frame_count == previous_count_) return;
    bool gap = have_previous_ && (frame_count - previous_count_ != 1 ||
               errors != previous_errors_ || time_us <= previous_time_ ||
               time_us - previous_time_ > MAX_AGE_US);
    previous_count_ = frame_count;
    previous_errors_ = errors;
    previous_time_ = time_us;
    have_previous_ = true;
    result_ = {};
    result_.time_us = time_us;
    result_.frame_count = frame_count;
    result_.raw_m = distance_m;
    result_.quality = quality;
    if (gap) {
      count_ = 0;
      result_.status = TOF_GAP;
      return;
    }
    if (!time_us || time_us > now_us || now_us - time_us > MAX_AGE_US ||
        !isfinite(distance_m) || distance_m < 0.01f || distance_m > 8.0f ||
        !quality || !sensor_status) {
      count_ = 0;
      result_.status = TOF_INVALID;
      return;
    }
    if (count_ == WINDOW && fabsf(distance_m - median()) > MAX_SPREAD_M) {
      count_ = 0;
      values_[count_++] = distance_m;
      result_.median_m = distance_m;
      result_.status = TOF_JUMP;
      return;
    }
    if (count_ < WINDOW) values_[count_++] = distance_m;
    else {
      for (unsigned i = 1; i < WINDOW; ++i) values_[i - 1] = values_[i];
      values_[WINDOW - 1] = distance_m;
    }
    float lo = values_[0], hi = values_[0];
    for (unsigned i = 1; i < count_; ++i) {
      if (values_[i] < lo) lo = values_[i];
      if (values_[i] > hi) hi = values_[i];
    }
    result_.median_m = median();
    result_.spread_m = hi - lo;
    result_.status = count_ == WINDOW && result_.spread_m <= MAX_SPREAD_M ?
                     TOF_STABLE_EXPERIMENTAL : TOF_CANDIDATE;
  }

  void project(float roll_deg, float pitch_deg, bool attitude_available) {
    result_.projection_available = false;
    result_.projection_status = TOF_PROJECTION_WAIT;
    if (result_.status != TOF_STABLE_EXPERIMENTAL) return;
    if (!attitude_available || !isfinite(roll_deg) || !isfinite(pitch_deg)) {
      result_.projection_status = TOF_PROJECTION_NO_ATTITUDE;
      return;
    }
    if (fabsf(roll_deg) > 25.0f || fabsf(pitch_deg) > 25.0f) {
      result_.projection_status = TOF_PROJECTION_TILT;
      return;
    }
    const float rad = 0.017453292519943295f;
    result_.projected_m = result_.median_m * cosf(roll_deg * rad) * cosf(pitch_deg * rad);
    result_.projection_available = isfinite(result_.projected_m);
    result_.projection_status = result_.projection_available ? TOF_PROJECTION_EXPERIMENTAL : TOF_PROJECTION_NO_ATTITUDE;
  }

  void gap() {
    count_ = 0;
    have_previous_ = false;
    result_.status = TOF_GAP;
    result_.projection_available = false;
    result_.projection_status = TOF_PROJECTION_WAIT;
  }

  void expire(uint64_t now_us) {
    if (result_.time_us && (now_us < result_.time_us || now_us - result_.time_us > MAX_AGE_US)) {
      result_.status = TOF_STALE;
      result_.projection_available = false;
      result_.projection_status = TOF_PROJECTION_WAIT;
      count_ = 0;
    }
  }

  const TofDiagnosticResult &result() const { return result_; }

 private:
  float median() const {
    float sorted[WINDOW];
    for (unsigned i = 0; i < count_; ++i) {
      sorted[i] = values_[i];
      unsigned j = i;
      while (j && sorted[j - 1] > sorted[j]) {
        float tmp = sorted[j - 1]; sorted[j - 1] = sorted[j]; sorted[j] = tmp; --j;
      }
    }
    return sorted[count_ / 2];
  }
  float values_[WINDOW] = {};
  unsigned count_ = 0;
  uint64_t previous_time_ = 0;
  uint32_t previous_count_ = 0;
  uint32_t previous_errors_ = 0;
  bool have_previous_ = false;
  TofDiagnosticResult result_ = {};
};

struct TofAttitudeSample {
  uint64_t time_us;
  float roll_deg, pitch_deg;
};

class TofAttitudeHistory {
 public:
  static const unsigned CAPACITY = 128;
  static const uint64_t MAX_GAP_US = 10000;
  void add(uint64_t time_us, float roll_deg, float pitch_deg) {
    if (!isfinite(roll_deg) || !isfinite(pitch_deg) ||
        (count_ && time_us <= sample(count_ - 1).time_us)) {
      count_ = 0; next_ = 0; return;
    }
    samples_[next_] = {time_us, roll_deg, pitch_deg};
    next_ = (next_ + 1) % CAPACITY;
    if (count_ < CAPACITY) ++count_;
  }
  bool at(uint64_t time_us, float &roll_deg, float &pitch_deg) const {
    for (unsigned i = 0; i + 1 < count_; ++i) {
      const TofAttitudeSample &a = sample(i), &b = sample(i + 1);
      if (a.time_us <= time_us && time_us <= b.time_us) {
        if (b.time_us - a.time_us > MAX_GAP_US) return false;
        float t = (float)(time_us - a.time_us) / (float)(b.time_us - a.time_us);
        roll_deg = a.roll_deg + t * (b.roll_deg - a.roll_deg);
        pitch_deg = a.pitch_deg + t * (b.pitch_deg - a.pitch_deg);
        return true;
      }
    }
    return false;
  }
 private:
  const TofAttitudeSample &sample(unsigned i) const {
    return samples_[(next_ + CAPACITY - count_ + i) % CAPACITY];
  }
  TofAttitudeSample samples_[CAPACITY] = {};
  unsigned next_ = 0, count_ = 0;
};
