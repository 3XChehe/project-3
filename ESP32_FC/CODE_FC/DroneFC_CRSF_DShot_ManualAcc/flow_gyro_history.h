#pragma once
#include <stdint.h>
#include <math.h>

struct FlowGyroSample {
  uint64_t time_us;
  float roll_dps;
  float pitch_dps;
  float yaw_dps;
};

class FlowGyroHistory {
 public:
  static const unsigned CAPACITY = 128;
  static const uint64_t MAX_GAP_US = 10000;

  void add(uint64_t time_us, float roll_dps, float pitch_dps, float yaw_dps = 0.0f) {
    if (!isfinite(roll_dps) || !isfinite(pitch_dps) || !isfinite(yaw_dps) ||
        (count_ && time_us <= sample(count_ - 1).time_us)) {
      count_ = 0;
      next_ = 0;
      return;
    }
    samples_[next_] = {time_us, roll_dps, pitch_dps, yaw_dps};
    next_ = (next_ + 1) % CAPACITY;
    if (count_ < CAPACITY) ++count_;
  }

  bool average(uint64_t start_us, uint64_t end_us, float &roll, float &pitch, float &yaw) const {
    if (count_ < 2 || start_us >= end_us || sample(0).time_us > start_us ||
        sample(count_ - 1).time_us < end_us) return false;
    double sum_roll = 0, sum_pitch = 0, sum_yaw = 0;
    uint64_t covered = start_us;
    for (unsigned i = 0; i + 1 < count_ && covered < end_us; ++i) {
      const FlowGyroSample &a = sample(i), &b = sample(i + 1);
      if (b.time_us <= start_us || a.time_us >= end_us) continue;
      if (b.time_us - a.time_us > MAX_GAP_US || a.time_us > covered) return false;
      uint64_t end = b.time_us < end_us ? b.time_us : end_us;
      uint64_t duration = end - covered;
      sum_roll += a.roll_dps * (double)duration;
      sum_pitch += a.pitch_dps * (double)duration;
      sum_yaw += a.yaw_dps * (double)duration;
      covered = end;
    }
    if (covered != end_us) return false;
    roll = (float)(sum_roll / (end_us - start_us));
    pitch = (float)(sum_pitch / (end_us - start_us));
    yaw = (float)(sum_yaw / (end_us - start_us));
    return true;
  }

  bool average(uint64_t start_us, uint64_t end_us, float &roll, float &pitch) const {
    float yaw_dummy = 0.0f;
    return average(start_us, end_us, roll, pitch, yaw_dummy);
  }

 private:
  const FlowGyroSample &sample(unsigned i) const {
    return samples_[(next_ + CAPACITY - count_ + i) % CAPACITY];
  }
  FlowGyroSample samples_[CAPACITY] = {};
  unsigned next_ = 0;
  unsigned count_ = 0;
};
