#ifndef POSITION_HOLD_STATE_H
#define POSITION_HOLD_STATE_H

#include <stdint.h>

namespace position_hold_state {

enum class State { off, waiting, active, fault };

class StateMachine {
 public:
  static const uint64_t QUALIFY_US = 500000ULL;
  static const uint64_t UNHEALTHY_GRACE_US = 150000ULL;

  State update(bool requested, bool healthy, bool fresh, uint64_t now_us) {
    if (!requested) {
      state_ = State::off;
      timing_ = false;
      unhealthy_since_us_ = 0;
      return state_;
    }
    if (state_ == State::active) {
      if (healthy) {
        unhealthy_since_us_ = 0;
        return state_;
      }
      if (unhealthy_since_us_ == 0 || now_us < unhealthy_since_us_) {
        unhealthy_since_us_ = now_us;
      }
      if (now_us - unhealthy_since_us_ < UNHEALTHY_GRACE_US) {
        return state_;
      }
      state_ = State::fault;
      timing_ = false;
      unhealthy_since_us_ = 0;
      return state_;
    }
    if (state_ == State::fault && !healthy) {
      timing_ = false;
      return state_;
    }

    state_ = State::waiting;
    unhealthy_since_us_ = 0;
    if (!healthy) {
      timing_ = false;
      return state_;
    }
    // A backward clock step (including rollover) restarts qualification.
    if (!timing_ || now_us < last_us_) {
      start_us_ = now_us;
      timing_ = true;
    }
    last_us_ = now_us;
    if (now_us - start_us_ >= QUALIFY_US && fresh) state_ = State::active;
    return state_;
  }

 private:
  State state_ = State::off;
  bool timing_ = false;
  uint64_t start_us_ = 0;
  uint64_t last_us_ = 0;
  uint64_t unhealthy_since_us_ = 0;
};

struct AttitudeCommand {
  float roll;
  float pitch;
};

class AttitudeTransition {
 public:
  void reset() { transitioning_ = false; }

  AttitudeCommand update(bool active, AttitudeCommand manual,
                         AttitudeCommand position, float step) {
    if (!transitioning_ && !active) return manual;
    if (!transitioning_) {
      command_ = manual;
      transitioning_ = true;
    }
    const AttitudeCommand target = active ? position : manual;
    command_.roll = approach(command_.roll, target.roll, step);
    command_.pitch = approach(command_.pitch, target.pitch, step);
    if (!active && command_.roll == target.roll && command_.pitch == target.pitch) {
      transitioning_ = false;
    }
    return command_;
  }

 private:
  static float approach(float value, float target, float step) {
    if (target - value > step) return value + step;
    if (value - target > step) return value - step;
    return target;
  }

  bool transitioning_ = false;
  AttitudeCommand command_ = {0.0f, 0.0f};
};

}  // namespace position_hold_state

#endif  // POSITION_HOLD_STATE_H
