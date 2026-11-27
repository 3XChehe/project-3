#ifndef POSITION_HOLD_SHADOW_H
#define POSITION_HOLD_SHADOW_H

#include <cmath>
#include <cstdint>

// Body X points forward, Y right; positive yaw rotates X toward Y.
namespace position_hold_shadow {

enum class State { invalid, holding, moving };

struct FlowBody { double forward, right; };
inline FlowBody sensor_to_body(double x, double y) { return FlowBody{-y, x}; }

struct Input {
    bool valid;
    double velocity_x_mps;       // body forward velocity
    double velocity_y_mps;       // body right velocity
    double yaw_rate_rad_s;
    double dt_s;
    double pitch_stick;          // positive commands forward
    double roll_stick;           // positive commands right
    uint8_t flow_quality;        // MTF-01 flow quality (0..255)
};

struct Output {
    double x_m, y_m;
    double target_x_m, target_y_m;
    double yaw_rad;
    double pitch_rad, roll_rad;  // suggested angles only
    State state;
};

class Controller {
public:
    // Tuned for smoother indoor/low-altitude hold without left-right oscillation.
    static constexpr double min_dt_s = 0.001;
    static constexpr double max_dt_s = 0.1;
    static constexpr double stick_deadband = 0.05;
    static constexpr double max_target_speed_mps = 1.0;
    static constexpr double position_gain_per_s = 0.38;
    static constexpr double velocity_gain_rad_per_mps = 0.16;
    static constexpr double velocity_i_gain_rad_per_m = 0.06;
    static constexpr double max_integral_rad = 0.06;
    static constexpr double velocity_lpf_tau_min_s = 0.045;
    static constexpr double velocity_lpf_tau_max_s = 0.09;
    static constexpr double max_angle_rad = 0.12;
    static constexpr double max_slew_rad_s = 0.5;
    static constexpr double max_target_error_m = 2.0;

    Controller() { reset(); }

    void reset() {
        out_ = Output{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, State::invalid};
        has_vel_filt_ = false;
        vel_x_filt_ = 0.0;
        vel_y_filt_ = 0.0;
        pitch_i_rad_ = 0.0;
        roll_i_rad_ = 0.0;
    }

    // Call exactly once per fresh velocity sample. Invalid input clears all
    // history; the next valid sample begins a new local reference frame.
    Output update(const Input& in) {
        if (!in.valid || !finite(in.velocity_x_mps) || !finite(in.velocity_y_mps) ||
            !finite(in.yaw_rate_rad_s) || !finite(in.dt_s) ||
            !finite(in.pitch_stick) || !finite(in.roll_stick) ||
            in.dt_s < min_dt_s || in.dt_s > max_dt_s ||
            std::fabs(in.pitch_stick) > 1.0 || std::fabs(in.roll_stick) > 1.0) {
            reset();
            return out_;
        }

        if (!has_vel_filt_) {
            vel_x_filt_ = in.velocity_x_mps;
            vel_y_filt_ = in.velocity_y_mps;
            has_vel_filt_ = true;
        } else {
            double tau = velocity_lpf_tau_min_s;
            if (in.flow_quality < 100) {
                const double q = in.flow_quality <= 20 ? 20.0 : static_cast<double>(in.flow_quality);
                const double blend = (100.0 - q) / 80.0;
                tau = velocity_lpf_tau_min_s + blend * (velocity_lpf_tau_max_s - velocity_lpf_tau_min_s);
            }
            const double alpha = in.dt_s / (tau + in.dt_s);
            vel_x_filt_ += alpha * (in.velocity_x_mps - vel_x_filt_);
            vel_y_filt_ += alpha * (in.velocity_y_mps - vel_y_filt_);
        }

        const bool was_moving = out_.state == State::moving;
        const bool moving = std::fabs(in.pitch_stick) > stick_deadband ||
                            std::fabs(in.roll_stick) > stick_deadband;
        const double pi = 3.14159265358979323846;
        const double turn = in.yaw_rate_rad_s * in.dt_s;
        if (!finite(turn)) { reset(); return out_; }
        const double mid = std::remainder(out_.yaw_rad + turn * 0.5, 2.0 * pi);
        const double yaw = std::remainder(out_.yaw_rad + turn, 2.0 * pi);
        const double c = std::cos(mid), s = std::sin(mid);
        const double x = out_.x_m + (c * vel_x_filt_ - s * vel_y_filt_) * in.dt_s;
        const double y = out_.y_m + (s * vel_x_filt_ + c * vel_y_filt_) * in.dt_s;
        if (!finite(mid) || !finite(yaw) || !finite(x) || !finite(y)) {
            reset(); return out_;
        }
        out_.x_m = x; out_.y_m = y; out_.yaw_rad = yaw;
        if (moving) {
            const double forward = std::fabs(in.pitch_stick) > stick_deadband ? in.pitch_stick : 0.0;
            const double right = std::fabs(in.roll_stick) > stick_deadband ? in.roll_stick : 0.0;
            out_.target_x_m += (c * forward - s * right) * max_target_speed_mps * in.dt_s;
            out_.target_y_m += (s * forward + c * right) * max_target_speed_mps * in.dt_s;
        } else if (was_moving || out_.state == State::invalid) {
            // Lock the position after integrating the release sample.
            out_.target_x_m = x;
            out_.target_y_m = y;
        }
        double ex = out_.target_x_m - x, ey = out_.target_y_m - y;
        const double distance = std::hypot(ex, ey);
        if (!finite(ex) || !finite(ey) || !finite(distance)) { reset(); return out_; }
        // Bound target displacement too, preventing indefinitely accumulating error.
        if (distance > max_target_error_m) {
            ex *= max_target_error_m / distance;
            ey *= max_target_error_m / distance;
            out_.target_x_m = x + ex; out_.target_y_m = y + ey;
        }
        const double cy = std::cos(yaw), sy = std::sin(yaw);
        double forward_sp = position_gain_per_s * (cy * ex + sy * ey);
        double right_sp = position_gain_per_s * (-sy * ex + cy * ey);
        if (moving) {
            forward_sp += std::fabs(in.pitch_stick) > stick_deadband ? in.pitch_stick * max_target_speed_mps : 0.0;
            right_sp += std::fabs(in.roll_stick) > stick_deadband ? in.roll_stick * max_target_speed_mps : 0.0;
        }
        forward_sp = limit(forward_sp, max_target_speed_mps);
        right_sp = limit(right_sp, max_target_speed_mps);
        const double forward_err = forward_sp - vel_x_filt_;
        const double right_err = right_sp - vel_y_filt_;
        const double pitch_p = velocity_gain_rad_per_mps * forward_err;
        const double roll_p = velocity_gain_rad_per_mps * right_err;
        const double pitch_i_cand = limit(pitch_i_rad_ + velocity_i_gain_rad_per_m * forward_err * in.dt_s, max_integral_rad);
        const double roll_i_cand = limit(roll_i_rad_ + velocity_i_gain_rad_per_m * right_err * in.dt_s, max_integral_rad);
        const double pitch_pre = pitch_p + pitch_i_cand;
        const double roll_pre = roll_p + roll_i_cand;
        if (!((pitch_pre > max_angle_rad && pitch_i_cand > pitch_i_rad_) ||
              (pitch_pre < -max_angle_rad && pitch_i_cand < pitch_i_rad_))) {
            pitch_i_rad_ = pitch_i_cand;
        }
        if (!((roll_pre > max_angle_rad && roll_i_cand > roll_i_rad_) ||
              (roll_pre < -max_angle_rad && roll_i_cand < roll_i_rad_))) {
            roll_i_rad_ = roll_i_cand;
        }
        const double pitch_command = clamp(pitch_p + pitch_i_rad_);
        const double roll_command = clamp(roll_p + roll_i_rad_);
        out_.pitch_rad += limit(pitch_command - out_.pitch_rad, max_slew_rad_s * in.dt_s);
        out_.roll_rad += limit(roll_command - out_.roll_rad, max_slew_rad_s * in.dt_s);
        if (!finite(out_.target_x_m) || !finite(out_.target_y_m) ||
            !finite(out_.pitch_rad) || !finite(out_.roll_rad) ||
            !finite(pitch_i_rad_) || !finite(roll_i_rad_)) { reset(); return out_; }
        out_.state = moving ? State::moving : State::holding;
        return out_;
    }

    Output output() const { return out_; }

private:
    static bool finite(double x) { return std::isfinite(x); }
    static double limit(double x, double bound) {
        return x > bound ? bound : (x < -bound ? -bound : x);
    }
    static double clamp(double x) { return limit(x, max_angle_rad); }
    Output out_;
    bool has_vel_filt_ = false;
    double vel_x_filt_ = 0.0;
    double vel_y_filt_ = 0.0;
    double pitch_i_rad_ = 0.0;
    double roll_i_rad_ = 0.0;
};

}  // namespace position_hold_shadow
#endif
