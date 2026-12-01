#ifndef HORIZONTAL_IMU_FLOW_ESTIMATOR_H
#define HORIZONTAL_IMU_FLOW_ESTIMATOR_H

#include <cmath>
#include <cstdint>

// Experimental: flow timestamps are receive times, not camera exposure times.
namespace horizontal_imu_flow_estimator {

static constexpr double kGravityMps2 = 9.80665;
static constexpr double kFlowGain = 0.2;
static constexpr uint64_t kMaxImuDtUs = 20000;
static constexpr uint64_t kMaxFlowAgeUs = 200000;
static constexpr double kMinAbsCosPitch = 0.01;

enum class Reason {
    waiting_for_flow, acquired, predicted, corrected, duplicate_flow,
    flow_quality, flow_timestamp, flow_nonfinite, invalid_imu, imu_time,
    singular_pitch, flow_timeout, numerical_error
};

struct Imu {
    uint64_t timestamp_us;
    double ax_g, ay_g, az_g; // offsets already applied
    double roll_rad, pitch_rad, q_rad_s, r_rad_s;
};
struct Flow {
    uint64_t timestamp_us; // distinct, strictly increasing parse timestamp
    double body_x_mps, body_y_mps; // body Z velocity assumed zero
    bool quality_ok;
};
struct Status {
    bool valid;
    Reason reason;
    uint64_t flow_age_us; // UINT64_MAX if no accepted flow in this epoch
    uint64_t predictions, flow_seen, flow_accepted, flow_rejected, flow_duplicates, resets;
    double x_m, y_m, vx_mps, vy_mps, yaw_rad;
    double innovation_x_mps, innovation_y_mps; // last accepted correction
};

class Estimator {
public:
    Estimator() { reset(); }
    // Explicit reset clears statistics and the flow timestamp watermark.
    void reset() {
        status_ = Status{};
        status_.reason = Reason::waiting_for_flow;
        status_.flow_age_us = UINT64_MAX;
        have_imu_ = have_flow_id_ = false;
        last_imu_us_ = last_flow_id_ = last_accepted_us_ = 0;
    }
    const Status& status() const { return status_; }

    Status update(const Imu& imu, const Flow* flow = 0) {
        bool fresh = false;
        if (flow) {
            if (!have_flow_id_ || flow->timestamp_us > last_flow_id_) {
                fresh = true; have_flow_id_ = true; last_flow_id_ = flow->timestamp_us;
                ++status_.flow_seen;
            } else {
                ++status_.flow_duplicates;
            }
        }
        if (!imu_finite(imu)) {
            if (fresh) ++status_.flow_rejected;
            invalidate(Reason::invalid_imu); have_imu_ = false; return status_;
        }
        const double sr = std::sin(imu.roll_rad), cr = std::cos(imu.roll_rad);
        const double sp = std::sin(imu.pitch_rad), cp = std::cos(imu.pitch_rad);
        if (std::fabs(cp) < kMinAbsCosPitch) {
            if (fresh) ++status_.flow_rejected;
            invalidate(Reason::singular_pitch); have_imu_ = false; return status_;
        }
        if (have_imu_ && (imu.timestamp_us <= last_imu_us_ ||
                          imu.timestamp_us - last_imu_us_ > kMaxImuDtUs)) {
            if (fresh) ++status_.flow_rejected;
            invalidate(Reason::imu_time); have_imu_ = false; return status_;
        }
        const double dt = have_imu_ ? (imu.timestamp_us - last_imu_us_) * 1e-6 : 0.0;
        have_imu_ = true; last_imu_us_ = imu.timestamp_us;
        if (status_.valid && imu.timestamp_us - last_accepted_us_ > kMaxFlowAgeUs) {
            invalidate(Reason::flow_timeout);
        }
        if (status_.valid) {
            const double yaw_rate = (imu.q_rad_s * sr + imu.r_rad_s * cr) / cp;
            const double yaw = std::remainder(status_.yaw_rad + yaw_rate * dt, 6.28318530717958647692);
            const double cy = std::cos(yaw), sy = std::sin(yaw);
            const double bx = cp * imu.ax_g + sp * sr * imu.ay_g + sp * cr * imu.az_g;
            const double by = cr * imu.ay_g - sr * imu.az_g;
            const double ax = (cy * bx - sy * by) * kGravityMps2;
            const double ay = (sy * bx + cy * by) * kGravityMps2;
            const double x = status_.x_m + status_.vx_mps * dt + 0.5 * ax * dt * dt;
            const double y = status_.y_m + status_.vy_mps * dt + 0.5 * ay * dt * dt;
            const double vx = status_.vx_mps + ax * dt, vy = status_.vy_mps + ay * dt;
            if (!finite(yaw) || !finite(x) || !finite(y) || !finite(vx) || !finite(vy)) {
                if (fresh) ++status_.flow_rejected;
                invalidate(Reason::numerical_error); have_imu_ = false; return status_;
            }
            status_.yaw_rad = yaw; status_.x_m = x; status_.y_m = y;
            status_.vx_mps = vx; status_.vy_mps = vy;
            status_.flow_age_us = imu.timestamp_us - last_accepted_us_;
            status_.reason = Reason::predicted;
            ++status_.predictions;
        }
        if (flow && !fresh) {
            if (status_.valid) status_.reason = Reason::duplicate_flow;
            return status_;
        }
        if (!fresh) return status_;
        Reason rejection = Reason::flow_quality;
        bool ok = flow->quality_ok;
        if (ok && (flow->timestamp_us > imu.timestamp_us ||
                   imu.timestamp_us - flow->timestamp_us > kMaxFlowAgeUs)) {
            ok = false; rejection = Reason::flow_timestamp;
        }
        if (ok && (!finite(flow->body_x_mps) || !finite(flow->body_y_mps))) {
            ok = false; rejection = Reason::flow_nonfinite;
        }
        if (!ok) { ++status_.flow_rejected; status_.reason = rejection; return status_; }
        const double cy = std::cos(status_.yaw_rad), sy = std::sin(status_.yaw_rad);
        const double bx = cp * flow->body_x_mps + sp * sr * flow->body_y_mps;
        const double by = cr * flow->body_y_mps;
        const double fx = cy * bx - sy * by, fy = sy * bx + cy * by;
        const double ix = fx - status_.vx_mps, iy = fy - status_.vy_mps;
        const double vx = status_.valid ? status_.vx_mps + kFlowGain * ix : fx;
        const double vy = status_.valid ? status_.vy_mps + kFlowGain * iy : fy;
        if (!finite(fx) || !finite(fy) || !finite(ix) || !finite(iy) || !finite(vx) || !finite(vy)) {
            ++status_.flow_rejected; invalidate(Reason::numerical_error); have_imu_ = false; return status_;
        }
        const bool acquired = !status_.valid;
        status_.vx_mps = vx; status_.vy_mps = vy;
        status_.innovation_x_mps = ix; status_.innovation_y_mps = iy;
        status_.valid = true; status_.reason = acquired ? Reason::acquired : Reason::corrected;
        last_accepted_us_ = flow->timestamp_us;
        status_.flow_age_us = imu.timestamp_us - last_accepted_us_;
        ++status_.flow_accepted;
        return status_;
    }
private:
    static bool finite(double v) { return std::isfinite(v); }
    static bool imu_finite(const Imu& i) {
        return finite(i.ax_g) && finite(i.ay_g) && finite(i.az_g) &&
               finite(i.roll_rad) && finite(i.pitch_rad) && finite(i.q_rad_s) && finite(i.r_rad_s);
    }
    void invalidate(Reason reason) {
        if (status_.valid) ++status_.resets;
        status_.valid = false; status_.reason = reason; status_.flow_age_us = UINT64_MAX;
        status_.x_m = status_.y_m = status_.vx_mps = status_.vy_mps = status_.yaw_rad = 0.0;
        status_.innovation_x_mps = status_.innovation_y_mps = 0.0;
    }
    Status status_;
    bool have_imu_, have_flow_id_;
    uint64_t last_imu_us_, last_flow_id_, last_accepted_us_;
};
}
#endif
