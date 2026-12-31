// Self-contained C++20 Hardware Safety Supervisor for Unitree R1 (Item #12).
// Mirrors RobotControl/execution/safety_guard.py + unitree_sdk2 CycloneDDS 50 Hz loop limits
// so Jetson/Linux deployments can compile & verify the exact same fault-handling state machine.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string_view>

namespace porobottrain::native {

constexpr std::size_t kR1NumJoints = 26;
constexpr double kControlBudgetS = 0.020;       // 50 Hz policy loop
constexpr double kMaxOverrunS = 0.040;          // 2 ticks -> trip to damping
constexpr double kMaxStateAgeS = 0.100;         // stale DDS LowState watchdog
constexpr double kMaxTiltDeg = 25.0;            // roll / pitch abort threshold
constexpr double kSlewArmsHeadRadS = 6.0;       // arms + head slew cap
constexpr double kSlewLegsWaistRadS = 10.0;     // legs + waist slew cap
constexpr int kCycloneDdsQosDepth = 1;          // KEEP_LAST(1) low-latency DDS LowCmd/LowState

struct LowState {
    double timestamp_s{0.0};
    double state_age_s{0.0};
    std::array<double, kR1NumJoints> q{};
    std::array<double, kR1NumJoints> dq{};
    std::array<double, 4> imu_quat{1.0, 0.0, 0.0, 0.0};  // w, x, y, z
};

struct LowCmd {
    std::array<double, kR1NumJoints> q{};
    std::array<double, kR1NumJoints> kp{};
    std::array<double, kR1NumJoints> kd{};
    bool tripped{false};
    std::string_view trip_reason{};
};

struct SupervisorConfig {
    std::array<double, kR1NumJoints> soft_lo{};
    std::array<double, kR1NumJoints> soft_hi{};
    std::array<double, kR1NumJoints> max_slew{};
    std::array<double, kR1NumJoints> effort{};
    std::array<double, kR1NumJoints> trip_kd{};
    double max_state_age_s{kMaxStateAgeS};
    double max_loop_dt_s{kMaxOverrunS};
    double max_tilt_deg{kMaxTiltDeg};
    double effort_frac{1.0};
    bool torque_clip{true};
    bool trip_on_overrun{true};
};

class SafetySupervisor {
public:
    explicit SafetySupervisor(const SupervisorConfig& cfg) : cfg_(cfg) { reset(); }

    void reset() {
        tripped_ = false;
        trip_reason_ = {};
        has_last_ = false;
        last_t_ = 0.0;
        last_target_.fill(0.0);
    }

    bool tripped() const { return tripped_; }
    std::string_view trip_reason() const { return trip_reason_; }

    LowCmd apply(
        const std::array<double, kR1NumJoints>& target_in,
        const LowState& st,
        const std::array<double, kR1NumJoints>& kp_in,
        const std::array<double, kR1NumJoints>& kd_in
    ) {
        LowCmd out{};
        const double dt = has_last_ ? std::max(0.0, st.timestamp_s - last_t_) : 0.0;

        const bool state_finite = all_finite(st.q) && all_finite(st.dq) && all_finite4(st.imu_quat);
        const bool target_finite = all_finite(target_in);
        if (!state_finite) {
            trip("non_finite_state");
        } else if (!target_finite) {
            trip("non_finite_target");
        }

        if (!tripped_ && st.state_age_s > cfg_.max_state_age_s) {
            trip("stale_state");
        }
        if (!tripped_ && cfg_.trip_on_overrun && has_last_ && dt > cfg_.max_loop_dt_s) {
            trip("loop_overrun");
        }
        if (!tripped_ && state_finite) {
            const double tilt = max_roll_pitch_deg(st.imu_quat);
            if (tilt > cfg_.max_tilt_deg) {
                trip("tilt");
            }
        }

        if (tripped_) {
            out.tripped = true;
            out.trip_reason = trip_reason_;
            out.kp.fill(0.0);
            out.kd = cfg_.trip_kd;
            for (std::size_t i = 0; i < kR1NumJoints; ++i) {
                const double safe_q = std::isfinite(st.q[i]) ? st.q[i] : last_target_[i];
                out.q[i] = std::clamp(safe_q, cfg_.soft_lo[i], cfg_.soft_hi[i]);
            }
            last_target_ = out.q;
            last_t_ = st.timestamp_s;
            has_last_ = true;
            return out;
        }

        for (std::size_t i = 0; i < kR1NumJoints; ++i) {
            double q_star = std::clamp(target_in[i], cfg_.soft_lo[i], cfg_.soft_hi[i]);
            const double ref = has_last_ ? last_target_[i] : st.q[i];
            if (has_last_) {
                const double step = cfg_.max_slew[i] * dt;
                q_star = ref + std::clamp(q_star - ref, -step, step);
            }
            if (cfg_.torque_clip && kp_in[i] > 0.0) {
                const double max_err = (cfg_.effort[i] * cfg_.effort_frac) / kp_in[i];
                q_star = st.q[i] + std::clamp(q_star - st.q[i], -max_err, max_err);
                q_star = std::clamp(q_star, cfg_.soft_lo[i], cfg_.soft_hi[i]);
            }
            out.q[i] = q_star;
        }
        out.kp = kp_in;
        out.kd = kd_in;
        last_target_ = out.q;
        last_t_ = st.timestamp_s;
        has_last_ = true;
        return out;
    }

private:
    SupervisorConfig cfg_;
    bool tripped_{false};
    std::string_view trip_reason_{};
    bool has_last_{false};
    double last_t_{0.0};
    std::array<double, kR1NumJoints> last_target_{};

    void trip(std::string_view reason) {
        if (!tripped_) {
            tripped_ = true;
            trip_reason_ = reason;
        }
    }

    static bool all_finite(const std::array<double, kR1NumJoints>& v) {
        return std::all_of(v.begin(), v.end(), [](double x) { return std::isfinite(x); });
    }

    static bool all_finite4(const std::array<double, 4>& v) {
        return std::all_of(v.begin(), v.end(), [](double x) { return std::isfinite(x); });
    }

    static double max_roll_pitch_deg(const std::array<double, 4>& q) {
        const double w = q[0], x = q[1], y = q[2], z = q[3];
        const double roll = std::atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y));
        const double sinp = std::clamp(2.0 * (w * y - z * x), -1.0, 1.0);
        const double pitch = std::asin(sinp);
        constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;
        return std::max(std::abs(roll), std::abs(pitch)) * kRadToDeg;
    }
};

}  // namespace porobottrain::native
