// Fault-injection unit tests for the C++20 Hardware Safety Supervisor (compiled on Linux CI).
#include "safety_supervisor.hpp"

#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>

using namespace porobottrain::native;

static SupervisorConfig make_cfg() {
    SupervisorConfig cfg{};
    cfg.soft_lo.fill(-1.5);
    cfg.soft_hi.fill(1.5);
    cfg.max_slew.fill(kSlewArmsHeadRadS);
    cfg.effort.fill(20.0);
    cfg.trip_kd.fill(4.0);
    return cfg;
}

static bool all_zero(const std::array<double, kR1NumJoints>& v) {
    for (double x : v) {
        if (x != 0.0) return false;
    }
    return true;
}

static bool in_range(const std::array<double, kR1NumJoints>& v, const SupervisorConfig& cfg) {
    for (std::size_t i = 0; i < kR1NumJoints; ++i) {
        if (!std::isfinite(v[i]) || v[i] < cfg.soft_lo[i] - 1e-12 || v[i] > cfg.soft_hi[i] + 1e-12) {
            return false;
        }
    }
    return true;
}

int main() {
    const auto cfg = make_cfg();
    std::array<double, kR1NumJoints> kp{};
    std::array<double, kR1NumJoints> kd{};
    kp.fill(40.0);
    kd.fill(2.0);
    std::array<double, kR1NumJoints> zero_q{};

    // 1. NaN action trips immediately within 1 tick (<= 20 ms) with kp=0
    {
        SafetySupervisor sup(cfg);
        LowState st{};
        auto bad = zero_q;
        bad[3] = std::numeric_limits<double>::quiet_NaN();
        auto cmd = sup.apply(bad, st, kp, kd);
        assert(cmd.tripped && cmd.trip_reason == "non_finite_target");
        assert(all_zero(cmd.kp) && in_range(cmd.q, cfg));
    }

    // 2. Corrupted IMU/encoder state (NaN) trips immediately with finite safe command
    {
        SafetySupervisor sup(cfg);
        LowState st{};
        st.imu_quat[0] = std::numeric_limits<double>::quiet_NaN();
        auto cmd = sup.apply(zero_q, st, kp, kd);
        assert(cmd.tripped && cmd.trip_reason == "non_finite_state");
        assert(all_zero(cmd.kp) && in_range(cmd.q, cfg));
    }

    // 3. Dropped IMU/DDS packet (state_age_s > 0.1 s) trips to damping
    {
        SafetySupervisor sup(cfg);
        LowState st{};
        st.state_age_s = 0.25;
        auto cmd = sup.apply(zero_q, st, kp, kd);
        assert(cmd.tripped && cmd.trip_reason == "stale_state");
        assert(all_zero(cmd.kp) && in_range(cmd.q, cfg));
    }

    // 4. Sudden tilt (> 25 deg) trips to damping
    {
        SafetySupervisor sup(cfg);
        LowState st{};
        const double roll = 35.0 * 3.14159265358979323846 / 180.0;
        st.imu_quat = {std::cos(roll * 0.5), std::sin(roll * 0.5), 0.0, 0.0};
        auto cmd = sup.apply(zero_q, st, kp, kd);
        assert(cmd.tripped && cmd.trip_reason == "tilt");
        assert(all_zero(cmd.kp) && in_range(cmd.q, cfg));
    }

    // 5. Control loop overrun (> 40 ms) trips within 2 ticks
    {
        SafetySupervisor sup(cfg);
        LowState st0{};
        st0.timestamp_s = 1.00;
        auto ok = sup.apply(zero_q, st0, kp, kd);
        assert(!ok.tripped);
        LowState st1{};
        st1.timestamp_s = 1.06;  // 60 ms > 40 ms watchdog
        auto cmd = sup.apply(zero_q, st1, kp, kd);
        assert(cmd.tripped && cmd.trip_reason == "loop_overrun");
        assert(all_zero(cmd.kp) && in_range(cmd.q, cfg));
    }

    std::cout << "CPP20 SAFETY SUPERVISOR FAULT-INJECTION OK (5/5)\n";
    return 0;
}
