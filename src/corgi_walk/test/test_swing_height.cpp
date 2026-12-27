// WalkGait::set_swing_height: the blind-stair swing apex.
#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

#include "corgi_walk/walk_gait.hpp"

namespace {

// Theta and beta of every leg over 6 s of walking at 0.1 m/s, 100 Hz, as walk_closed runs it.
std::vector<std::array<std::array<double, 4>, 2>> walk(double swing_height, bool set = true,
                                                       double min_swing_theta = -1.0, double reach_theta = 0.0,
                                                       int* lowered = nullptr) {
    WalkGait gait(true, 0.0, 100);
    if (min_swing_theta >= 0.0) gait.min_swing_theta = min_swing_theta;
    gait.swing_reach_theta = reach_theta;
    gait.stand_height = 0.25;
    gait.step_height = 0.04;
    std::array<double, 8> init = gait.get_init_eta(0.3);
    gait.initialize(init.data(), 0.3);
    gait.set_stand_height(0.25);
    gait.set_step_height(0.04);
    gait.set_step_length(0.3);
    if (set) gait.set_swing_height(swing_height);
    gait.set_velocity(0.1);
    std::vector<std::array<std::array<double, 4>, 2>> out;
    for (int k = 0; k < 600; ++k) out.push_back(gait.step());
    if (lowered) *lowered = gait.apex_lowered;
    return out;
}

// Smallest theta any leg reaches: the leg is shortest at the swing apex.
double min_theta(const std::vector<std::array<std::array<double, 4>, 2>>& traj) {
    double m = 1e9;
    for (const auto& eta : traj)
        for (double t : eta[0]) m = std::min(m, t);
    return m;
}

}  // namespace

TEST(SwingHeight, DefaultLeavesTheGaitUnchanged) {
    const auto unset = walk(0.0, false);
    const auto zero = walk(0.0);
    const auto same = walk(0.04);  // walk_closed's default: swing_height_stair = step_height
    ASSERT_EQ(unset.size(), same.size());
    for (size_t k = 0; k < unset.size(); ++k)
        for (int j = 0; j < 2; ++j)
            for (int i = 0; i < 4; ++i) {
                EXPECT_DOUBLE_EQ(unset[k][j][i], zero[k][j][i]);
                EXPECT_DOUBLE_EQ(unset[k][j][i], same[k][j][i]);
            }
}

TEST(SwingHeight, RaisedApexShortensTheSwingLeg) {
    const double base = min_theta(walk(0.04));
    const double raised = min_theta(walk(0.09));
    EXPECT_LT(raised, base - 0.05);  // rad
}

TEST(SwingHeight, RejectsOutOfReach) {
    WalkGait gait(true, 0.0, 100);
    gait.set_stand_height(0.25);
    EXPECT_THROW(gait.set_swing_height(-0.01), std::runtime_error);
    EXPECT_THROW(gait.set_swing_height(0.11), std::runtime_error);  // > 0.25 - 0.145
    EXPECT_NO_THROW(gait.set_swing_height(0.10));
}

TEST(SwingHeight, SwingStaysOffTheThetaStop) {
    const double stop = 20.0 * M_PI / 180.0;
    EXPECT_LT(min_theta(walk(0.09)), stop);  // default: no limit
    EXPECT_GE(min_theta(walk(0.09, true, stop)), stop - 1e-12);
}

TEST(SwingHeight, ReachLowersAnApexTheLegCannotReach) {
    const double reach = 20.0 * M_PI / 180.0;
    // An apex the leg can reach is left alone (flat walking at the default apex).
    int lowered = -1;
    const auto plain = walk(0.04);
    const auto checked = walk(0.04, true, -1.0, reach, &lowered);
    EXPECT_EQ(lowered, 0);
    for (size_t k = 0; k < plain.size(); ++k)
        for (int j = 0; j < 2; ++j)
            for (int i = 0; i < 4; ++i) EXPECT_DOUBLE_EQ(plain[k][j][i], checked[k][j][i]);
    // A 9 cm apex folds the leg past 20 deg: the planned swing is lowered
    // instead, and no clamp is needed to stay above it.
    EXPECT_LT(min_theta(walk(0.09)), reach);
    const auto lowered_traj = walk(0.09, true, -1.0, reach, &lowered);
    EXPECT_GT(lowered, 0);
    EXPECT_GE(min_theta(lowered_traj), reach - 0.2 * M_PI / 180.0);
}

// Climbing a long 6 cm x 30 cm stair: every swing goes up one tread, so the
// apex is asked for above its own lift-off tread (not above the floor the walk
// started on), and a lowered apex still clears the riser.
TEST(SwingHeight, ApexOnAStairIsAboveTheLiftOffTread) {
    WalkGait gait(true, 0.0, 100);
    gait.swing_reach_theta = 20.0 * M_PI / 180.0;
    gait.stand_height = 0.28;
    gait.step_height = 0.04;
    std::array<double, 8> init = gait.get_init_eta(0.3);
    gait.initialize(init.data(), 0.3);
    gait.set_stand_height(0.28);
    gait.set_step_height(0.04);
    gait.set_step_length(0.3);
    gait.set_velocity(0.1);
    auto terrain = [](double x) { return x < 1.05 ? 0.0 : 0.06 * (std::floor((x - 1.05) / 0.3) + 1.0); };
    auto hips = [](double x) { return x < 0.9 ? 0.0 : 0.2 * (x - 0.9); };  // the risers averaged over a tread
    gait.set_terrain(terrain, hips, {});
    std::array<int, 4> swing{};
    int climbing = 0;
    for (int k = 0; k < 4000; ++k) {
        gait.step();
        const auto now = gait.get_swing_phase();
        for (int i = 0; i < 4; ++i)
            if (now[i] && !swing[i] && gait.body_x() > 2.0) {
                ++climbing;
                EXPECT_LE(gait.planned_apex[i], 0.10 + 1e-9);
                EXPECT_GT(gait.planned_apex[i], 0.06);
            }
        swing = now;
    }
    EXPECT_GT(climbing, 10);
}

// Hips that rise away from the feet (a stair the feet did not get onto) pull the
// stance legs past their reach: the pose holds instead of turning into NaN.
TEST(SwingHeight, StanceBeyondReachHoldsInsteadOfNaN) {
    WalkGait gait(true, 0.0, 100);
    std::array<double, 8> init = gait.get_init_eta(0.3);
    gait.initialize(init.data(), 0.3);
    gait.set_stand_height(0.25);
    gait.set_step_height(0.04);
    gait.set_step_length(0.3);
    gait.set_velocity(0.1);
    gait.set_terrain([](double) { return 0.0; }, [](double x) { return std::max(0.0, 0.6 * (x - 0.3)); }, {});
    for (int k = 0; k < 500; ++k) {
        const auto eta = gait.step();
        for (int i = 0; i < 4; ++i) ASSERT_TRUE(std::isfinite(eta[0][i]) && std::isfinite(eta[1][i])) << "step " << k;
    }
    EXPECT_GT(gait.reach_holds, 0);
}

namespace {
struct Speeds { double peak = 0.0; std::vector<std::array<std::array<double, 4>, 2>> eta; std::vector<std::array<int, 4>> swing; };
Speeds even_walk(double even_speed) {
    WalkGait gait(true, 0.0, 100);
    std::array<double, 8> init = gait.get_init_eta(0.3);
    gait.initialize(init.data(), 0.3);
    gait.set_stand_height(0.25);
    gait.set_step_height(0.04);
    gait.set_step_length(0.3);
    gait.set_velocity(0.1);
    gait.swing_even_speed = even_speed;
    Speeds out;
    for (int k = 0; k < 600; ++k) {
        out.eta.push_back(gait.step());
        out.swing.push_back(gait.get_swing_phase());
        if (k > 0)
            for (int i = 0; i < 4; ++i)
                out.peak = std::max(out.peak, 100.0 * (std::abs(out.eta[k][0][i] - out.eta[k - 1][0][i]) + std::abs(out.eta[k][1][i] - out.eta[k - 1][1][i])));
    }
    return out;
}
}  // namespace

// swing_even_speed: slower motors at the peak, with the same schedule, stance and apex.
TEST(SwingHeight, EvenSpeedLowersThePeakJointSpeed) {
    const auto off = even_walk(0.0), on = even_walk(0.7);
    EXPECT_LT(on.peak, 0.85 * off.peak) << off.peak;
    double lowest_off = 1e9, lowest_on = 1e9;
    for (size_t k = 0; k < off.eta.size(); ++k) {
        EXPECT_EQ(off.swing[k], on.swing[k]);
        for (int i = 0; i < 4; ++i) {
            lowest_off = std::min(lowest_off, off.eta[k][0][i]);
            lowest_on = std::min(lowest_on, on.eta[k][0][i]);
            if (!off.swing[k][i]) {
                EXPECT_NEAR(off.eta[k][0][i], on.eta[k][0][i], 0.01) << "step " << k;
            }
        }
    }
    EXPECT_NEAR(lowest_on, lowest_off, 0.01);
}

// Hip travel of the stance legs per gait cycle, and when each leg swings.
TEST(StanceRate, MovesTheBodyFasterOnTheSameClock) {
    auto run = [](double rate, bool set, std::vector<std::array<int, 4>>& swings) {
        WalkGait gait(true, 0.0, 100);
        gait.stand_height = 0.25;
        gait.step_height = 0.04;
        std::array<double, 8> init = gait.get_init_eta(0.3);
        gait.initialize(init.data(), 0.3);
        gait.set_velocity(0.1);
        if (set) gait.set_stance_rate(rate);
        const double start = gait.body_x();
        for (int k = 0; k < 900; ++k) { // three cycles
            const auto eta = gait.step();
            for (double t : eta[0]) EXPECT_TRUE(std::isfinite(t));
            swings.push_back(gait.get_swing_phase());
        }
        return gait.body_x() - start;
    };
    std::vector<std::array<int, 4>> plain, one, faster;
    const double x0 = run(1.0, false, plain), x1 = run(1.0, true, one), x2 = run(1.2, true, faster);
    EXPECT_DOUBLE_EQ(x0, x1);
    EXPECT_NEAR(x2, 1.2 * x0, 1e-6);
    EXPECT_EQ(plain, one);
    EXPECT_EQ(plain, faster);
}
