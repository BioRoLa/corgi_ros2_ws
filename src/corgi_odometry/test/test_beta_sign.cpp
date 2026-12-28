// The estimator reads beta with the same sign on every leg (CONVENTIONS.md section 3).
#include <gtest/gtest.h>
#include "general_momentum_observer/DataProcessor.hpp"
#include "kinematic/JointBeta.hpp"

namespace {
DataProcessor::ProcessedData process(bool flipped) {
    corgi_msgs::msg::MotorStateStamped s;
    for (auto *m : {&s.module_a, &s.module_b, &s.module_c, &s.module_d}) {
        m->theta = 1.6; m->beta = 0.3;
        m->velocity_r = 0.5; m->velocity_l = 0.9;
        m->torque_r = 2.0; m->torque_l = 5.0;
    }
    corgi_msgs::msg::ImuStamped imu;
    imu.orientation.w = 1.0;
    DataProcessor p(0.001, 30.0, flipped);
    return p.process_realtime_data({}, {}, imu, s);
}
}  // namespace

TEST(BetaSign, SamePoseGivesSameCoordinatesOnEveryLeg) {
    const auto d = process(false);
    for (int leg = 0; leg < 4; ++leg) {
        EXPECT_DOUBLE_EQ(d.q(4 + 2 * leg), 0.3) << leg;
        EXPECT_DOUBLE_EQ(d.q_dot(4 + 2 * leg), 0.7) << leg;
        EXPECT_DOUBLE_EQ(d.tau(2 * leg), d.tau(0)) << leg;
        EXPECT_DOUBLE_EQ(d.tau(2 * leg + 1), d.tau(1)) << leg;
    }
    EXPECT_GT(std::abs(d.tau(0)), 1.0);
}

TEST(BetaSign, OldRecordingsMirrorOnlyTheRightLegs) {
    const auto n = process(false), o = process(true);
    for (int leg = 0; leg < 4; ++leg) {
        const double s = (leg == 1 || leg == 2) ? -1.0 : 1.0;
        EXPECT_DOUBLE_EQ(o.q(4 + 2 * leg), s * n.q(4 + 2 * leg)) << leg;
        EXPECT_DOUBLE_EQ(o.q_dot(4 + 2 * leg), s * n.q_dot(4 + 2 * leg)) << leg;
        EXPECT_DOUBLE_EQ(o.tau(2 * leg), s * n.tau(2 * leg)) << leg;
        EXPECT_DOUBLE_EQ(o.tau(2 * leg + 1), n.tau(2 * leg + 1)) << leg;  // extension is not mirrored
    }
}

TEST(BetaSign, PitchTurnsEveryLegTheSameWay) {
    for (int leg = 0; leg < 4; ++leg) {
        const auto b = corgi::joint_beta(leg, 0.3f, 0.7f, -0.2f, false);
        EXPECT_FLOAT_EQ(b.beta, 0.3f);
        EXPECT_FLOAT_EQ(b.beta_d, 0.7f);
        EXPECT_FLOAT_EQ(b.contact_beta, 0.1f);
    }
    // Mirrored recordings keep the arithmetic they were tuned with.
    EXPECT_FLOAT_EQ(corgi::joint_beta(1, 0.3f, 0.7f, -0.2f, true).contact_beta, -0.1f);
    EXPECT_FLOAT_EQ(corgi::joint_beta(0, 0.3f, 0.7f, -0.2f, true).contact_beta, 0.1f);
}
