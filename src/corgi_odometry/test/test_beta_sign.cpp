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

#include "sim/EncoderRates.hpp"

TEST(EncoderRates, SpeedsComeFromTheAngles) {
    sim::EncoderRates r;
    corgi_msgs::msg::MotorStateStamped m;
    corgi_msgs::msg::ImuStamped u;
    u.orientation.w = 1.0;
    m.module_c.theta = 1.0; m.module_c.beta = 3.1410; m.module_c.velocity_l = 9.0;
    EXPECT_FALSE(r.motors(m)); EXPECT_FALSE(r.imu(u));
    m.header.stamp.nanosec = u.header.stamp.nanosec = 1000000;
    m.module_c.theta = 1.001; m.module_c.beta = 3.1440 - 2.0 * M_PI;  // across +-pi
    u.orientation.w = std::cos(0.0005); u.orientation.y = std::sin(0.0005); u.angular_velocity.x = 5.0;
    ASSERT_TRUE(r.motors(m)); ASSERT_TRUE(r.imu(u));
    EXPECT_NEAR(m.module_c.velocity_l, 4.0, 1e-3);  // beta' 3, theta' 1
    EXPECT_NEAR(m.module_c.velocity_r, 2.0, 1e-3);
    EXPECT_NEAR(m.module_a.velocity_l, 0.0, 1e-9);
    EXPECT_NEAR(u.angular_velocity.x, 0.0, 1e-9);
    EXPECT_NEAR(u.angular_velocity.y, 1.0, 1e-6);
    EXPECT_FALSE(r.motors(m));  // the same stamp again
}

#include "es_ekf/StaticInit.hpp"

TEST(StaticInit, MotionJustBeforeTheTriggerDoesNotBecomeBias) {
    std::deque<Eigen::Vector3f> a, w;
    const Eigen::Vector3f bias(0.001f, -0.002f, 0.003f);
    for (int k = 0; k < 200; ++k) { a.emplace_back(0.f, 0.f, 9.81f); w.push_back(bias); }
    for (int k = 0; k < 100; ++k) { a.emplace_back(1.f, 0.f, 9.0f); w.push_back(bias + Eigen::Vector3f(0.5f, 0.f, 0.f)); }
    const auto still = estimation_model::static_init(a, w, 100, 0.001f);
    EXPECT_EQ(still.samples, 200u);
    EXPECT_LT((still.bw - bias).norm(), 1e-5f);
    EXPECT_LT(still.ba.norm(), 1e-4f);
    // ... and the turn it made meanwhile is kept: 0.5 rad/s for 0.1 s
    EXPECT_NEAR(2.0 * std::asin(still.q.x()), 0.05, 1e-4);
    EXPECT_GT((estimation_model::static_init(a, w, 0, 0.001f).bw - bias).norm(), 0.1f);
    EXPECT_EQ(estimation_model::static_init(a, w, 295, 0.001f).samples, 0u);
}
