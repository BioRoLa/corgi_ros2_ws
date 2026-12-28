// The estimator reads beta with the same sign on every leg (CONVENTIONS.md section 3).
#include <random>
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

TEST(StaticInit, FindsTheStillWindowBetweenSettlingAndTrigger) {
    std::deque<Eigen::Vector3f> a, w;
    std::mt19937 rng(1);
    std::normal_distribution<float> noise(0.f, 0.003f);  // about the CX5 gyro at 1 kHz
    const Eigen::Vector3f bias(0.0005f, -0.0004f, 0.0003f);
    for (int k = 0; k < 1500; ++k) {
        Eigen::Vector3f rate = bias + Eigen::Vector3f(noise(rng), noise(rng), noise(rng));
        if (k < 600) rate.x() += 0.02f * std::exp(-k / 200.f) * std::cos(k * 0.02f);  // legs settling
        if (k >= 1350) rate.z() += 0.1f;                                               // nudged by the start
        a.emplace_back(0.f, 0.f, 9.81f);
        w.push_back(rate);
    }
    const auto r = estimation_model::static_init(a, w, 200, 0.001f);
    EXPECT_EQ(r.samples, 200u);
    EXPECT_GE(r.age, 150u);
    EXPECT_LE(r.age, 900u);
    EXPECT_LT((r.bw - bias).norm(), 0.001f);
    // the turn since the window is kept: 0.1 rad/s for 0.15 s
    EXPECT_NEAR(2.0 * std::asin(r.q.z()), 0.015, 0.002);
}

TEST(StaticInit, WithoutASearchTheWholeBufferIsAveraged) {
    std::deque<Eigen::Vector3f> a(200, Eigen::Vector3f(0.f, 0.f, 9.81f)), w;
    for (int k = 0; k < 200; ++k) w.emplace_back(k < 100 ? 0.f : 0.02f, 0.f, 0.f);
    const auto r = estimation_model::static_init(a, w, 200, 0.001f);
    EXPECT_EQ(r.age, 0u);
    EXPECT_NEAR(r.bw.x(), 0.01f, 1e-6f);
    EXPECT_EQ(estimation_model::static_init({}, {}, 200, 0.001f).samples, 0u);
}
