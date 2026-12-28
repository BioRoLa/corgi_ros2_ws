#include <cmath>
#include <gtest/gtest.h>
#include "height_estimator.hpp"

TEST(HeightEstimator, UsesOnlyTheStandingFeet) {
    HeightEstimator h;
    EXPECT_DOUBLE_EQ(h.step({-0.30, -0.10, -0.32, -0.31}, {true, false, true, true}, 0.0, 0.01), 0.31);
}

TEST(HeightEstimator, SpeedErrorDoesNotAccumulate) {
    HeightEstimator h;
    double z = 0.0;
    for (int k = 0; k < 5000; ++k) z = h.step({-0.3, -0.3, -0.3, -0.3}, {true, true, true, true}, 0.02, 0.01);
    EXPECT_NEAR(z, 0.3, 0.0021);  // 2 cm/s off for 50 s: at most speed * tau
}

TEST(HeightEstimator, FollowsTheBodyWithoutLagAndSmoothsJumps) {
    HeightEstimator h;
    for (int k = 1; k <= 300; ++k) {
        const double t = 0.01 * k, z = 0.3 + 0.02 * std::sin(6.0 * t);
        EXPECT_NEAR(h.step({-z, -z, -z, -z}, {true, true, true, true}, 0.12 * std::cos(6.0 * t), 0.01), z, 1.5e-3);
    }
    HeightEstimator j;
    j.step({-0.3, -0.3, -0.3, -0.3}, {true, true, true, true}, 0.0, 0.01);
    EXPECT_LT(j.step({-0.3, -0.3, -0.3, -0.32}, {true, true, true, true}, 0.0, 0.01), 0.301);
}

TEST(HeightEstimator, NoFootDownKeepsIntegrating) {
    HeightEstimator h;
    h.step({-0.3, -0.3, -0.3, -0.3}, {true, true, true, true}, 0.0, 0.01);
    EXPECT_NEAR(h.step({-0.3, -0.3, -0.3, -0.3}, {false, false, false, false}, 0.1, 0.01), 0.301, 1e-12);
}
