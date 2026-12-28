// The stored stair plans and their playback (stair_plan.hpp).
#include <gtest/gtest.h>

#include "corgi_walk/stair_plan.hpp"

namespace {
constexpr double kDeg = M_PI / 180.0;
class StoredPlan : public ::testing::TestWithParam<const char*> {
    protected:
        StairPlan plan = load_stair_plan(std::string(PLAN_DIR) + "/" + GetParam());
        LegModel leg{true};
        StairPlanKinematics kin{leg};
};
}  // namespace

TEST_P(StoredPlan, StaysOffTheLegLimitsAndMovesSmoothly) {
    std::array<StairPlanKinematics::Pose, 4> last;
    const int n = 2000;
    for (int k = 0; k <= n; ++k)
        for (int i = 0; i < 4; ++i) {
            const auto q = stair_plan_pose(plan, kin, i, static_cast<double>(k) / n);
            ASSERT_TRUE(std::isfinite(q.theta) && std::isfinite(q.beta) && std::isfinite(q.gamma));
            EXPECT_GT(q.theta, 40 * kDeg);
            EXPECT_LT(q.theta, 154 * kDeg);
            if (k > 0) {  // 350 deg/s
                EXPECT_LT(std::abs(q.theta - last[i].theta) + std::abs(q.beta - last[i].beta), 350 * kDeg * plan.period / n);
                EXPECT_LT(std::abs(q.gamma - last[i].gamma), 350 * kDeg * plan.period / n);
            }
            last[i] = q;
        }
}

TEST_P(StoredPlan, RepeatsOneTreadFurther) {
    for (double phase : {0.0, 0.21, 0.48, 0.77})
        for (int i = 0; i < 4; ++i) {
            const auto a = stair_plan_pose(plan, kin, i, phase), b = stair_plan_pose(plan, kin, i, phase + 3.0);
            EXPECT_NEAR(a.theta, b.theta, 1e-9);
            EXPECT_NEAR(a.beta, b.beta, 1e-9);
            EXPECT_NEAR(b.centre_x - a.centre_x, 3 * plan.tread, 1e-9);
            EXPECT_NEAR(b.centre_z - a.centre_z, 3 * plan.riser, 1e-9);
        }
}

// The leg model puts the bottom of a standing foot on its tread.
TEST_P(StoredPlan, StandingFeetAreOnTheirTreads) {
    for (int k = 0; k < 100; ++k)
        for (int i = 0; i < 4; ++i) {
            const double phase = k / 100.0;
            const auto l = plan.leg(i, phase);
            if (l.swinging) continue;
            const auto b = plan.body(phase);
            const auto hip = StairPlan::hip(b, i);
            const auto q = stair_plan_pose(plan, kin, i, phase);
            leg.contact_map_3d(q.theta, q.beta, q.gamma);
            EXPECT_NEAR(hip[2] + leg.contact_p_3d[2], l.ground, 0.003);
            EXPECT_NEAR(plan.terrain(q.centre_x), l.ground, 1e-9);
        }
}

TEST_P(StoredPlan, StartsWithAllFeetDown) {
    const double phase = stair_plan_start(plan, 0.8);
    EXPECT_NEAR(plan.body(phase).p[0], 0.8 + plan.tread / 4, plan.tread / 2);  // within a gap or two
    for (int i = 0; i < 4; ++i) EXPECT_FALSE(plan.leg(i, phase).swinging);
}

INSTANTIATE_TEST_SUITE_P(Plans, StoredPlan, ::testing::Values("stair_6x30.plan", "stair_7p5x28.plan", "stair_7p5x35.plan", "stair_9x30.plan", "stair_9x25.plan", "stair_12x25.plan"),
                         [](const auto& info) { std::string s = info.param; return s.substr(6, s.find('.') - 6); });

// A wheel skimming the tread catches its edge when the body sags: 9x25 fell with 14 mm.
TEST(StairPlanClearance, FeetSwingWellAboveTheTread) {
    for (const char* name : {"stair_6x30.plan", "stair_7p5x28.plan", "stair_7p5x35.plan", "stair_9x25.plan", "stair_9x30.plan"}) {
        const StairPlan plan = load_stair_plan(std::string(PLAN_DIR) + "/" + name);
        LegModel leg(true);
        const StairPlanKinematics kin(leg);
        for (int i = 0; i < 4; ++i)
            for (double s = 0.6; s < 0.801; s += 0.02) {
                const double phase = plan.lift(i) + s * plan.swing();
                const auto hip = StairPlan::hip(plan.body(phase), i);
                const auto q = stair_plan_pose(plan, kin, i, phase);
                leg.forward(q.theta, 0.0);
                const double c = std::cos(q.beta), d = std::sin(q.beta), hz = q.centre_z + kin.length(q.theta) * c;
                double gap = 1.0;
                for (int k = 0; k < 360; ++k) {
                    const auto r = leg.rim_point(-180.0 + k);
                    gap = std::min(gap, hz + r[0] * d + r[1] * c - plan.terrain(hip[0] + r[0] * c - r[1] * d));
                }
                EXPECT_GT(gap, 0.022) << name << " leg " << i << " s " << s;
            }
    }
}

// 7.5x28 fell when leg A, carrying the body, rolled against the next riser.
TEST(StairPlanClearance, StandingWheelsKeepOffTheNextStair) {
    for (const char* name : {"stair_6x30.plan", "stair_7p5x28.plan", "stair_9x25.plan"}) {
        const StairPlan plan = load_stair_plan(std::string(PLAN_DIR) + "/" + name);
        LegModel leg(true);
        const StairPlanKinematics kin(leg);
        for (int i = 0; i < 4; ++i) {
            double least = 1.0;
            for (double phase = 0.0; phase < 1.0; phase += 0.005) {
                const auto l = plan.leg(i, phase);
                if (l.swinging) continue;
                const auto hip = StairPlan::hip(plan.body(phase), i);
                const auto q = stair_plan_pose(plan, kin, i, phase);
                leg.forward(q.theta, 0.0);
                const double c = std::cos(q.beta), d = std::sin(q.beta), hz = q.centre_z + kin.length(q.theta) * c;
                for (int k = 0; k < 360; ++k) {
                    const auto r = leg.rim_point(-180.0 + k);
                    const double ahead = std::round(l.ground / plan.riser) * plan.tread - (hip[0] + r[0] * c - r[1] * d);
                    const double above = hz + r[0] * d + r[1] * c - l.ground - plan.riser;
                    least = std::min(least, std::max(ahead, above) > 0.0 ? std::hypot(std::max(ahead, 0.0), std::max(above, 0.0)) : std::max(ahead, above));
                }
            }
            // The planner asks for 12 mm (soft) and samples the rim every 7.5 deg, a few
            // mm coarser than here. The plan that fell had 2 mm (A) and -1 mm (D).
            EXPECT_GT(least, 0.003) << name << " leg " << i;
        }
    }
}

TEST(StairPlanTracker, LandingLegAllowsForTheBodyAndBlends) {
    StairPlanTracker t;
    std::array<double, 2> last{};
    for (int k = 0; k < 200; ++k) {
        t.step({0.01, -0.01}, {-0.02, 0.005}, 0.01);
        const auto d = t.leg(2, k >= 100, 0.01);
        if (k == 99) { EXPECT_NEAR(d[0], 0.02, 1e-4); EXPECT_NEAR(d[1], -0.02, 1e-4); }
        if (k > 0) { EXPECT_LT(std::hypot(d[0] - last[0], d[1] - last[1]), 0.004); }
        last = d;
    }
    EXPECT_NEAR(last[0], -0.02, 1e-9);
    EXPECT_NEAR(last[1], 0.005, 1e-9);
}
