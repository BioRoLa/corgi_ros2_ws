// BodySway: body shift that keeps the ZMP inside the support triangle.
#include <gtest/gtest.h>

#include <cmath>

#include "corgi_walk/body_sway.hpp"
#include "corgi_walk/walk_gait.hpp"

namespace {

struct Result { double zmp_margin = 1e9, centre_margin = 1e9, max_shift = 0.0, max_speed = 0.0, max_jump = 0.0, lateral_sum = 0.0; int swings = 0, wrong_velocity = 0; };

// 12 s of WalkGait at 0.1 m/s on flat ground; margins over the single-leg swings after 3 s.
Result walk(double margin) {
    WalkGait gait(true, 0.0, 100);
    auto init = gait.get_init_eta(0.3);
    gait.initialize(init.data(), 0.3);
    gait.set_stand_height(0.25);
    gait.set_step_height(0.04);
    gait.set_step_length(0.3);
    gait.set_velocity(0.1);
    LegModel leg(true);
    BodySway sway;
    sway.margin = margin;
    const std::array<double, 4> y = {0.21, -0.21, -0.21, 0.21};
    Result r;
    BodySway::Shift prev;
    for (int k = 0; k < 1200; ++k) {
        auto eta = gait.step();
        BodySway::Gait g;
        g.body_x = gait.body_x(); g.velocity = 0.1; g.step_length = 0.3; g.swing_time = gait.get_swing_time();
        g.duty = gait.get_duty(); g.swinging = gait.get_swing_phase(); g.foot_y = y; g.roll = gait.stance_roll();
        const auto f = gait.get_footholds();
        for (int i = 0; i < 4; ++i) {
            leg.contact_map_3d(eta[0][i], eta[1][i], 0.0);
            g.contact_x[i] = g.body_x + (i < 2 ? 0.255 : -0.255) + leg.contact_p[0];
            g.foothold_x[i] = f[i][0];
        }
        const auto s = sway.step(g, 0.25, 0.01);
        if (k >= 300) {
            r.max_shift = std::max(r.max_shift, std::hypot(s.position[0], s.position[1]));
            r.max_speed = std::max(r.max_speed, std::hypot(s.velocity[0], s.velocity[1]));
            for (int a = 0; a < 2; ++a) {
                const double step = s.position[a] - prev.position[a];
                r.max_jump = std::max(r.max_jump, std::abs(step));
                if (std::abs(step / 0.01 - 0.5 * (s.velocity[a] + prev.velocity[a])) > 0.03) ++r.wrong_velocity;
            }
            r.lateral_sum += s.position[1];
            std::array<BodySway::Point, 3> t{};
            int down = 0;
            for (int i = 0; i < 4; ++i)
                if (!g.swinging[i]) { if (down < 3) t[down] = {g.contact_x[i] - g.body_x, y[i]}; ++down; }
            if (down == 3) {
                ++r.swings;
                r.zmp_margin = std::min(r.zmp_margin, BodySway::inside(sway.zmp_now(), t));
                r.centre_margin = std::min(r.centre_margin, BodySway::inside({0.0, 0.0}, t));
            }
        }
        prev = s;
    }
    return r;
}

}  // namespace

TEST(BodySway, OffDoesNothing) {
    EXPECT_EQ(walk(0.0).max_shift, 0.0);
}

TEST(BodySway, KeepsTheZmpInsideTheSupportTriangle) {
    const auto r = walk(0.03);
    ASSERT_GT(r.swings, 500);
    EXPECT_LT(r.centre_margin, 0.01);          // straight ahead there is next to no margin
    EXPECT_GT(r.zmp_margin, 0.03 - 1e-6);
}

TEST(BodySway, MovesSmoothlyAndEvenly) {
    const auto r = walk(0.03);
    EXPECT_LT(r.max_shift, 0.04);
    EXPECT_LT(r.max_speed, 0.25);
    EXPECT_LT(r.max_jump, 0.004);
    EXPECT_EQ(r.wrong_velocity, 0);            // the velocity is the derivative of the position
    EXPECT_NEAR(r.lateral_sum / 900.0, 0.0, 0.002);
}

TEST(BodySway, KeepInside) {
    const std::array<BodySway::Point, 3> t = {{{0.0, 0.0}, {1.0, 0.0}, {0.0, 1.0}}};
    EXPECT_NEAR(BodySway::inside(BodySway::keep_inside({-1.0, 0.5}, t, 0.1), t), 0.1, 1e-9);
    const auto same = BodySway::keep_inside({0.2, 0.3}, t, 0.1);
    EXPECT_EQ(same[0], 0.2);
    EXPECT_EQ(same[1], 0.3);
    // Margin larger than the triangle allows: its incentre.
    EXPECT_NEAR(BodySway::inside(BodySway::keep_inside({2.0, 2.0}, t, 5.0), t), 1.0 - std::sqrt(0.5), 1e-9);
}

TEST(MoveHipOverFoot, MatchesTheLegModelOnTheFootArc) {
    LegModel leg(true);
    const double deg = M_PI / 180.0;
    for (double theta : {70.0, 90.0, 120.0})
        for (double beta : {-25.0, 0.0, 25.0})
            for (double dx : {-0.03, 0.0, 0.03})
                for (double dy : {-0.03, 0.0, 0.03}) {
                    const auto a = move_hip_over_foot(leg, {theta * deg, beta * deg, 0.0}, dx, dy, leg.min_theta, leg.max_theta);
                    // LegModel frame: x back, so beta and dx are mirrored. It also moves the
                    // contact across the 1 cm wide tread as the wheel tilts: up to 2 deg.
                    const auto b = leg.move_3d(theta * deg, -beta * deg, 0.0, {-dx, dy, 0.0});
                    EXPECT_NEAR(a[0], b[0], 2.0 * deg) << theta << " " << beta << " " << dx << " " << dy;
                    EXPECT_NEAR(a[1], -b[1], 1.0 * deg) << theta << " " << beta << " " << dx << " " << dy;
                    EXPECT_NEAR(a[2], b[2], 2.0 * deg) << theta << " " << beta << " " << dx << " " << dy;
                }
}

TEST(MoveHipOverFoot, AlwaysGivesAPoseTheLegHas) {
    LegModel leg(true);
    const double deg = M_PI / 180.0;
    for (int theta = 17; theta <= 160; theta += 13)
        for (int beta = -80; beta <= 80; beta += 20)
            for (double dx : {-0.1, 0.0, 0.1})
                for (double dy : {-0.1, 0.0, 0.1}) {
                    const auto q = move_hip_over_foot(leg, {theta * deg, beta * deg, 0.0}, dx, dy, leg.min_theta, leg.max_theta);
                    ASSERT_TRUE(std::isfinite(q[0]) && std::isfinite(q[1]) && std::isfinite(q[2])) << theta << " " << beta;
                    EXPECT_GE(q[0], leg.min_theta - 1e-9);
                    EXPECT_LE(q[0], leg.max_theta + 1e-9);
                }
}

// Climbing with the shift, the commanded poses move no faster than without it.
TEST(MoveHipOverFoot, NoJumpsWhileClimbing) {
    WalkGait gait(true, 0.0, 100);
    auto init = gait.get_init_eta(0.3);
    gait.swing_reach_theta = gait.min_swing_theta = 20.0 * M_PI / 180.0;
    gait.initialize(init.data(), 0.3);
    gait.set_stand_height(0.28);
    gait.set_step_height(0.04);
    gait.set_step_length(0.3);
    gait.set_velocity(0.1);
    gait.set_terrain([](double x) { return x < 1.05 ? 0.0 : 0.06 * (std::floor((x - 1.05) / 0.3) + 1.0); },
                     [](double x) { return x < 0.9 ? 0.0 : 0.2 * (x - 0.9); }, {});
    LegModel leg(true);
    BodySway sway;
    std::array<double, 4> raw{}, moved{};
    double raw_step = 0.0, moved_step = 0.0;
    for (int k = 0; k < 3000; ++k) {
        const auto eta = gait.step();
        const double a = 2.0 * M_PI * k / 150.0;  // 4 cm shift, twice per gait cycle
        for (int i = 0; i < 4; ++i) {
            const double phase = (gait.get_duty()[i] - 1.0) / gait.get_swing_time() + 1.0;
            const double w = sway.leg_share(i, gait.get_swing_phase()[i] == 1, phase, 0.01);
            const auto q = move_hip_over_foot(leg, {eta[0][i], eta[1][i], 0.0}, 0.03 * w * std::cos(a), 0.03 * w * std::sin(a),
                                              leg.min_theta, leg.max_theta);
            if (k > 10) {
                raw_step = std::max(raw_step, std::abs(eta[0][i] - raw[i]));
                moved_step = std::max(moved_step, std::abs(q[0] - moved[i]));
            }
            raw[i] = eta[0][i];
            moved[i] = q[0];
        }
    }
    EXPECT_LT(moved_step, raw_step + 5.0 * M_PI / 180.0) << "without the shift: " << raw_step;
}

// A body that follows only 70 % of the commanded shift, on legs that give.
TEST(SwayTracker, ClosesMostOfTheShortfall) {
    auto shortfall = [](double gain) {
        SwayTracker t;
        t.gain = gain;
        double body = 0.0, cmd = 0.0;
        for (int k = 0; k < 300; ++k) {
            t.step(0.04, body, body, 0.01);
            cmd = t.leg(0, false, 0.01);
            body += (0.7 * cmd - body) * 0.2;
        }
        return 0.04 - body;
    };
    EXPECT_NEAR(shortfall(0.0), 0.012, 1e-4);
    EXPECT_LT(shortfall(2.0), 0.006);
    EXPECT_GT(shortfall(2.0), 0.0);
}

TEST(SwayTracker, ALandingFootAimsForItsTrackWithoutJumps) {
    SwayTracker t;
    t.gain = 2.0;
    double last = 0.0;
    for (int k = 0; k < 200; ++k) {
        t.step(0.03, 0.02, 0.015, 0.01);
        const double now = t.leg(1, k >= 100, 0.01);
        if (k > 60) EXPECT_LT(std::abs(now - last), 0.002);
        last = now;
    }
    EXPECT_NEAR(last, 0.015, 1e-9);
}
