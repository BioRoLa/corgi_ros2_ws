// WalkGait contact events: early and late touchdown.
#include <gtest/gtest.h>

#include <array>
#include <functional>
#include <vector>

#include "corgi_walk/walk_gait.hpp"

namespace {

WalkGait make_gait() {
    WalkGait gait(true, 0.0, 100);
    std::array<double, 8> init = gait.get_init_eta(0.3);
    gait.initialize(init.data(), 0.3);
    gait.set_stand_height(0.25);
    gait.set_step_height(0.04);
    gait.set_step_length(0.3);
    gait.set_velocity(0.1);
    return gait;
}

struct Sample {
    std::array<int, 4> swing, stance, searching;
    std::array<double, 4> duty, theta;
};

// Runs n steps; contact(k, gait) gives the contact to report before step k (empty: none).
std::vector<Sample> run(int n, std::function<std::array<bool, 4>(int, WalkGait&)> contact = nullptr) {
    WalkGait gait = make_gait();
    std::vector<Sample> out;
    for (int k = 0; k < n; ++k) {
        if (contact) gait.set_contact(contact(k, gait));
        auto eta = gait.step();
        out.push_back({gait.get_swing_phase(), gait.get_stance(), gait.get_searching(), gait.get_duty(), eta[0]});
    }
    return out;
}

// First step at or after `from` where leg i is in swing (timing only).
int first_swing(const std::vector<Sample>& s, int i, int from = 0) {
    for (int k = from; k < (int)s.size(); ++k) if (s[k].swing[i]) return k;
    return -1;
}
int first_stance(const std::vector<Sample>& s, int i, int from) {
    for (int k = from; k < (int)s.size(); ++k) if (!s[k].swing[i]) return k;
    return -1;
}

}  // namespace

// Leg A (0) swings first. Timing only: 0.2 of a 3 s cycle = 60 steps at 100 Hz.
TEST(ContactEvents, TimingReference) {
    auto ref = run(400);
    int lo = first_swing(ref, 0);
    int td = first_stance(ref, 0, lo);
    EXPECT_NEAR(td - lo, 60, 2);
    for (const auto& s : ref)
        for (int i = 0; i < 4; ++i) EXPECT_EQ(s.stance[i], 1 - s.swing[i]);
}

TEST(ContactEvents, EarlyContactEndsTheSwingAndKeepsTheSchedule) {
    auto ref = run(400);
    const int lo = first_swing(ref, 0);
    const int td = first_stance(ref, 0, lo);
    const int next_lo = first_swing(ref, 0, td);
    const int hit = lo + 42;  // 0.7 of the swing
    auto ev = run(400, [&](int k, WalkGait&) {
        // ground contact for all legs, leg A in the air from lift-off until `hit`
        std::array<bool, 4> c = {true, true, true, true};
        if (k > lo && k < hit) c[0] = false;
        return c;
    });
    // In stance from the contact on, well before the planned touchdown
    EXPECT_EQ(ev[hit].stance[0], 1);
    EXPECT_EQ(ev[hit].swing[0], 0);
    for (int k = hit; k < next_lo; ++k) EXPECT_EQ(ev[k].stance[0], 1) << "step " << k;
    // Lifts off again on the gait's schedule
    EXPECT_EQ(first_swing(ev, 0, hit), next_lo);
}

TEST(ContactEvents, ContactAtLiftOffIsIgnored) {
    auto ref = run(200);
    const int lo = first_swing(ref, 0);
    // Contact reported all the time: the swing runs until early_contact_ratio (0.5).
    auto ev = run(200, [](int, WalkGait&) { return std::array<bool, 4>{true, true, true, true}; });
    const int td = first_stance(ev, 0, lo);
    EXPECT_NEAR(td - lo, 30, 2);
}

TEST(ContactEvents, LateContactSearchesUntilTouchdown) {
    auto ref = run(400);
    const int lo = first_swing(ref, 0);
    const int td = first_stance(ref, 0, lo);
    const int found = td + 20;  // contact 0.2 s after the planned touchdown
    auto ev = run(400, [&](int k, WalkGait&) {
        std::array<bool, 4> c = {true, true, true, true};
        if (k > lo && k < found) c[0] = false;
        return c;
    });
    // Planned touchdown passed: not a stance leg, searching, extending more than the timed gait
    for (int k = td; k < found; ++k) {
        EXPECT_EQ(ev[k].stance[0], 0) << "step " << k;
        EXPECT_EQ(ev[k].searching[0], 1) << "step " << k;
    }
    EXPECT_GT(ev[found - 1].theta[0], ref[found - 1].theta[0] + 0.05);
    // Touchdown at contact
    EXPECT_EQ(ev[found].stance[0], 1);
    EXPECT_EQ(ev[found].searching[0], 0);
    // The other legs are untouched by leg A's search
    for (int k = 0; k < found; ++k)
        for (int i = 1; i < 4; ++i) EXPECT_EQ(ev[k].swing[i], ref[k].swing[i]);
}

TEST(ContactEvents, StanceStartsFromTheMeasuredPose) {
    WalkGait ref_gait = make_gait();
    std::vector<std::array<std::array<double, 4>, 2>> ref_eta;
    std::vector<std::array<int, 4>> ref_swing;
    for (int k = 0; k < 200; ++k) { ref_eta.push_back(ref_gait.step()); ref_swing.push_back(ref_gait.get_swing_phase()); }
    int lo = -1;
    for (int k = 0; k < 200 && lo < 0; ++k) if (ref_swing[k][0]) lo = k;
    ASSERT_GE(lo, 0);
    const int hit = lo + 42;
    // The real foot trails its command: report a pose 5 deg more extended than commanded.
    WalkGait gait = make_gait();
    std::array<std::array<double, 4>, 2> last{};
    double measured_theta = 0.0;
    for (int k = 0; k <= hit; ++k) {
        std::array<bool, 4> c = {true, true, true, true};
        if (k > lo && k < hit) c[0] = false;
        auto measured = last;
        measured[0][0] += 5.0 * M_PI / 180.0;
        measured_theta = measured[0][0];
        if (k == 0) gait.set_contact(c); else gait.set_contact(c, measured);
        last = gait.step();
    }
    // Stance from the measured pose: one control step of rolling away from it, not from the command.
    EXPECT_NEAR(last[0][0], measured_theta, 1.0 * M_PI / 180.0);
    EXPECT_EQ(gait.get_stance()[0], 1);
}
