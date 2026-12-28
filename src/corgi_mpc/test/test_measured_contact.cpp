#include <gtest/gtest.h>
#include "measured_contact.hpp"

namespace {
void swing(MeasuredContact &c, int leg) {
    for (int k = 0; k < 20; ++k) c.step(leg, false, false);
}
}  // namespace

TEST(MeasuredContact, LandingLegWaitsForContactThenStaysLoaded) {
    MeasuredContact c;
    swing(c, 1);
    for (int k = 0; k < 5; ++k) {  // late: keep reaching with the stance gains, no force planned
        const auto l = c.step(1, true, false);
        EXPECT_TRUE(l.stance); EXPECT_FALSE(l.loaded);
    }
    EXPECT_TRUE(c.step(1, true, true).loaded);
    for (int k = 0; k < 50; ++k) EXPECT_TRUE(c.step(1, true, false).loaded);  // a light leg must not drop out
}

TEST(MeasuredContact, GivesUpWaiting) {
    MeasuredContact c;
    swing(c, 0);
    int steps = 0;
    while (!c.step(0, true, false).loaded) ASSERT_LT(++steps, 100);
    EXPECT_EQ(steps, MeasuredContact::kWait);
}

TEST(MeasuredContact, StandingLegsAreLoadedFromTheStart) {
    MeasuredContact c;
    for (int leg = 0; leg < 4; ++leg) EXPECT_TRUE(c.step(leg, true, false).loaded);
}

TEST(MeasuredContact, LateReleaseAfterLiftOffIsNotATouchdown) {
    MeasuredContact c;
    c.step(0, true, true);
    for (int k = 0; k < 10; ++k) {
        const auto l = c.step(0, false, true);
        EXPECT_FALSE(l.stance) << k; EXPECT_FALSE(l.loaded) << k;
    }
}

TEST(MeasuredContact, EarlyTouchdownStartsTheStanceAndHolds) {
    MeasuredContact c;
    for (int k = 0; k < 3; ++k) c.step(2, false, true);
    for (int k = 0; k < 20; ++k) EXPECT_FALSE(c.step(2, false, false).stance);
    EXPECT_FALSE(c.step(2, false, true).stance);  // one step could be noise
    EXPECT_TRUE(c.step(2, false, true).loaded);
    EXPECT_TRUE(c.step(2, false, false).loaded);
    EXPECT_TRUE(c.step(2, true, false).loaded);   // carried into the planned stance
    EXPECT_FALSE(c.step(2, false, true).stance);  // the next swing starts afresh
}

TEST(MeasuredContact, FootTouchingAgainRightAfterLiftOffKeepsSwinging) {
    MeasuredContact c;
    for (int k = 0; k < 3; ++k) c.step(1, false, false);
    for (int k = 0; k < 10; ++k) EXPECT_FALSE(c.step(1, false, true).stance) << k;
}

TEST(MeasuredContact, OneStepOfNoiseInTheAirIsIgnored) {
    MeasuredContact c;
    for (int k = 0; k < 60; ++k) EXPECT_FALSE(c.step(0, false, k % 4 == 3).stance) << k;
}
