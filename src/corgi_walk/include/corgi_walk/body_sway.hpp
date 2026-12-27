#ifndef CORGI_WALK_BODY_SWAY_HPP
#define CORGI_WALK_BODY_SWAY_HPP

// Body shift for a slow walk, so the leg about to lift is not carrying the CoM.
//
// WalkGait moves the body straight ahead; the CoM then crosses the line between
// the diagonal feet right at every lift-off (0-2 cm of static margin on flat
// ground, less once stair edges move the footholds). Here the zero-moment point
// (ZMP) is planned instead: the nominal body point, moved `margin` inside the
// triangle of the three feet that stay down. The CoM path that produces this ZMP
// for a linear inverted pendulum (T = sqrt(height / g)) is
//
//     c(t) = 1/(2T) * integral exp(-|s| / T) zmp(t + s) ds
//
// i.e. half a causal and half an anti-causal low pass, so the body starts to move
// before the lift-off. The future comes from the gait's own schedule.
//
// Frame: x forward along the walk (gait x), y left, both in m.

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

#include "corgi_utils/leg_model.hpp"

class BodySway {
    public:
        using Point = std::array<double, 2>;

        double margin = 0.0;     // m, ZMP distance kept inside the support triangle; 0: off
        double limit = 0.10;     // m, largest shift in x and in y
        double preview = 1.2;    // s

        struct Gait {
            double body_x;                    // nominal body centre (mid hip)
            double velocity;                  // m/s, forward
            double step_length;               // m per cycle
            double swing_time;                // share of the cycle
            std::array<double, 4> duty;       // stance from 0, swing from 1 - swing_time to 1
            std::array<int, 4> swinging;
            std::array<double, 4> contact_x;  // stance legs: contact point now
            std::array<double, 4> foothold_x; // swinging legs: where they will land
            std::array<double, 4> foot_y;     // lateral position of each foot
            double roll = 0.0;                // m the contact rolls forward during a stance
        };
        struct Shift {
            Point position{0.0, 0.0};      // of the CoM from the nominal body centre
            Point velocity{0.0, 0.0};
            Point acceleration{0.0, 0.0};
        };

        void reset() { started = false; }

        Shift step(const Gait& g, double height, double dt) {
            Shift out;
            if (margin <= 0.0) return out;
            const double T = std::sqrt(height / 9.81);
            const int n = static_cast<int>(preview / kStep);
            std::vector<Point> zmp(n + 1);
            std::vector<char> fixed(n + 1);
            for (int k = 0; k <= n; ++k) fixed[k] = plan(g, k * kStep, zmp[k]);
            // Between two swings, with all feet down, the ZMP moves over in a straight line.
            int first = 0;
            while (first <= n && !fixed[first]) ++first;
            if (first > 0) {
                // `from` was the ZMP one control step ago.
                const Point from = started ? now : Point{0.0, 0.0};
                for (int k = 0; k < first; ++k) {
                    if (first <= n)
                        for (int a = 0; a < 2; ++a) zmp[k][a] = from[a] + (zmp[first][a] - from[a]) * (k * kStep + dt) / (first * kStep + dt);
                    else zmp[k] = from;
                }
            }
            for (int k = first; k <= n; ++k) {
                if (fixed[k]) continue;
                int e = k;
                while (e <= n && !fixed[e]) ++e;
                for (int j = k; j < e; ++j)
                    for (int a = 0; a < 2; ++a)
                        zmp[j][a] = e <= n ? zmp[k - 1][a] + (zmp[e][a] - zmp[k - 1][a]) * (j - k + 1) / (e - k + 1)
                                           : zmp[k - 1][a];
                k = e - 1;
            }
            now = zmp[0];
            if (!started) { causal = now; started = true; }
            const double decay = std::exp(-dt / T), back = std::exp(-kStep / T);
            for (int a = 0; a < 2; ++a) {
                // Everything is relative to the nominal centre, so its steady motion drops out.
                causal[a] = now[a] + (causal[a] - now[a]) * decay;
                double ahead = zmp[n][a];
                for (int k = n - 1; k >= 0; --k) ahead = zmp[k][a] + (ahead - zmp[k][a]) * back;
                const double c = 0.5 * (causal[a] + ahead);
                out.position[a] = std::clamp(c, -limit, limit);
                if (out.position[a] == c) {
                    out.velocity[a] = (ahead - causal[a]) / (2.0 * T);
                    out.acceleration[a] = (c - now[a]) / (T * T);
                }
            }
            return out;
        }

        // Share of the shift leg i takes, updated once per control step: all of it on
        // the ground, none in the middle of a swing. A folded leg has its foot arc
        // centre next to the hip, where a shift of a few cm means any leg angle.
        // phase: 0..1 through the swing.
        double leg_share(int i, bool swinging, double phase, double dt) {
            const double edge = std::min(phase, 1.0 - phase) / 0.3;  // the first and last 30 %
            const double goal = swinging ? std::clamp(1.0 - edge, 0.0, 1.0) : 1.0;
            const double most = dt / 0.1;                            // an early touchdown blends in over 0.1 s
            share[i] += std::clamp(goal - share[i], -most, most);
            return share[i];
        }

        // ZMP planned for this instant, from the nominal body centre.
        Point zmp_now() const { return now; }

        // Signed distance of p inside the triangle (negative outside).
        static double inside(const Point& p, const std::array<Point, 3>& t) {
            double m = 1e9;
            for (int i = 0; i < 3; ++i) m = std::min(m, edge(p, t, i)[2]);
            return m;
        }

        // The point of the triangle, shrunk by m, closest to p (its incentre if m does not fit).
        static Point keep_inside(const Point& p, const std::array<Point, 3>& t, double m) {
            Point centre{0.0, 0.0};
            double perimeter = 0.0;
            for (int i = 0; i < 3; ++i) {
                const Point &a = t[(i + 1) % 3], &b = t[(i + 2) % 3];
                const double l = std::hypot(a[0] - b[0], a[1] - b[1]);
                centre[0] += l * t[i][0]; centre[1] += l * t[i][1]; perimeter += l;
            }
            centre = {centre[0] / perimeter, centre[1] / perimeter};
            const double r = inside(centre, t);
            if (r <= m) return centre;
            if (inside(p, t) >= m) return p;
            std::array<Point, 3> s;
            for (int i = 0; i < 3; ++i)
                for (int a = 0; a < 2; ++a) s[i][a] = centre[a] + (t[i][a] - centre[a]) * (r - m) / r;
            Point best = s[0];
            double d = 1e9;
            for (int i = 0; i < 3; ++i) {
                const Point &a = s[i], &b = s[(i + 1) % 3];
                const double ex = b[0] - a[0], ey = b[1] - a[1];
                const double u = std::clamp(((p[0] - a[0]) * ex + (p[1] - a[1]) * ey) / (ex * ex + ey * ey), 0.0, 1.0);
                const Point q{a[0] + u * ex, a[1] + u * ey};
                const double l = std::hypot(q[0] - p[0], q[1] - p[1]);
                if (l < d) { d = l; best = q; }
            }
            return best;
        }

    private:
        static constexpr double kStep = 0.01;
        bool started = false;
        std::array<double, 4> share{1.0, 1.0, 1.0, 1.0};
        Point now{0.0, 0.0}, causal{0.0, 0.0};

        static std::array<double, 3> edge(const Point& p, const std::array<Point, 3>& t, int i) {
            const Point &a = t[i], &b = t[(i + 1) % 3], &c = t[(i + 2) % 3];
            const double ex = b[0] - a[0], ey = b[1] - a[1], l = std::hypot(ex, ey);
            const double side = ex * (c[1] - a[1]) - ey * (c[0] - a[0]);
            const double d = (ex * (p[1] - a[1]) - ey * (p[0] - a[0])) / l;
            return {ex, ey, side > 0.0 ? d : -d};
        }

        // ZMP at time t from now, relative to the nominal centre then; false
        // unless exactly one leg swings.
        bool plan(const Gait& g, double t, Point& zmp) const {
            const double rate = g.velocity / g.step_length;      // cycles per second
            const double centre = g.body_x + g.velocity * t;
            const double stance = 1.0 - g.swing_time;
            std::array<Point, 3> feet;
            int down = 0;
            for (int i = 0; i < 4; ++i) {
                double x;
                if (g.swinging[i]) {
                    const double since = g.duty[i] + rate * t - 1.0;  // cycles after touchdown
                    if (since < 0.0) continue;
                    x = g.foothold_x[i] + g.roll * since / stance;
                } else {
                    // A leg that touched down early is on the ground before its duty wraps to 0.
                    const double d0 = g.duty[i] > stance ? g.duty[i] - 1.0 : g.duty[i];
                    const double d = d0 + rate * t;
                    if (d < stance) x = g.contact_x[i] + g.roll * rate * t / stance;
                    else if (d < 1.0) continue;
                    else x = g.contact_x[i] - g.roll * d0 / stance + g.step_length + g.roll * (d - 1.0) / stance;
                }
                if (down < 3) feet[down] = {x - centre, g.foot_y[i]};
                ++down;
            }
            zmp = {0.0, 0.0};
            if (down != 3) return false;
            zmp = keep_inside(zmp, feet, margin);
            return true;
        }
};

// Lateral feedback for the body shift. The legs give under the load, so the body
// moves less than commanded; and a foot placed by the commanded shift lands off
// its line by the shortfall, which adds up to a sideways drift.
class SwayTracker {
    public:
        double gain = 0.0;       // extra shift per metre of shortfall; 0: off
        double limit = 0.04;     // m, largest correction
        double filter = 0.1;     // s
        double blend = 0.3;      // s, between the swing and the stance target of a leg

        // planned: shift wanted now. body: measured shift from the stance feet.
        // line: measured body offset from the line walked along (what a landing
        // foot needs to come down on its own track). All m, left positive.
        void step(double planned, double body, double line, double dt) {
            const double a = std::min(1.0, dt / filter);
            correction += a * (std::clamp(gain * (planned - body), -limit, limit) - correction);
            stance_shift = planned + correction;
            swing_shift = std::clamp(line, planned - limit, planned + limit);
        }
        // Lateral shift for leg i's pose, updated once per control step.
        double leg(int i, bool swinging, double dt) {
            const double most = dt / blend;
            weight[i] += std::clamp((swinging ? 0.0 : 1.0) - weight[i], -most, most);
            return swing_shift + weight[i] * (stance_shift - swing_shift);
        }

    private:
        double correction = 0.0, stance_shift = 0.0, swing_shift = 0.0;
        std::array<double, 4> weight{1.0, 1.0, 1.0, 1.0};
};

// Leg pose {theta, beta, gamma} (gait convention, +beta swings the foot forward)
// after the hip moves dx forward and dy outward (away from the body's centreline)
// over a foot that rolls on its foot arc. Same as LegModel::move_3d for a leg
// standing on its foot, but always solvable: theta is kept in [min_theta, max_theta]
// when the leg cannot reach (move_3d returns NaN there and for folded legs).
inline std::array<double, 3> move_hip_over_foot(LegModel& leg, const std::array<double, 3>& q, double dx, double dy,
                                                double min_theta, double max_theta) {
    constexpr double lateral = 0.091675;  // ABAD axis to wheel mid-plane (corgi_robot::abad_axis_to_wheel_plane)
    const double R = leg.foot_radius;
    auto length = [&](double theta) { leg.forward(theta, 0.0); return std::hypot(leg.O_r[0], leg.O_r[1]); };
    const double l0 = length(q[0]);
    // Folded with the foot arc centre beside or above the hip: no such foot stands.
    if (std::abs(q[1]) > 1.3) return q;
    // From the hip: foot arc centre forward x; bottom of the tyre outward y, up z
    // (the bottom stays put sideways when the leg plane tilts, not the centre).
    const double p0 = -l0 * std::cos(q[1]) - R;
    double x = l0 * std::sin(q[1]) - dx;
    const double y = lateral * std::cos(q[2]) - p0 * std::sin(q[2]) - dy;
    const double z = lateral * std::sin(q[2]) + p0 * std::cos(q[2]);
    // Leg plane: turn gamma so the wheel offset stays `lateral`.
    const double bottom = -std::sqrt(std::max(R * R, y * y + z * z - lateral * lateral));
    const double gamma = std::atan2(z, y) - std::atan2(bottom, lateral);
    const double p = std::min(-1e-3, bottom + R);
    // Rolling: the arc centre goes R per radian the leg swings back. Monotone in beta.
    double beta = q[1];
    x += R * q[1];
    for (int k = 0; k < 20; ++k) {
        const double f = -p * std::tan(beta) + R * beta - x;
        const double step = f / (-p / (std::cos(beta) * std::cos(beta)) + R);
        beta = std::clamp(beta - step, -1.5, 1.5);
        if (std::abs(step) < 1e-10) break;
    }
    // Theta for the new leg length (it grows with theta).
    const double l = -p / std::cos(beta);
    double lo = min_theta, hi = max_theta;
    if (l <= length(lo)) return {lo, beta, gamma};
    if (l >= length(hi)) return {hi, beta, gamma};
    for (int k = 0; k < 40; ++k) {
        const double mid = 0.5 * (lo + hi);
        (length(mid) < l ? lo : hi) = mid;
    }
    return {0.5 * (lo + hi), beta, gamma};
}

#endif // CORGI_WALK_BODY_SWAY_HPP
