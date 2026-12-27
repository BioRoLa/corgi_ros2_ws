#ifndef CORGI_WALK_STAIR_PLAN_HPP
#define CORGI_WALK_STAIR_PLAN_HPP

// One periodic gait cycle up a regular stair: every foot climbs one tread and
// the body moves by (tread, riser). The cycle is described by a few numbers
// (body path, footholds, timing, swing paths); optimize_stair_plan finds them,
// walk_closed plays them back. Both use the functions here, so what was checked
// offline is what is commanded.
//
// Frame: x forward from the face of riser 1, y left, z up from the floor below
// it. Tread k (top at k * riser) spans x in [(k-1) * tread, k * tread]. Phase
// counts cycles: phase + 1 is the same pose one tread further.
//
// The body point is the middle of the four ABAD axes, which is also the CoM
// used by corgi_mpc (com_offset = abad_axis_height). As in the rest of the walk
// code the leg pose is found in a level frame and turned by the body pitch.

#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "corgi_utils/leg_model.hpp"
#include "corgi_utils/robot_params.hpp"

struct StairPlan {
    static constexpr int kX = 2, kY = 3, kZ = 2, kA = 2;  // harmonics of the body path
    static constexpr int kVars = 5 + 4 + 4 + 2 * (kX + kY + kZ + kA) + 24;
    static constexpr double foot_y = corgi_robot::abad_track / 2.0 + corgi_robot::abad_axis_to_wheel_plane;

    double riser = 0.06, tread = 0.30;
    double period = 6.0;                         // s per cycle
    std::array<int, 4> step{};                   // tread each foot stands on before its swing in cycle 0
    // Everything the optimizer moves, in one vector (m, rad, cycles).
    std::array<double, kVars> v{};

    double& x0() { return v[0]; }
    double& z0() { return v[1]; }
    double& y0() { return v[2]; }
    double& tilt0() { return v[3]; }             // body pitch, nose up positive
    double& swing() { return v[4]; }             // share of the cycle one swing takes
    double& lift(int i) { return v[5 + i]; }     // phase of the lift-off in cycle 0
    double& foot(int i) { return v[9 + i]; }     // contact x with the leg vertical, before the swing of cycle 0
    double swing() const { return v[4]; }
    double lift(int i) const { return v[5 + i]; }
    double foot(int i) const { return v[9 + i]; }
    // Middle control points of the swing path: {x share of the step, z above the higher tread}.
    double& ctrl(int i, int k, int axis) { return v[13 + 2 * (kX + kY + kZ + kA) + 6 * i + 2 * k + axis]; }
    double ctrl(int i, int k, int axis) const { return v[13 + 2 * (kX + kY + kZ + kA) + 6 * i + 2 * k + axis]; }

    struct Body {
        std::array<double, 3> p{}, vel{}, acc{};  // m, m/s, m/s^2
        double tilt = 0.0, tilt_rate = 0.0;       // rad (nose up), rad/s
    };
    Body body(double phase) const {
        Body b;
        const double w = 2.0 * M_PI / period;
        int j = 13;
        auto wave = [&](int n, double& p, double& d, double& dd) {
            for (int k = 1; k <= n; ++k, j += 2) {
                const double s = std::sin(2.0 * M_PI * k * phase), c = std::cos(2.0 * M_PI * k * phase);
                p += v[j] * s + v[j + 1] * c;
                d += (v[j] * c - v[j + 1] * s) * k * w;
                dd -= (v[j] * s + v[j + 1] * c) * k * w * k * w;
            }
        };
        b.p = {v[0] + tread * phase, v[2], v[1] + riser * phase};
        b.vel = {tread / period, 0.0, riser / period};
        wave(kX, b.p[0], b.vel[0], b.acc[0]);
        wave(kY, b.p[1], b.vel[1], b.acc[1]);
        wave(kZ, b.p[2], b.vel[2], b.acc[2]);
        double unused = 0.0;
        b.tilt = v[3];
        wave(kA, b.tilt, b.tilt_rate, unused);
        return b;
    }

    static double side(int i) { return (i == 0 || i == 3) ? 1.0 : -1.0; }   // left +1
    static double front(int i) { return i < 2 ? 1.0 : -1.0; }
    static std::array<double, 3> hip(const Body& b, int i) {
        const double h = front(i) * corgi_robot::wheel_base / 2.0;
        return {b.p[0] + h * std::cos(b.tilt), b.p[1] + side(i) * foot_y, b.p[2] + h * std::sin(b.tilt)};
    }

    // Where leg i is at this phase.
    struct Leg {
        bool swinging = false;
        double s = 0.0;       // 0..1 through the swing or the stance
        double foot = 0.0;    // stance: contact x with the leg vertical
        double ground = 0.0;  // stance: tread height
        int cycle = 0;        // of the lift-off before (swing) or after (stance) this phase
    };
    Leg leg(int i, double phase) const {
        Leg l;
        const double u = phase - lift(i);
        l.cycle = static_cast<int>(std::floor(u));
        const double f = u - l.cycle;
        l.swinging = f < swing();
        if (l.swinging) {
            l.s = f / swing();
        } else {
            l.s = (f - swing()) / (1.0 - swing());
            ++l.cycle;
        }
        l.foot = foot(i) + l.cycle * tread;
        l.ground = (step[i] + l.cycle) * riser;
        return l;
    }

    double terrain(double x) const { return std::max(0.0, std::floor(x / tread) + 1.0) * riser; }
};

// Leg geometry for the plan: extension <-> theta, and poses.
class StairPlanKinematics {
    public:
        explicit StairPlanKinematics(LegModel& leg) : R(leg.foot_radius), lo(leg.theta0), hi(leg.max_theta) {
            for (int k = 0; k <= kN; ++k) {
                leg.forward(lo + (hi - lo) * k / kN, 0.0);
                length_[k] = std::hypot(leg.O_r[0], leg.O_r[1]);
            }
        }
        const double R, lo, hi;

        // Theta of a leg with the foot arc centre l from the hip; past max_theta it
        // goes on linearly, so that a leg out of reach shows as theta > max_theta.
        double theta(double l) const {
            if (l <= length_[0]) return lo;
            const double d = (hi - lo) / kN;
            if (l >= length_[kN]) return hi + (l - length_[kN]) * d / (length_[kN] - length_[kN - 1]);
            const int k = static_cast<int>(std::upper_bound(length_.begin(), length_.end(), l) - length_.begin()) - 1;
            return lo + d * (k + (l - length_[k]) / (length_[k + 1] - length_[k]));
        }
        double length(double theta) const {
            const double u = std::clamp((theta - lo) / (hi - lo) * kN, 0.0, kN - 1e-9);
            const int k = static_cast<int>(u);
            return length_[k] + (u - k) * (length_[k + 1] - length_[k]);
        }

        struct Pose {
            double theta = 0.0, beta = 0.0, gamma = 0.0;  // gait convention, level frame (+beta: foot forward)
            double centre_x = 0.0, centre_z = 0.0;        // foot arc centre
        };
        // Leg standing on its foot arc: rolls over the contact, `foot` is the contact
        // x with the leg vertical. dy: the foot, outward of the hip's own track.
        Pose stand(const std::array<double, 3>& hip, double foot, double ground, double dy) const {
            Pose q;
            const double p = drop(hip[2] - ground, dy, q.gamma);
            double x = foot - hip[0];                     // x = R beta + p tan(beta)
            for (int k = 0; k < 20; ++k) {
                const double c = std::cos(q.beta);
                const double step = (R * q.beta + p * std::tan(q.beta) - x) / (R + p / (c * c));
                q.beta = std::clamp(q.beta - step, -1.4, 1.4);
                if (std::abs(step) < 1e-11) break;
            }
            q.theta = theta(p / std::cos(q.beta));
            q.centre_x = foot - R * q.beta;
            q.centre_z = ground + R;
            return q;
        }
        // Leg with its foot arc centre at (x, z).
        Pose reach(const std::array<double, 3>& hip, double x, double z, double dy) const {
            Pose q;
            const double p = drop(hip[2] - z + R, dy, q.gamma);
            q.beta = std::atan2(x - hip[0], p);
            q.theta = theta(std::hypot(x - hip[0], p));
            q.centre_x = x;
            q.centre_z = z;
            return q;
        }

    private:
        static constexpr int kN = 286;  // half a degree
        std::array<double, kN + 1> length_{};
        // Distance hip to foot arc centre in the leg plane, across the forward axis.
        double drop(double height, double dy, double& gamma) const {
            constexpr double w = corgi_robot::abad_axis_to_wheel_plane;
            const double y = w + dy;
            const double bottom = std::sqrt(std::max(1e-6, y * y + height * height - w * w));
            gamma = std::atan2(-height, y) - std::atan2(-bottom, w);
            return bottom - R;
        }
};

// Pose of leg i with the body where the plan has it, moved by (dx, dy): dy left.
// The foot stays on its planned place.
inline StairPlanKinematics::Pose stair_plan_pose(const StairPlan& plan, const StairPlanKinematics& kin, int i, double phase,
                                                 double dx = 0.0, double shift_y = 0.0) {
    const StairPlan::Body b = plan.body(phase);
    const StairPlan::Leg l = plan.leg(i, phase);
    auto hip = StairPlan::hip(b, i);
    hip[0] += dx;
    const double dy = -StairPlan::side(i) * (b.p[1] + shift_y);
    if (!l.swinging) return kin.stand(hip, l.foot, l.ground, dy);
    // Foot arc centre from the lift-off to the touchdown pose along a Bezier curve
    // that starts and ends at rest.
    const double t0 = plan.lift(i) + l.cycle, t1 = t0 + plan.swing();
    const StairPlan::Body b0 = plan.body(t0), b1 = plan.body(t1);
    const double foot = plan.foot(i) + l.cycle * plan.tread, ground = (plan.step[i] + l.cycle) * plan.riser;
    const auto q0 = kin.stand(StairPlan::hip(b0, i), foot, ground, -StairPlan::side(i) * b0.p[1]);
    const auto q1 = kin.stand(StairPlan::hip(b1, i), foot + plan.tread, ground + plan.riser, -StairPlan::side(i) * b1.p[1]);
    std::array<double, 7> cx{q0.centre_x, q0.centre_x, 0, 0, 0, q1.centre_x, q1.centre_x};
    std::array<double, 7> cz{q0.centre_z, q0.centre_z, 0, 0, 0, q1.centre_z, q1.centre_z};
    for (int k = 0; k < 3; ++k) {
        cx[2 + k] = q0.centre_x + plan.ctrl(i, k, 0) * (q1.centre_x - q0.centre_x);
        cz[2 + k] = q1.centre_z + plan.ctrl(i, k, 1);
    }
    for (int n = 6; n > 0; --n)
        for (int k = 0; k < n; ++k) {
            cx[k] += l.s * (cx[k + 1] - cx[k]);
            cz[k] += l.s * (cz[k + 1] - cz[k]);
        }
    // A folded leg goes straight down from the body. It is back on its track well
    // before the planned touchdown: the foot often meets the tread a little early.
    const double edge = std::clamp((0.45 - std::min(l.s, 1.0 - l.s)) / 0.27, 0.0, 1.0);
    const double share = edge * edge * (3.0 - 2.0 * edge);
    return kin.reach(hip, cx[0], cz[0], share * dy);
}

// Middle of a time with all four feet down, about when the body passes min_x (it
// rocks back and forth a little, so it can be slightly before).
inline double stair_plan_start(const StairPlan& plan, double min_x) {
    auto down = [&](double phase) {
        for (int i = 0; i < 4; ++i) if (plan.leg(i, phase).swinging) return false;
        return true;
    };
    double phase = std::floor((min_x - plan.v[0]) / plan.tread) - 1.0;
    constexpr double d = 1e-3;
    while (plan.body(phase).p[0] < min_x || down(phase)) phase += d;  // into a swing
    while (!down(phase)) phase += d;
    const double from = phase;
    while (down(phase)) phase += d;
    return 0.5 * (from + phase);
}

// Follows a plan with a body that is not exactly where the plan has it. Standing
// legs push harder by the shortfall (they give under the load), so the body gets
// there; swinging legs allow for where the body is, so the foot lands in place.
class StairPlanTracker {
    public:
        double gain = 2.0;      // extra shift per metre of shortfall
        double limit = 0.04;    // m
        double filter = 0.1;    // s
        double blend = 0.3;     // s, between the two targets of a leg

        // shortfall: planned minus measured body offset from the standing feet.
        // offset: measured minus planned body position in the world. {forward, left}, m.
        void step(const std::array<double, 2>& shortfall, const std::array<double, 2>& offset, double dt) {
            for (int a = 0; a < 2; ++a) {
                push_[a] += std::min(1.0, dt / filter) * (std::clamp(gain * shortfall[a], -limit, limit) - push_[a]);
                offset_[a] = std::clamp(offset[a], -limit, limit);
            }
        }
        // Body offset to use for leg i's pose; once per control step.
        std::array<double, 2> leg(int i, bool swinging, double dt) {
            const double most = dt / blend;
            weight_[i] += std::clamp((swinging ? 0.0 : 1.0) - weight_[i], -most, most);
            return {offset_[0] + weight_[i] * (push_[0] - offset_[0]), offset_[1] + weight_[i] * (push_[1] - offset_[1])};
        }

    private:
        std::array<double, 2> push_{}, offset_{};
        std::array<double, 4> weight_{1.0, 1.0, 1.0, 1.0};
};

inline void save_stair_plan(const StairPlan& p, const std::string& path, const std::string& note = "") {
    std::ofstream f(path);
    f.precision(12);
    f << "# corgi stair plan 1  " << note << "\n" << p.riser << " " << p.tread << " " << p.period << "\n";
    for (int s : p.step) f << s << " ";
    f << "\n";
    for (double x : p.v) f << x << "\n";
}

inline StairPlan load_stair_plan(const std::string& path) {
    std::ifstream f(path);
    std::string head;
    StairPlan p;
    if (!f || !std::getline(f, head) || head.rfind("# corgi stair plan 1", 0) != 0)
        throw std::runtime_error("not a stair plan: " + path);
    f >> p.riser >> p.tread >> p.period;
    for (int& s : p.step) f >> s;
    for (double& x : p.v) f >> x;
    if (!f) throw std::runtime_error("incomplete stair plan: " + path);
    return p;
}

#endif // CORGI_WALK_STAIR_PLAN_HPP
