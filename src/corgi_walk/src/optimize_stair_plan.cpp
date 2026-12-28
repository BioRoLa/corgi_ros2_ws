// Offline: find a periodic gait cycle for a stair (stair_plan.hpp).
//   optimize_stair_plan RISER TREAD OUT.plan [speed=0.05] [cap=140] [floor=30] [margin=0.045] [calm=0.15] [gamma=13] [load=50] [roll=31] [torque=11] [clearance=0.025]
//   optimize_stair_plan --start PLAN FIRST_RISER START_X    (spawn x,z,pitch)
// Environment: STARTS=n starting points (192), ROUNDS=n of nudging the best (3), WANT=weight of the wanted extra room (0.2), FROM=PLAN start from (and stay near) a plan
// of the same stair, VERBOSE=1.
// Soft-constrained least squares (hinge residuals), Levenberg-Marquardt with a
// numerical Jacobian, from several starting points. Prints the limits the best
// plan keeps, checked again on a finer grid.
#include <Eigen/Dense>
#include <cstdio>
#include <cstdlib>
#include <atomic>
#include <functional>
#include <random>
#include <thread>

#include "corgi_walk/stair_plan.hpp"

namespace {

constexpr double kDeg = M_PI / 180.0, kG = 9.81, kWeight = 31.04 * kG;

struct Limits {
    double theta_min = 30 * kDeg, theta_max = 140 * kDeg;
    double margin = 0.045;         // m, ZMP inside the support polygon
    double clearance = 0.025;      // m, wheel to stair in a swing, all but its first and last fifth
    double face = 0.012;           // m, standing wheel to the next stair (riser and tread edge)
    double edge = 0.015;           // m, contact behind the edge of its tread
    double roll = 31 * kDeg;       // foot arc ends at 40 deg
    double overshoot = 0.008;      // m, foot x off its touchdown in the last part of a swing
    double speed = 300 * kDeg;     // rad/s per motor
    double torque = 11.0;          // N m per motor, static
    double gamma = 13 * kDeg;
    double load_min = 50.0;        // N on each of three standing legs
    double calm = 0.15;            // weight on body motion about the steady climb
    // Wanted beyond the limits where the stair allows it, at a small weight, so
    // that one setting suits easy and steep stairs.
    double want = 0.2;
    double more_theta = 10 * kDeg, more_margin = 0.015, more_clearance = 0.015, more_torque = 2.0, more_load = 15.0;
};

// Rim outline in the leg frame per theta.
struct Rim {
    static constexpr int kTheta = 144, kPoints = 48;
    std::array<std::array<std::array<double, 2>, kPoints>, kTheta> p;
    explicit Rim(LegModel& leg) {
        for (int t = 0; t < kTheta; ++t) {
            leg.forward((17.0 + t) * kDeg, 0.0);
            for (int k = 0; k < kPoints; ++k) p[t][k] = leg.rim_point(-180.0 + 360.0 * k / kPoints);
        }
    }
    // Interpolated: steps from degree to degree would stall the solver.
    std::array<std::array<double, 2>, kPoints> at(double theta) const {
        const double u = std::clamp(theta / kDeg - 17.0, 0.0, kTheta - 1.0 - 1e-9);
        const int t = static_cast<int>(u);
        std::array<std::array<double, 2>, kPoints> r;
        for (int k = 0; k < kPoints; ++k)
            for (int a = 0; a < 2; ++a) r[k][a] = p[t][k][a] + (u - t) * (p[t + 1][k][a] - p[t][k][a]);
        return r;
    }
};

struct Report {
    double theta_min = 1e9, theta_max = 0, margin = 1e9, over = 1e9, next = 1e9, cut = 0, clear = 1e9, edge = 1e9, roll = 0, speed = 0, torque = 0, gamma = 0, load = 0, least = 1e9, off = 0;
    double tilt_lo = 9, tilt_hi = -9, sway_x = 0, sway_y = 0, sway_z = 0;
};

struct Problem {
    StairPlan plan;
    Limits lim;
    const StairPlanKinematics& kin;
    const Rim& rim;
    std::array<double, StairPlan::kVars> scale{}, start{};

    // How deep (x, z) is in the stair grown by c upwards and towards the walker.
    double inside(double x, double z, double c) const {
        const double up = plan.terrain(x + c) + c - z;
        if (up <= 0.0) return up;                              // clear above
        const double u = (x + c) / plan.tread;
        // Way back out: over the risers whose tread is still above the point.
        const double need = std::ceil(up / plan.riser - 1e-9);
        const double back = (u - std::floor(u) + need - 1.0) * plan.tread;
        return std::min(up, back);
    }

    template <class Add>
    void evaluate(const StairPlan& p, int n, Add&& add, Report* rep) const {
        auto hinge = [&](double excess, double unit, double weight) { add(excess > 0.0 ? weight * excess / unit : 0.0); };
        auto wanted = [&](double excess, double more) { hinge(excess + more, more, lim.want); };
        std::array<double, 8> last{};
        std::array<double, 8> first{};
        for (int k = 0; k <= n; ++k) {
            const double phase = static_cast<double>(k) / n;
            const auto b = p.body(phase);
            const std::array<double, 2> zmp = {b.p[0] - 0.29 / kG * b.acc[0], b.p[1] - 0.29 / kG * b.acc[1]};
            std::array<std::array<double, 2>, 4> feet;
            std::array<bool, 4> down;
            std::array<double, 4> tb{}, tt{};
            for (int i = 0; i < 4; ++i) {
                const auto l = p.leg(i, phase);
                const auto q = stair_plan_pose(p, kin, i, phase);
                down[i] = !l.swinging;
                // A tilted wheel stands on the edge of its tread, up to 1 cm to the inside of the tilt.
                const double lateral = -(0.005 * std::tanh(q.gamma / (1.5 * kDeg)) + 0.0145 * std::sin(q.gamma));
                feet[i] = {q.centre_x, StairPlan::side(i) * (StairPlan::foot_y + lateral)};
                hinge(lim.theta_min - q.theta, 2 * kDeg, 1.0);
                hinge(q.theta - lim.theta_max, 2 * kDeg, 1.0);
                wanted(q.theta - lim.theta_max, lim.more_theta);
                add(0.02 * (q.theta - 90 * kDeg) / (30 * kDeg));
                hinge(std::abs(q.gamma) - lim.gamma, 2 * kDeg, 1.0);
                // Motor speed, body pitch included.
                const double beta = q.beta - b.tilt;
                const std::array<double, 2> phi = {beta + q.theta, beta - q.theta};
                for (int m = 0; m < 2; ++m) {
                    if (k == 0) first[2 * i + m] = phi[m];
                    else {
                        const double w = std::abs(phi[m] - last[2 * i + m]) * n / p.period;
                        hinge(w - lim.speed, 20 * kDeg, 1.0);
                        add(0.01 * w / lim.speed);
                        if (rep) rep->speed = std::max(rep->speed, w);
                    }
                    last[2 * i + m] = phi[m];
                }
                // Wheel against the stair.
                const auto outline = rim.at(q.theta);
                const double hx = StairPlan::hip(b, i)[0], hz = q.centre_z + kin.length(std::min(q.theta, kin.hi)) * std::cos(q.beta);
                const double cb = std::cos(q.beta), sb = std::sin(q.beta);
                const double c = l.swinging ? lim.clearance * std::min(1.0, 5.0 * std::min(l.s, 1.0 - l.s)) : 0.0;
                const double c2 = l.swinging ? c * (lim.clearance + lim.more_clearance) / lim.clearance : 0.0;
                double deep = -1.0, face = 1.0, near = -1.0;
                for (const auto& r : outline) {
                    const double x = hx + r[0] * cb - r[1] * sb, z = hz + r[0] * sb + r[1] * cb;
                    deep = std::max(deep, inside(x, z, c));
                    if (l.swinging) near = std::max(near, inside(x, z, c2));
                    // Standing: distance to the next stair, negative inside it.
                    if (!l.swinging) {
                        const double ahead = std::round(l.ground / p.riser) * p.tread - x, above = z - l.ground - p.riser;
                        face = std::min(face, std::max(ahead, above) > 0.0 ? std::hypot(std::max(ahead, 0.0), std::max(above, 0.0)) : std::max(ahead, above));
                    }
                }
                hinge(deep - 0.001, 0.003, l.swinging ? 2.0 : 1.0);
                hinge(near, lim.more_clearance, lim.want);
                hinge(lim.face - face, 0.004, 1.0);
                if (rep) rep->next = std::min(rep->next, face);
                if (rep) {
                    rep->theta_min = std::min(rep->theta_min, q.theta);
                    rep->theta_max = std::max(rep->theta_max, q.theta);
                    rep->gamma = std::max(rep->gamma, std::abs(q.gamma));
                    double cut = -1.0;
                    for (const auto& r : outline) cut = std::max(cut, inside(hx + r[0] * cb - r[1] * sb, hz + r[0] * sb + r[1] * cb, 0.0));
                    rep->cut = std::max(rep->cut, cut);
                    if (l.swinging && l.s > 0.2 && l.s < 0.8) {
                        // Largest growth of the stair that still misses the wheel.
                        double lo = 0.0, hi = 0.1;
                        for (int it = 0; it < 8; ++it) {
                            const double mid = 0.5 * (lo + hi);
                            double hit = -1.0;
                            for (const auto& r : outline) hit = std::max(hit, inside(hx + r[0] * cb - r[1] * sb, hz + r[0] * sb + r[1] * cb, mid));
                            (hit > 0.0 ? hi : lo) = mid;
                        }
                        rep->over = std::min(rep->over, lo);
                    }
                }
                // Come down on the foothold, not back onto it: the foot may land early.
                double off = 0.0;
                if (l.swinging && l.s > 0.8) {
                    const auto end = stair_plan_pose(p, kin, i, p.lift(i) + l.cycle + p.swing() * 0.9999);
                    off = std::abs(q.centre_x - end.centre_x);
                }
                hinge(off - lim.overshoot, 0.004, 1.0);
                if (rep) rep->off = std::max(rep->off, off);
                if (!l.swinging) {
                    const double own = l.ground / p.riser - 1.0;   // tread starts at own * tread
                    const double behind = q.centre_x - own * p.tread;
                    hinge(lim.edge - behind, 0.003, 1.0);
                    hinge(std::abs(q.beta) - lim.roll, 2 * kDeg, 1.0);
                    const double len = kin.length(q.theta), d = 0.01;
                    const double dl = (kin.length(std::min(q.theta + d, kin.hi)) - kin.length(std::min(q.theta + d, kin.hi) - d)) / d;
                    tb[i] = len * std::sin(q.beta);
                    tt[i] = dl * std::cos(q.beta);
                    if (rep) { rep->edge = std::min(rep->edge, behind); rep->roll = std::max(rep->roll, std::abs(q.beta)); }
                } else { add(0.0); add(0.0); }  // same number of residuals either way
            }
            // ZMP in the polygon of the feet on the ground (A, B, C, D go clockwise).
            std::vector<int> on;
            for (int i = 0; i < 4; ++i) if (down[i]) on.push_back(i);
            double margin = 1.0;
            if (on.size() < 3) margin = -0.1;
            else for (size_t j = 0; j < on.size(); ++j) {
                const auto &f = feet[on[j]], &g = feet[on[(j + 1) % on.size()]];
                const double ex = g[0] - f[0], ey = g[1] - f[1];
                margin = std::min(margin, (ey * (zmp[0] - f[0]) - ex * (zmp[1] - f[1])) / std::hypot(ex, ey) );
            }
            hinge(lim.margin - margin, 0.003, 1.0);
            wanted(lim.margin - margin, lim.more_margin);
            // Static load and motor torque on three legs.
            double overload = 0.0, load = 0.0, least = 1e9;
            if (on.size() == 3) {
                Eigen::Matrix3d m;
                for (int j = 0; j < 3; ++j) m.col(j) << 1.0, feet[on[j]][0], feet[on[j]][1];
                const Eigen::Vector3d f = m.partialPivLu().solve(Eigen::Vector3d(1.0, zmp[0], zmp[1])) * kWeight;
                for (int j = 0; j < 3; ++j) {
                    const int i = on[j];
                    overload = std::max(overload, 0.5 * std::abs(f[j]) * (std::abs(tb[i]) + std::abs(tt[i])));
                    load = std::max(load, f[j]);
                    least = std::min(least, f[j]);
                }
            }
            hinge(overload - lim.torque, 1.0, 1.0);
            wanted(overload - lim.torque, lim.more_torque);
            hinge(load - 210.0, 10.0, 1.0);
            hinge(lim.load_min - least, 5.0, 1.0);
            if (on.size() == 3) wanted(lim.load_min - least, lim.more_load); else add(0.0);
            add(0.05 * overload / 10.0);
            // Calm body: little rocking about the steady climb.
            add(lim.calm * b.tilt_rate / (4 * kDeg));
            for (int a = 0; a < 3; ++a) {
                const double steady = a == 0 ? p.tread / p.period : a == 2 ? p.riser / p.period : 0.0;
                add(lim.calm * (b.vel[a] - steady) / 0.03);
            }
            add(0.02 * b.acc[0] / 0.05); add(0.02 * b.acc[1] / 0.05); add(0.02 * b.acc[2] / 0.05);
            if (rep) { rep->margin = std::min(rep->margin, margin); rep->torque = std::max(rep->torque, overload); rep->load = std::max(rep->load, load); rep->least = std::min(rep->least, least);
                rep->tilt_lo = std::min(rep->tilt_lo, b.tilt); rep->tilt_hi = std::max(rep->tilt_hi, b.tilt);
                rep->sway_x = std::max(rep->sway_x, std::abs(b.p[0] - p.v[0] - p.tread * phase));
                rep->sway_y = std::max(rep->sway_y, std::abs(b.p[1]));
                rep->sway_z = std::max(rep->sway_z, std::abs(b.p[2] - p.v[1] - p.riser * phase)); }
        }
        // Timing: swings one after another (A, C, B, D) with all feet down between them.
        const std::array<int, 4> order = {0, 2, 1, 3};
        for (int j = 0; j < 4; ++j) {
            const double next = j < 3 ? p.lift(order[j + 1]) : p.lift(order[0]) + 1.0;
            hinge(p.lift(order[j]) + p.swing() + 0.03 - next, 0.005, 3.0);
        }
        hinge(0.14 - p.swing(), 0.005, 3.0);
        hinge(p.swing() - 0.21, 0.005, 3.0);
        for (int j = 0; j < StairPlan::kVars; ++j) add(0.03 * (p.v[j] - start[j]) / (10.0 * scale[j]));
    }

    void initial(double x_phase, std::mt19937& rng) {
        const double d = plan.tread, h = plan.riser;
        plan.v.fill(0.0);
        plan.x0() = x_phase * d + 4 * d;
        plan.tilt0() = std::atan2(h, d);
        plan.z0() = plan.x0() / d * h + h / 2.0 + 0.30;
        plan.swing() = 0.19;
        std::normal_distribution<double> noise(0.0, 1.0);
        const std::array<double, 4> lift = {0.03, 0.53, 0.28, 0.78};
        for (int i = 0; i < 4; ++i) {
            plan.lift(i) = lift[i];
            const auto hip = StairPlan::hip(plan.body(lift[i] - 0.405), i);   // middle of the stance before
            double a = hip[0] + 0.01 * noise(rng);
            plan.step[i] = static_cast<int>(std::floor(a / d)) + 1;
            // To where the wheel fits between the edge and the next riser.
            const double from = (plan.step[i] - 1) * d + 0.05, to = plan.step[i] * d - 0.15;
            if (a > to && a - to > from + d - a) { ++plan.step[i]; a = from + d; }
            plan.foot(i) = std::clamp(a, std::min(from, to) + (plan.step[i] * d - d + 0.05 - from), std::max(from, to) + (plan.step[i] * d - d + 0.05 - from));
            const double x[3] = {0.05, 0.5, 0.95}, z[3] = {0.05, 0.08, 0.05};
            for (int k = 0; k < 3; ++k) { plan.ctrl(i, k, 0) = x[k]; plan.ctrl(i, k, 1) = z[k]; }
        }
        for (int j = 0; j < StairPlan::kVars; ++j) scale[j] = 0.01;
        for (int j = 4; j < 9; ++j) scale[j] = 0.01;
        for (int i = 0; i < 4; ++i) for (int k = 0; k < 3; ++k) scale[&plan.ctrl(i, k, 0) - plan.v.data()] = 0.1;
        start = plan.v;
    }

    Eigen::VectorXd residual(const StairPlan& p, int n) const {
        std::vector<double> r;
        r.reserve(n * 90);
        evaluate(p, n, [&](double x) { r.push_back(x); }, nullptr);
        return Eigen::Map<Eigen::VectorXd>(r.data(), r.size());
    }

    double solve(int n, int iterations) {
        Eigen::VectorXd r = residual(plan, n);
        double cost = r.squaredNorm(), damp = 1e-2;
        constexpr int V = StairPlan::kVars;
        for (int it = 0; it < iterations; ++it) {
            Eigen::MatrixXd J(r.size(), V);
            for (int j = 0; j < V; ++j) {
                StairPlan q = plan, o = plan;
                const double e = 0.01 * scale[j];
                q.v[j] += e; o.v[j] -= e;
                J.col(j) = (residual(q, n) - residual(o, n)) / 0.02;    // per scaled unit
            }
            const Eigen::MatrixXd H = J.transpose() * J;
            const Eigen::VectorXd g = J.transpose() * r;
            bool better = false;
            for (int tries = 0; tries < 8 && !better; ++tries) {
                Eigen::MatrixXd A = H;
                A.diagonal().array() += damp * (H.diagonal().array() + 1e-3);
                const Eigen::VectorXd dx = -A.ldlt().solve(g);
                StairPlan q = plan;
                for (int j = 0; j < V; ++j) q.v[j] += scale[j] * std::clamp(dx[j], -5.0, 5.0);
                const Eigen::VectorXd rq = residual(q, n);
                const double c = rq.squaredNorm();
                if (std::isfinite(c) && c < cost) {
                    better = true;
                    const bool done = cost - c < 1e-5 * cost;
                    plan = q; r = rq; cost = c;
                    damp = std::max(1e-7, damp * 0.3);
                    if (done) return cost;
                } else damp *= 4.0;
            }
            if (!better) break;
        }
        return cost;
    }
};

}  // namespace

// Start pose of the body origin for the simulator, as walk_closed computes it.
int print_start(const char* file, double first_riser, double start_x) {
    const StairPlan plan = load_stair_plan(file);
    const auto b = plan.body(stair_plan_start(plan, start_x - first_riser));
    const double up = corgi_robot::abad_axis_height;
    std::printf("%.4f,%.4f,%.3f\n", first_riser + b.p[0] + up * std::sin(b.tilt), b.p[2] - up * std::cos(b.tilt), -b.tilt / kDeg);
    return 0;
}

int main(int argc, char** argv) {
    if (argc == 5 && std::string(argv[1]) == "--start") return print_start(argv[2], std::atof(argv[3]), std::atof(argv[4]));
    if (argc < 4) { std::fprintf(stderr, "usage: optimize_stair_plan RISER TREAD OUT [speed] [theta_max] [theta_min] [margin] [calm]\n"); return 2; }
    auto arg = [&](int k, double d) { return argc > k ? std::atof(argv[k]) : d; };
    LegModel leg(true);
    const StairPlanKinematics kin(leg);
    const Rim rim(leg);
    Limits lim;
    lim.theta_max = arg(5, 140) * kDeg;
    lim.theta_min = arg(6, 30) * kDeg;
    lim.margin = arg(7, 0.045);
    lim.calm = arg(8, 0.15);
    lim.gamma = arg(9, 13) * kDeg;
    lim.load_min = arg(10, 50);
    lim.roll = arg(11, 31) * kDeg;
    lim.torque = arg(12, 11);
    lim.clearance = arg(13, 0.025);
    if (const char* w = std::getenv("WANT")) lim.want = std::atof(w);
    const int starts = std::getenv("STARTS") ? std::atoi(std::getenv("STARTS")) : 192;
    const char* from = std::getenv("FROM");
    using Result = std::pair<double, StairPlan>;
    // Runs job(0) .. job(n - 1), one thread per core; best first.
    auto best_of = [](int n, const std::function<Result(int)>& job) {
        std::vector<Result> all(n);
        std::atomic<int> next{0};
        std::vector<std::thread> pool;
        for (unsigned t = 0; t < std::max(1u, std::thread::hardware_concurrency()); ++t)
            pool.emplace_back([&] { for (int k; (k = next++) < n;) all[k] = job(k); });
        for (auto& t : pool) t.join();
        std::stable_sort(all.begin(), all.end(), [](const Result& x, const Result& y) { return x.first < y.first; });
        return all;
    };
    auto fresh = [&](int s) {
        std::mt19937 rng(s);
        Problem p{{}, lim, kin, rim, {}, {}};
        p.plan.riser = std::atof(argv[1]);
        p.plan.tread = std::atof(argv[2]);
        p.plan.period = p.plan.tread / arg(4, 0.05);
        p.initial(static_cast<double>(s) / starts, rng);
        return p;
    };
    // Near a plan: same treads, everything else nudged.
    auto near = [&](const StairPlan& old, int s, double spread) {
        Problem p = fresh(s);
        p.plan.step = old.step;
        p.plan.v = p.start = old.v;
        std::mt19937 rng(1000 + s);
        std::normal_distribution<double> noise(0.0, spread);
        if (s > 0) for (int j = 0; j < StairPlan::kVars; ++j) p.plan.v[j] += noise(rng) * p.scale[j];
        return p;
    };
    auto finish = [](Problem p, int coarse) {
        if (coarse) p.solve(60, coarse);
        p.solve(120, 30);
        const double c = p.solve(240, 30);
        return Result(c / 240.0, p.plan);
    };
    // Many coarse starts, the best ones finished, then the best few nudged and solved again.
    std::vector<Result> top;
    if (from) {
        const StairPlan old = load_stair_plan(from);
        top = best_of(24, [&](int s) { return finish(near(old, s, 0.3), 0); });
    } else {
        top = best_of(starts, [&](int s) { Problem p = fresh(s); const double c = p.solve(60, 40); return Result(c / 60.0, p.plan); });
        const std::vector<Result> coarse(top.begin(), top.begin() + std::min<size_t>(24, top.size()));
        top = best_of(coarse.size(), [&](int s) { return finish(near(coarse[s].second, 0, 0.0), 0); });
    }
    const int rounds = std::getenv("ROUNDS") ? std::atoi(std::getenv("ROUNDS")) : 3;
    for (int round = 0; round < rounds; ++round) {
        if (std::getenv("VERBOSE")) std::printf("  round %d: best %.3f, fourth %.3f\n", round, top[0].first, top[std::min<size_t>(3, top.size() - 1)].first);
        const std::vector<Result> keep(top.begin(), top.begin() + std::min<size_t>(4, top.size()));
        auto more = best_of(48, [&](int s) { return finish(near(keep[s % keep.size()].second, s + 1 + 48 * round, 0.5 + 0.5 * (s % 3)), 0); });
        more.insert(more.end(), keep.begin(), keep.end());
        std::stable_sort(more.begin(), more.end(), [](const Result& x, const Result& y) { return x.first < y.first; });
        top = more;
    }
    const double best = top[0].first;
    StairPlan plan = top[0].second;
    Problem check{plan, lim, kin, rim, {}, {}};
    check.scale.fill(1.0);
    Report rep;
    check.evaluate(plan, 1200, [](double) {}, &rep);
    // What the soft limits left, in one word. Isaac Sim legs went about 5 deg past
    // the plan; a 12x25 plan with the foot pulled back 3.4 cm at touchdown fell,
    // a 9x30 one that is OVER_LIMITS (little margin, wheel at the next stair) climbed.
    auto within = [&](double theta, double margin, double cut, double over, double least, double torque, double speed, double off, double next) {
        return rep.theta_max <= theta * kDeg && rep.theta_min >= 25 * kDeg && rep.margin >= margin && rep.cut <= cut && rep.over >= over && rep.least >= least
               && rep.torque <= torque && rep.speed <= speed * kDeg && rep.off <= off && rep.next >= next;
    };
    const char* verdict = within(145, 0.040, 0.002, 0.018, 35, 12, 350, 0.016, 0.005) ? "OK" : within(152, 0.030, 0.007, 0.015, 20, 13, 380, 0.020, 0.0) ? "MARGINAL" : "OVER_LIMITS";
    char note[600];
    std::snprintf(note, sizeof note, "%gx%g %s cost %.3f theta %.0f..%.0f deg, ZMP margin %.1f cm, wheel in stair %.1f mm, swing gap %.0f mm, standing gap %.0f mm, edge %.1f cm, overshoot %.1f cm, roll %.0f deg, motor %.0f deg/s, torque %.1f N m, load %.0f..%.0f N, gamma %.0f deg, hip height %.3f, tilt %.1f..%.1f deg, body x +-%.1f y +-%.1f z +-%.1f cm",
                  plan.riser * 100, plan.tread * 100, verdict, best, rep.theta_min / kDeg, rep.theta_max / kDeg, rep.margin * 100, rep.cut * 1000, rep.over * 1000, rep.next * 1000, rep.edge * 100, rep.off * 100,
                  rep.roll / kDeg, rep.speed / kDeg, rep.torque, rep.least, rep.load, rep.gamma / kDeg, plan.z0() - plan.x0() / plan.tread * plan.riser - plan.riser / 2, rep.tilt_lo / kDeg, rep.tilt_hi / kDeg,
                  rep.sway_x * 100, rep.sway_y * 100, rep.sway_z * 100);
    std::puts(note);
    save_stair_plan(plan, argv[3], note);
    return 0;
}
