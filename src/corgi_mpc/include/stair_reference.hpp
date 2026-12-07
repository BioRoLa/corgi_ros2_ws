#ifndef CORGI_MPC_STAIR_REFERENCE_HPP
#define CORGI_MPC_STAIR_REFERENCE_HPP

// Body reference over a known straight stair (simulation: the stair worlds of
// corgi_sim, built by worlds/make_stair_worlds.py).
//
// The stair rises along world +x: flat floor, then `steps` steps of height
// `riser` and depth `tread` starting at x = first_riser, then a landing that
// continues at the top height. Heights are relative to the floor the robot
// starts on.
//
// The body follows a smoothed copy of the terrain: the step function averaged
// over a window of `smooth` metres (so each riser becomes a ramp), sampled
// under the front and rear hips. Height is the mean of the two plus the stand
// height, pitch the slope between them (scaled by pitch_gain; nose up is
// negative pitch).

#include <algorithm>
#include <cmath>

class StairReference {
    public:
        double first_riser = 0.6;  // m, world x of the first riser
        double riser = 0.0;        // m; 0 means flat ground (reference unchanged)
        double tread = 0.3;        // m
        int steps = 3;
        double smooth = 0.3;       // m, averaging window
        double pitch_gain = 1.0;   // 1: body parallel to the hip-to-hip terrain slope, 0: level
        double hip_spacing = 0.510; // m, front to rear ABAD joint (corgi_robot::wheel_base)

        bool active() const { return riser > 0.0 && steps > 0 && tread > 0.0; }

        // Terrain height (step function) at world x.
        double terrain(double x) const {
            if (!active() || x < first_riser) return 0.0;
            int k = static_cast<int>(std::floor((x - first_riser) / tread)) + 1;
            return std::min(k, steps) * riser;
        }

        // Terrain averaged over [x - smooth/2, x + smooth/2] (exact, so it is
        // piecewise linear: each riser becomes a ramp `smooth` long).
        double smoothed(double x) const {
            if (!active()) return 0.0;
            if (smooth <= 0.0) return terrain(x);
            return (area(x + smooth / 2.0) - area(x - smooth / 2.0)) / smooth;
        }
        // d/dx of smoothed().
        double smoothed_slope(double x) const {
            if (!active() || smooth <= 0.0) return 0.0;
            return (terrain(x + smooth / 2.0) - terrain(x - smooth / 2.0)) / smooth;
        }

        // Ground height under the body and pitch for the body centre at x.
        double ground(double x) const {
            return 0.5 * (smoothed(x + hip_spacing / 2.0) + smoothed(x - hip_spacing / 2.0));
        }
        double pitch(double x) const {
            const double rise = smoothed(x + hip_spacing / 2.0) - smoothed(x - hip_spacing / 2.0);
            return -pitch_gain * std::atan2(rise, hip_spacing);
        }

        // d/dx of ground() and pitch().
        double ground_slope(double x) const {
            return 0.5 * (smoothed_slope(x + hip_spacing / 2.0) + smoothed_slope(x - hip_spacing / 2.0));
        }
        double pitch_slope(double x) const {
            const double rise = smoothed(x + hip_spacing / 2.0) - smoothed(x - hip_spacing / 2.0);
            const double drise = smoothed_slope(x + hip_spacing / 2.0) - smoothed_slope(x - hip_spacing / 2.0);
            return -pitch_gain * hip_spacing * drise / (hip_spacing * hip_spacing + rise * rise);
        }

    private:
        // Integral of terrain() from first_riser to x.
        double area(double x) const {
            const double u = x - first_riser;
            if (u <= 0.0) return 0.0;
            const int full = std::min(static_cast<int>(std::floor(u / tread)), steps);
            double a = riser * tread * full * (full + 1) / 2.0;  // whole treads 1..full
            if (full < steps) a += (full + 1) * riser * (u - full * tread);
            else a += steps * riser * (u - steps * tread);       // landing
            return a;
        }
};

#endif // CORGI_MPC_STAIR_REFERENCE_HPP
