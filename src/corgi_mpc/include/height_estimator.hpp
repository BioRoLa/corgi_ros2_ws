#ifndef HEIGHT_ESTIMATOR_HPP
#define HEIGHT_ESTIMATOR_HPP

#include <algorithm>
#include <array>

// CoM height above the standing feet: the legs' measured height, smoothed with
// the vertical speed. Integrated odometry drifts (some cm in 20 s), this does
// not. The ground under the standing feet counts as level.
class HeightEstimator {
    public:
        explicit HeightEstimator(double tau = 0.1) : tau_(tau) {}  // s

        // foot_z: contact points relative to the CoM, world z up (negative).
        double step(const std::array<double, 4> &foot_z, const std::array<bool, 4> &standing, double vz, double dt) {
            double sum = 0.0;
            int n = 0;
            for (int i = 0; i < 4; ++i) {
                if (!standing[i]) continue;
                sum -= foot_z[i];
                ++n;
            }
            if (!started_) {
                if (n == 0) return height_;
                height_ = sum / n;
                started_ = true;
                return height_;
            }
            height_ += vz * dt;
            if (n > 0) height_ += std::min(1.0, dt / tau_) * (sum / n - height_);
            return height_;
        }

    private:
        double tau_;
        double height_ = 0.0;
        bool started_ = false;
};

#endif // HEIGHT_ESTIMATOR_HPP
