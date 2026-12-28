#pragma once

#include <algorithm>
#include <deque>
#include <Eigen/Dense>

namespace estimation_model {

/// Attitude and IMU biases from samples taken while the robot is still.
struct StaticInit {
    Eigen::Quaternionf q = Eigen::Quaternionf::Identity();  ///< at the newest sample, yaw 0 at the still ones
    Eigen::Vector3f ba = Eigen::Vector3f::Zero();
    Eigen::Vector3f bw = Eigen::Vector3f::Zero();
    Eigen::Vector3f w_mean = Eigen::Vector3f::Zero();
    size_t samples = 0;  ///< still samples used; 0: not enough data
};

/// a, w: accelerometer and gyro samples, oldest first, dt apart. The newest
/// `skip` are not taken as still (the start signal may already have moved the
/// robot); the attitude is carried through them with the gyro.
inline StaticInit static_init(const std::deque<Eigen::Vector3f>& a, const std::deque<Eigen::Vector3f>& w,
                              size_t skip, float dt) {
    StaticInit r;
    const size_t total = std::min(a.size(), w.size());
    const size_t n = total > skip ? total - skip : 0;
    if (n < 10) return r;
    Eigen::Vector3f a_sum = Eigen::Vector3f::Zero(), w_sum = Eigen::Vector3f::Zero();
    for (size_t i = 0; i < n; ++i) { a_sum += a[i]; w_sum += w[i]; }
    const Eigen::Vector3f a_mean = a_sum / static_cast<float>(n);
    r.w_mean = w_sum / static_cast<float>(n);
    r.samples = n;
    // Gravity alignment; yaw cannot be observed. At rest a_m = -R^T g_world + ba.
    const Eigen::Vector3f g_world(0.f, 0.f, -9.81f);
    r.q = Eigen::Quaternionf::FromTwoVectors((-a_mean).normalized(), -Eigen::Vector3f::UnitZ()).normalized();
    r.ba = a_mean + r.q.toRotationMatrix().transpose() * g_world;
    r.bw = r.w_mean;
    for (size_t i = n; i < total; ++i) {
        const Eigen::Vector3f turn = (w[i] - r.bw) * dt;
        const float angle = turn.norm();
        if (angle > 1e-9f) r.q = (r.q * Eigen::Quaternionf(Eigen::AngleAxisf(angle, turn / angle))).normalized();
    }
    return r;
}

}  // namespace estimation_model
