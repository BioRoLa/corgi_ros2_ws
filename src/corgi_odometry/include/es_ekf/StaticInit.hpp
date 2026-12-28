#pragma once

#include <algorithm>
#include <deque>
#include <Eigen/Dense>

namespace estimation_model {

/// Attitude and IMU biases from samples taken while the robot is still.
struct StaticInit {
    Eigen::Quaternionf q = Eigen::Quaternionf::Identity();  ///< at the newest sample, yaw 0 in the window
    Eigen::Vector3f ba = Eigen::Vector3f::Zero();
    Eigen::Vector3f bw = Eigen::Vector3f::Zero();
    size_t samples = 0;  ///< samples averaged; 0: not enough data
    size_t age = 0;      ///< samples between the window and the newest one
};

/// a, w: accelerometer and gyro samples, oldest first, dt apart. Averages the
/// stillest `window` samples: the one whose gyro changes least. The robot may
/// still settle some time before the start signal, and the signal itself may
/// move it, so neither the newest nor a fixed older window is safe. With no
/// more than `window` samples all of them are used. The attitude is carried
/// from the window to the newest sample with the gyro.
inline StaticInit static_init(const std::deque<Eigen::Vector3f>& a, const std::deque<Eigen::Vector3f>& w,
                              size_t window, float dt) {
    StaticInit r;
    const size_t total = std::min(a.size(), w.size());
    const size_t n = std::min(window, total);
    if (n < 10) return r;

    // Spread of the gyro's block means: averaging takes the sensor noise out.
    constexpr size_t kBlocks = 5, kStep = 20;
    const size_t block = n / kBlocks;
    auto motion = [&](size_t from) {
        Eigen::Vector3f sum = Eigen::Vector3f::Zero(), square = Eigen::Vector3f::Zero();
        for (size_t b = 0; b < kBlocks; ++b) {
            Eigen::Vector3f m = Eigen::Vector3f::Zero();
            for (size_t i = 0; i < block; ++i) m += w[from + b * block + i];
            m /= static_cast<float>(block);
            sum += m;
            square += m.cwiseProduct(m);
        }
        return (square / kBlocks - (sum / kBlocks).cwiseAbs2()).sum();
    };
    size_t from = total - n;
    float least = motion(from);
    for (size_t s = from; s >= kStep;) {
        s -= kStep;
        const float m = motion(s);
        if (m < least) { least = m; from = s; }
    }

    Eigen::Vector3f a_mean = Eigen::Vector3f::Zero();
    for (size_t i = from; i < from + n; ++i) { a_mean += a[i]; r.bw += w[i]; }
    a_mean /= static_cast<float>(n);
    r.bw /= static_cast<float>(n);
    r.samples = n;
    r.age = total - n - from;
    // Gravity alignment; yaw cannot be observed. At rest a_m = -R^T g_world + ba.
    const Eigen::Vector3f g_world(0.f, 0.f, -9.81f);
    r.q = Eigen::Quaternionf::FromTwoVectors((-a_mean).normalized(), -Eigen::Vector3f::UnitZ()).normalized();
    r.ba = a_mean + r.q.toRotationMatrix().transpose() * g_world;
    for (size_t i = from + n; i < total; ++i) {
        const Eigen::Vector3f turn = (w[i] - r.bw) * dt;
        const float angle = turn.norm();
        if (angle > 1e-9f) r.q = (r.q * Eigen::Quaternionf(Eigen::AngleAxisf(angle, turn / angle))).normalized();
    }
    return r;
}

}  // namespace estimation_model
