#ifndef CORGI_FORCE_ESTIMATION_FRAME_TRANSFORM_HPP
#define CORGI_FORCE_ESTIMATION_FRAME_TRANSFORM_HPP

#include <Eigen/Geometry>
#include "corgi_utils/leg_frame.hpp"
#include <array>
#include <cmath>
#include <stdexcept>

namespace corgi_force {
// Joint angles above the hardware boundary are the same on every leg and go
// into LegModel as they are (CONVENTIONS.md section 3): the sim driver and the
// robot bridge do the per-leg conversion. What is left per leg is geometry:
// where the leg model's frame (x back, y outward, z up) sits in the body.
struct LegFrame {
    Eigen::Matrix3d body_from_leg = Eigen::Matrix3d::Identity();
};

inline LegFrame leg_frame(int module) {
    if (module < 0 || module >= 4) throw std::out_of_range("Invalid module index");
    LegFrame frame;
    frame.body_from_leg = Eigen::Vector3d(-1.0, corgi::hip_side_y(module), 1.0).asDiagonal();
    return frame;
}

// The IMU publishes the body frame (x forward, y left, z up) on the robot and
// in the sim alike since the hardware mirror was removed (CONVENTIONS.md
// section 6).
inline bool body_rotation(const Eigen::Quaterniond& imu, Eigen::Matrix3d& world_from_body) {
    if (!imu.coeffs().allFinite() || imu.norm() < 1e-12) return false;
    world_from_body = imu.normalized().toRotationMatrix();
    return true;
}

// Weight of the leg itself, as generalized gravity forces on the motors.
// Beta turns the whole linkage rigidly, so the leg centre of mass in the leg
// frame is Rot(beta) * (0, cz(theta)) with cz < 0 below the hip (the linkage is
// symmetric, so it stays on the leg axis); the ABAD joint additionally carries
// the module's sideways centre-of-mass offset. Only mass moments are needed:
//   m_cz       = M * cz            (kg m)
//   m_cz_theta = M * dcz/dtheta    (kg m / rad)
//   m_d_abad   = M_module * d      (kg m)
struct LegGravity {
    double m_cz = 0.0, m_cz_theta = 0.0, m_d_abad = 0.0;

    // Motor-coordinate torque the leg weight applies to the joints (N m), for
    // model beta and world_from_leg. A motor must apply the negative of this to
    // hold the leg against gravity.
    Eigen::Vector3d motor_torque(double beta, const Eigen::Matrix3d& world_from_leg,
                                 double g = 9.81) const {
        Eigen::Vector3d gravity = world_from_leg.transpose() * Eigen::Vector3d(0.0, 0.0, -g);
        double sb = std::sin(beta), cb = std::cos(beta);
        // U = -(gx * x + gz * z) with x = -cz sin(beta), z = cz cos(beta).
        double q_beta = -m_cz * (gravity.x() * cb + gravity.z() * sb);
        double q_theta = m_cz_theta * (-gravity.x() * sb + gravity.z() * cb);
        double q_gamma = -m_d_abad * gravity.z();
        // Model joint torques: theta = (phi_L - phi_R) / 2, beta = (phi_L + phi_R) / 2.
        return {0.5 * (q_theta + q_beta), 0.5 * (q_beta - q_theta), q_gamma};
    }
};
} // namespace corgi_force
#endif
