// From the CV7's own frames to the /imu convention (CONVENTIONS.md).
//
// The CV7 reports in its printed sensor frame: x along the long side toward
// the connector, y right, z out of the bottom (FRD), and its attitude
// relative to a north-east-down world. MicroStrain's standard installation
// is that frame aligned with the vehicle: connector forward, label up.
// The driver (cv7.hpp) writes an identity sensor-to-vehicle transform at
// start-up, so every quantity -- vectors and quaternion -- comes out in the
// printed sensor frame, whatever was saved in the device.
//
// /imu is ROS REP-103: body x forward, y left, z up (FLU), orientation
// relative to a z-up world, so roll/pitch/yaw are about +x/+y/+z and agree in
// sign with angular_velocity (nose DOWN is +pitch and +wy).
//
// Two fixed rotations get there:
//   R_bs   the mount: sensor frame -> body FRD, from the node's mount_rpy_deg
//          parameter = the sensor's roll, pitch, yaw relative to the body FRD
//          frame (MicroStrain's mounting angles; R_bs = Rz(yaw) Ry(pitch) Rx(roll)).
//          [0, 0, 0] is the standard mount.
//   F      FRD -> FLU and NED -> north-west-up: Rx(pi) = diag(1, -1, -1).
//
//   v_imu = F R_bs v_sensor
//   q_imu = F (q_sensor R_bs^-1) F        (q_sensor: sensor -> NED)
#pragma once

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <cmath>

namespace corgi_imu {

inline Eigen::Quaternionf mount_from_rpy_deg(float roll_deg, float pitch_deg, float yaw_deg)
{
    const float d = static_cast<float>(M_PI) / 180.0f;
    return (Eigen::AngleAxisf(yaw_deg * d, Eigen::Vector3f::UnitZ()) *
            Eigen::AngleAxisf(pitch_deg * d, Eigen::Vector3f::UnitY()) *
            Eigen::AngleAxisf(roll_deg * d, Eigen::Vector3f::UnitX())).normalized();
}

inline const Eigen::Quaternionf& frd_to_flu()
{
    static const Eigen::Quaternionf q(0.0f, 1.0f, 0.0f, 0.0f);  // Rx(pi)
    return q;
}

// A sensor-frame vector (rate, acceleration) in the /imu body frame.
inline Eigen::Vector3f sensor_to_body(const Eigen::Vector3f& v_sensor, const Eigen::Quaternionf& q_mount)
{
    return frd_to_flu() * (q_mount * v_sensor);
}

// The sensor's NED attitude as the /imu body attitude in the z-up world.
inline Eigen::Quaternionf attitude_to_body(const Eigen::Quaternionf& q_sensor, const Eigen::Quaternionf& q_mount)
{
    Eigen::Quaternionf q = frd_to_flu() * q_sensor * q_mount.conjugate() * frd_to_flu();
    q.normalize();
    if (q.w() < 0.0f) q.coeffs() *= -1.0f;  // one sign, so bags read cleanly
    return q;
}

}  // namespace corgi_imu
