#pragma once
/**
 * @file EncoderRates.hpp
 * @brief Joint speeds and body rates from the change of the measured angles.
 *
 * Isaac Sim's own joint velocities do not match the change of its joint
 * angles while a leg carries load (about 0.17 rad/s in theta), and its gyro
 * reads up to 5 mrad/s on a body that is held still. A real encoder counts
 * the angle, so in simulation the estimator takes its speeds from it
 * (corgi_leg_odom rates_from_angles:=true).
 */
#include <cmath>
#include <Eigen/Dense>
#include <corgi_msgs/msg/imu_stamped.hpp>
#include <corgi_msgs/msg/motor_state_stamped.hpp>

namespace sim {

class EncoderRates {
public:
    /// Replaces the velocities; false (nothing to publish) for the first and for repeated stamps.
    bool motors(corgi_msgs::msg::MotorStateStamped &m) {
        const double t = seconds(m.header);
        const corgi_msgs::msg::MotorStateStamped now = m;
        const double dt = t - motor_t_;
        const bool ok = have_motor_ && dt > 0.0;
        if (ok) {
            leg(m.module_a, last_motor_.module_a, dt);
            leg(m.module_b, last_motor_.module_b, dt);
            leg(m.module_c, last_motor_.module_c, dt);
            leg(m.module_d, last_motor_.module_d, dt);
        }
        if (ok || !have_motor_ || dt < 0.0) { last_motor_ = now; motor_t_ = t; have_motor_ = true; }
        return ok;
    }

    bool imu(corgi_msgs::msg::ImuStamped &m) {
        const double t = seconds(m.header);
        const Eigen::Quaterniond q(m.orientation.w, m.orientation.x, m.orientation.y, m.orientation.z);
        const double dt = t - imu_t_;
        const bool ok = have_imu_ && dt > 0.0;
        if (ok) {
            const Eigen::Quaterniond d = last_q_.conjugate() * q;  // turn since then, body frame
            const Eigen::Vector3d w = (d.w() < 0.0 ? -2.0 : 2.0) / dt * d.vec();
            m.angular_velocity.x = w.x(); m.angular_velocity.y = w.y(); m.angular_velocity.z = w.z();
        }
        if (ok || !have_imu_ || dt < 0.0) { last_q_ = q; imu_t_ = t; have_imu_ = true; }
        return ok;
    }

private:
    template <typename Header> static double seconds(const Header &h) { return h.stamp.sec + 1e-9 * h.stamp.nanosec; }

    /// theta' = (l - r) / 2, beta' = (l + r) / 2
    static void leg(corgi_msgs::msg::MotorState &m, const corgi_msgs::msg::MotorState &last, double dt) {
        const double theta = (m.theta - last.theta) / dt;
        const double beta = std::remainder(m.beta - last.beta, 2.0 * M_PI) / dt;
        m.velocity_r = beta - theta;
        m.velocity_l = beta + theta;
        m.velocity_h = (m.gamma - last.gamma) / dt;
    }

    corgi_msgs::msg::MotorStateStamped last_motor_;
    Eigen::Quaterniond last_q_ = Eigen::Quaterniond::Identity();
    double motor_t_ = 0.0, imu_t_ = 0.0;
    bool have_motor_ = false, have_imu_ = false;
};

}  // namespace sim
