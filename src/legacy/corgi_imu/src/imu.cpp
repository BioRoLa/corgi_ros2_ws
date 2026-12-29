#include "rclcpp/rclcpp.hpp"
#include "corgi_msgs/msg/imu_stamped.hpp"
#include "corgi_msgs/msg/headers.hpp"
#include "corgi_msgs/srv/imu.hpp"
#include "corgi_imu/cv7.hpp"
#include "corgi_imu/mount.hpp"
#include <sys/time.h>
#include <mutex>
#include <thread>
#include <memory>
#include <string>
#include <vector>

std::shared_ptr<CV7_AHRS> imu;
std::mutex cb_lock;

enum SensorMode {
    REST = 0,
    CALIBRATION = 1,
    SENSOR = 2,
    RESET = 3
};

int mode = REST;

void handle_imu_service(
    const std::shared_ptr<corgi_msgs::srv::Imu::Request> req,
    std::shared_ptr<corgi_msgs::srv::Imu::Response> res,
    rclcpp::Logger logger)
{
    std::lock_guard<std::mutex> lock(cb_lock);
    switch (req->mode) {
        case REST:
            mode = REST;
            res->mode = REST;
            RCLCPP_INFO(logger, "Mode set to REST");
            break;
        case CALIBRATION:
            RCLCPP_INFO(logger, "Calibrating...");
            mode = SENSOR;
            res->mode = SENSOR;
            imu->calibrate(1000);  // 1 second averaging
            break;
        case RESET:
            mode = RESET;
            res->mode = RESET;
            RCLCPP_INFO(logger, "Mode set to RESET");
            break;
        case SENSOR:
            mode = SENSOR;
            res->mode = SENSOR;
            RCLCPP_INFO(logger, "Mode set to SENSOR");
            break;
        default:
            RCLCPP_INFO(logger, "Invalid mode");
            break;
    }
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("imu_node");

    printf("Starting IMU node\n");

    // The sensor's mounting relative to the body, as MicroStrain specifies it:
    // the printed axes' roll, pitch, yaw in degrees relative to the body FRD
    // frame (mount.hpp). [0, 0, 0] is the standard installation: connector
    // (+x arrow) forward, label up.
    const auto mount_rpy = node->declare_parameter<std::vector<double>>(
        "mount_rpy_deg", std::vector<double>{0.0, 0.0, 0.0});
    if (mount_rpy.size() != 3) {
        RCLCPP_FATAL(node->get_logger(), "mount_rpy_deg needs 3 values [roll, pitch, yaw], got %zu",
                     mount_rpy.size());
        return 1;
    }
    const Eigen::Quaternionf q_mount = corgi_imu::mount_from_rpy_deg(
        static_cast<float>(mount_rpy[0]), static_cast<float>(mount_rpy[1]), static_cast<float>(mount_rpy[2]));
    const Eigen::Matrix3f m = q_mount.toRotationMatrix();
    const bool standard = m.isApprox(Eigen::Matrix3f::Identity(), 1e-4f);
    RCLCPP_INFO(node->get_logger(),
        "IMU mount roll %.1f pitch %.1f yaw %.1f deg%s; sensor x -> body FRD (%.0f, %.0f, %.0f). "
        "/imu: x forward, y left, z up; orientation and angular_velocity agree in sign (CONVENTIONS.md).",
        mount_rpy[0], mount_rpy[1], mount_rpy[2], standard ? " (standard: connector forward, label up)" : "",
        m(0, 0), m(1, 0), m(2, 0));
    if (!standard) {
        RCLCPP_WARN(node->get_logger(),
            "IMU is NOT in the standard mount; check it with the push test and check_imu_frames.py.");
    }

    const auto port = node->declare_parameter<std::string>("port", "/dev/ttyTHS1");

    // Also publish /imu_raw (as imu_raw_node does) for corgi_odometry, so the
    // odometry can run beside a gait. Off by default: it adds the raw fields to
    // the CV7's stream (about 55% -> 86% of the 921600 baud link), which /imu
    // shares, and that is not yet checked on the robot.
    const bool publish_raw = node->declare_parameter<bool>("publish_raw", false);

    imu = std::make_shared<CV7_AHRS>(port, 921600, 1000, 500);

    auto pub = node->create_publisher<corgi_msgs::msg::ImuStamped>("imu", 1);

    rclcpp::Publisher<corgi_msgs::msg::ImuStamped>::SharedPtr raw_pub;
    if (publish_raw) {
        raw_pub = node->create_publisher<corgi_msgs::msg::ImuStamped>("imu_raw", 5);
        // Runs on the device thread, once per sample; see imu_raw.cpp for the message.
        imu->set_raw_callback(
            [node, raw_pub, q_mount, seq = 0](const Eigen::Vector3f& accel, const Eigen::Vector3f& gyro) mutable {
                corgi_msgs::msg::ImuStamped raw;
                raw.header.seq = seq++;
                raw.header.stamp = node->now();
                raw.header.frame_id = "imu_base";
                raw.orientation.w = 1.0;
                const Eigen::Vector3f a = corgi_imu::sensor_to_body(accel, q_mount);
                const Eigen::Vector3f w = corgi_imu::sensor_to_body(gyro, q_mount);
                raw.linear_acceleration.x = a.x();
                raw.linear_acceleration.y = a.y();
                raw.linear_acceleration.z = a.z();
                raw.angular_velocity.x = w.x();
                raw.angular_velocity.y = w.y();
                raw.angular_velocity.z = w.z();
                raw_pub->publish(raw);
            });
        RCLCPP_INFO(node->get_logger(),
            "Also publishing /imu_raw: 1000 Hz scaled accel (gravity kept) and gyro, for corgi_odometry.");
    }

    auto srv = node->create_service<corgi_msgs::srv::Imu>(
        "imu_service",
        [node](const std::shared_ptr<corgi_msgs::srv::Imu::Request> req,
               std::shared_ptr<corgi_msgs::srv::Imu::Response> res) {
            handle_imu_service(req, res, node->get_logger());
        }
    );

    std::thread imu_thread([&]() {
        imu->start();
    });

    rclcpp::Rate rate(1000);

    corgi_msgs::msg::ImuStamped imu_msg;
    corgi_msgs::msg::Headers headers_msg;
    headers_msg.frame_id = "imu_base";

    Eigen::Vector3f acceleration, twist;
    Eigen::Quaternionf orientation;
    int seq = 0;

    while (rclcpp::ok()) {
        imu->get(acceleration, twist, orientation);

        timeval currentTime;
        gettimeofday(&currentTime, nullptr);

        headers_msg.seq = seq++;
        headers_msg.stamp.sec = currentTime.tv_sec;
        headers_msg.stamp.nanosec = currentTime.tv_usec * 1000;
        
        imu_msg.header = headers_msg;

        // Sensor frame -> /imu body frame (mount.hpp).
        const Eigen::Vector3f acc_body = corgi_imu::sensor_to_body(acceleration, q_mount);
        const Eigen::Vector3f rate_body = corgi_imu::sensor_to_body(twist, q_mount);
        const Eigen::Quaternionf body_orientation = corgi_imu::attitude_to_body(orientation, q_mount);

        imu_msg.linear_acceleration.x = acc_body.x();
        imu_msg.linear_acceleration.y = acc_body.y();
        imu_msg.linear_acceleration.z = acc_body.z();

        imu_msg.angular_velocity.x = rate_body.x();
        imu_msg.angular_velocity.y = rate_body.y();
        imu_msg.angular_velocity.z = rate_body.z();

        imu_msg.orientation.x = body_orientation.x();
        imu_msg.orientation.y = body_orientation.y();
        imu_msg.orientation.z = body_orientation.z();
        imu_msg.orientation.w = body_orientation.w();

        pub->publish(imu_msg);

        rclcpp::spin_some(node);
        rate.sleep();
    }

    RCLCPP_INFO(node->get_logger(), "Shutting down IMU node...");
    imu->stop();
    imu_thread.join();
    imu->set_raw_callback(nullptr);  // it holds the node and raw_pub; release them first
    rclcpp::shutdown();
    return 0;
}
