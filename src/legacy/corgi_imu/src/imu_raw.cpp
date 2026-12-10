// imu_raw_node: the CV7's raw accel and gyro on /imu_raw at 1000 Hz, for
// corgi_leg_odom (corgi_odom_real.launch.py remaps its /imu to /imu_raw).
//
// Same body frame as /imu (x forward, y left, z up; mount.hpp), but
// linear_acceleration is the specific force: +9.81 on z when level and still.
// The orientation field is always identity; the ES-EKF estimates its own.
//
// The CV7 has one serial port, so this and imu_node cannot run together. The
// second one to start fails to open it. To run the odometry beside a gait, run
// imu_node with publish_raw:=true instead of this node.
#include "rclcpp/rclcpp.hpp"
#include "corgi_msgs/msg/imu_stamped.hpp"
#include "corgi_msgs/msg/headers.hpp"
#include "corgi_imu/cv7_raw.hpp"
#include "corgi_imu/mount.hpp"
#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("imu_raw_node");

    const auto port = node->declare_parameter<std::string>("port", "/dev/ttyTHS1");

    // Same parameter and meaning as imu_node's; both must match the real mount.
    const auto mount_rpy = node->declare_parameter<std::vector<double>>(
        "mount_rpy_deg", std::vector<double>{0.0, 0.0, 0.0});
    if (mount_rpy.size() != 3) {
        RCLCPP_FATAL(node->get_logger(), "mount_rpy_deg needs 3 values [roll, pitch, yaw], got %zu",
                     mount_rpy.size());
        return 1;
    }
    const Eigen::Quaternionf q_mount = corgi_imu::mount_from_rpy_deg(
        static_cast<float>(mount_rpy[0]), static_cast<float>(mount_rpy[1]), static_cast<float>(mount_rpy[2]));
    RCLCPP_INFO(node->get_logger(),
        "IMU mount roll %.1f pitch %.1f yaw %.1f deg ([0, 0, 0] = standard: connector forward, label up). "
        "/imu_raw: x forward, y left, z up; acceleration includes gravity.",
        mount_rpy[0], mount_rpy[1], mount_rpy[2]);

    std::unique_ptr<CV7_RAW> imu;
    try {
        imu = std::make_unique<CV7_RAW>(port, 921600, 1000);
    } catch (const std::exception& e) {
        RCLCPP_FATAL(node->get_logger(),
            "%s (%s). Is imu_node running? The panel starts it. Either press Stop IMU, or "
            "restart imu_node with publish_raw:=true and do not start this node "
            "(corgi_odom_real.launch.py start_imu_raw_node:=false). "
            "Otherwise check the port's permissions (sudo chmod 777 %s).",
            e.what(), port.c_str(), port.c_str());
        return 1;
    }

    auto pub = node->create_publisher<corgi_msgs::msg::ImuStamped>("imu_raw", 5);

    // One steady_clock / ROS time pair, to stamp samples by arrival time.
    const auto steady_epoch = std::chrono::steady_clock::now();
    const int64_t ros_epoch_ns = node->now().nanoseconds();

    std::atomic<bool> failed{false};
    std::thread imu_thread([&]() {
        try {
            imu->start();
        } catch (const std::exception& e) {
            RCLCPP_FATAL(node->get_logger(), "%s", e.what());
            failed = true;
        }
    });

    // Parameter services run here, so the publish loop never waits on them.
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    std::thread ros_thread([&executor]() { executor.spin(); });

    corgi_msgs::msg::ImuStamped msg;
    msg.header.frame_id = "imu_base";
    msg.orientation.w = 1.0;

    Eigen::Vector3f accel, gyro;
    std::chrono::steady_clock::time_point data_time;
    auto last_data = steady_epoch;
    int seq = 0;

    while (rclcpp::ok() && !failed) {
        if (!imu->wait_and_get(accel, gyro, data_time)) {
            if (std::chrono::steady_clock::now() - last_data > std::chrono::seconds(1)) {
                RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), 2000,
                                     "No IMU data for over 1 s; /imu_raw is not being published.");
            }
            continue;
        }
        last_data = data_time;

        const int64_t stamp_ns = ros_epoch_ns +
            std::chrono::duration_cast<std::chrono::nanoseconds>(data_time - steady_epoch).count();
        msg.header.seq = seq++;
        msg.header.stamp.sec = static_cast<int32_t>(stamp_ns / 1000000000LL);
        msg.header.stamp.nanosec = static_cast<uint32_t>(stamp_ns % 1000000000LL);

        // Sensor frame -> body frame (mount.hpp).
        const Eigen::Vector3f acc_body = corgi_imu::sensor_to_body(accel, q_mount);
        const Eigen::Vector3f rate_body = corgi_imu::sensor_to_body(gyro, q_mount);

        msg.linear_acceleration.x = acc_body.x();
        msg.linear_acceleration.y = acc_body.y();
        msg.linear_acceleration.z = acc_body.z();

        msg.angular_velocity.x = rate_body.x();
        msg.angular_velocity.y = rate_body.y();
        msg.angular_velocity.z = rate_body.z();

        pub->publish(msg);
    }

    imu->stop();
    executor.cancel();
    ros_thread.join();
    imu_thread.join();
    rclcpp::shutdown();
    return failed ? 1 : 0;
}
