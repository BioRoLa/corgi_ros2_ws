// CV7 raw stream: scaled accel + scaled gyro at up to 1000 Hz, for the
// odometry's ES-EKF. No AHRS output: the accel keeps gravity in it (specific
// force), which is what corgi_leg_odom needs and what imu_node's /imu does not
// carry.
//
// Ported from legacy/dev's cx5_raw.hpp (5e846406). The robot's sensor is a
// CV7, so this uses cv7.hpp's connection and commands instead of the CX5's.
#ifndef IMU_CV7_RAW_HPP
#define IMU_CV7_RAW_HPP

#include "corgi_imu/cv7.hpp"

#include <condition_variable>

class CV7_RAW {
public:
    CV7_RAW(const std::string& port, uint32_t baud, uint16_t sample_rate)
        : sample_rate_(sample_rate)
    {
        if (sample_rate_ == 0)
            throw std::runtime_error("ERROR: IMU sample rate must be greater than zero!");

        utils_ = assign_serial(port, baud);

        if (commands_base::ping(*utils_->device) != CmdResult::ACK_OK)
            throw std::runtime_error("ERROR: Could not ping the device!");
    }

    // Configure the device, then read it until stop(). Throws if a command fails.
    void start() {
        auto& device = *utils_->device;

        uint16_t base_rate = 0;
        if (commands_3dm::getBaseRate(device, data_sensor::DESCRIPTOR_SET, &base_rate) != CmdResult::ACK_OK)
            throw std::runtime_error("ERROR: Could not get sensor base rate!");
        if (sample_rate_ > base_rate)
            throw std::runtime_error("ERROR: Sensor sample rate exceeds the CV7 base rate!");

        // Accel first: on_gyro() marks the pair complete.
        const uint16_t decimation = base_rate / sample_rate_;
        const std::array<DescriptorRate, 2> descriptors = {{
            { data_sensor::DATA_ACCEL_SCALED, decimation },
            { data_sensor::DATA_GYRO_SCALED,  decimation },
        }};
        if (commands_3dm::writeMessageFormat(device, data_sensor::DESCRIPTOR_SET, descriptors.size(), descriptors.data()) != CmdResult::ACK_OK)
            throw std::runtime_error("ERROR: Could not set sensor message format!");

        // An earlier imu_node leaves the filter stream on until the next power
        // cycle. Empty its format; imu_node writes its own again at start-up.
        if (commands_3dm::writeMessageFormat(device, data_filter::DESCRIPTOR_SET, 0, nullptr) != CmdResult::ACK_OK)
            throw std::runtime_error("ERROR: Could not clear filter message format!");

        // Identity, as in cv7.hpp: data in the printed sensor frame (FRD). The
        // node applies the mount and the ROS frame (mount.hpp).
        if (commands_3dm::writeSensor2VehicleTransformEuler(device, 0.0f, 0.0f, 0.0f) != CmdResult::ACK_OK)
            throw std::runtime_error("ERROR: Could not set sensor-to-vehicle transformation!");

        device.registerDataCallback<data_sensor::ScaledAccel, CV7_RAW, &CV7_RAW::on_accel>(handlers_[0], this);
        device.registerDataCallback<data_sensor::ScaledGyro,  CV7_RAW, &CV7_RAW::on_gyro>(handlers_[1], this);

        if (commands_base::resume(device) != CmdResult::ACK_OK)
            throw std::runtime_error("ERROR: Could not resume the device!");

        while (running_) {
            device.update();
        }
    }

    // Block until the next sample, then copy it out: specific force [m/s^2] and
    // rate [rad/s], both in the sensor frame. False if none came within 5 ms.
    bool wait_and_get(Eigen::Vector3f& accel, Eigen::Vector3f& gyro,
                      std::chrono::steady_clock::time_point& data_time) {
        std::unique_lock<std::mutex> lk(mutex_);
        if (!data_cv_.wait_for(lk, std::chrono::milliseconds(5), [this] { return new_data_; }))
            return false;
        new_data_ = false;
        accel     = accel_;
        gyro      = gyro_;
        data_time = data_time_;
        return true;
    }

    void stop() { running_ = false; }

private:
    void on_accel(const data_sensor::ScaledAccel& data, Timestamp /*timestamp*/) {
        constexpr float G = 9.80665f;  // ScaledAccel is in g
        std::lock_guard<std::mutex> lk(mutex_);
        accel_ = Eigen::Vector3f(data.scaled_accel) * G;
    }

    void on_gyro(const data_sensor::ScaledGyro& data, Timestamp /*timestamp*/) {
        {
            std::lock_guard<std::mutex> lk(mutex_);
            gyro_      = Eigen::Vector3f(data.scaled_gyro);
            data_time_ = std::chrono::steady_clock::now();
            new_data_  = true;
        }
        data_cv_.notify_one();
    }

    std::unique_ptr<Utils> utils_;
    uint16_t sample_rate_;
    std::atomic<bool> running_{true};
    DispatchHandler handlers_[2];

    std::mutex mutex_;
    std::condition_variable data_cv_;
    bool new_data_ = false;
    Eigen::Vector3f accel_ = Eigen::Vector3f::Zero();
    Eigen::Vector3f gyro_  = Eigen::Vector3f::Zero();
    std::chrono::steady_clock::time_point data_time_;
};

#endif  // IMU_CV7_RAW_HPP
