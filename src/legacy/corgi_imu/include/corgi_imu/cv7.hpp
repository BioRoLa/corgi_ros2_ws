#ifndef IMU_CV7_HPP
#define IMU_CV7_HPP

#ifndef SIMULATION
#ifndef DEBUG
#define DEBUG
#endif
#include <mip/mip_all.hpp>
#include <mip/mip_device.hpp>
#include <mip/platform/serial_connection.hpp>
#include <mip/mip_logging.h>
#include <array>
#include <vector>
#include <chrono>
#include <thread>
#include <stdexcept>
#include <stdarg.h>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <memory>
#include <mutex>
#include <atomic>
#include <functional>
#include "math.h"

using namespace mip;  

Timestamp getCurrentTimestamp(){
    using namespace std::chrono;
    return duration_cast<milliseconds>( steady_clock::now().time_since_epoch() ).count();
}

struct Utils{
    std::unique_ptr<Connection> connection;
    std::unique_ptr<DeviceInterface> device;
    uint8_t buffer[1024];
};

std::unique_ptr<Utils> assign_serial(std::string port, uint32_t baud){
    auto utils = std::unique_ptr<Utils>(new Utils());
    // connect the device by serial port
    if( baud == 0 )
        throw std::runtime_error("Serial baud rate must be a decimal integer greater than 0.");

    using SerialConnection = mip::platform::SerialConnection;
    utils->connection = std::unique_ptr<SerialConnection>(new SerialConnection(port, baud));
    utils->device = std::unique_ptr<mip::DeviceInterface>(new mip::DeviceInterface(utils->connection.get(), utils->buffer, sizeof(utils->buffer), mip::C::mip_timeout_from_baudrate(baud), 500));

    if( !utils->connection->connect() )
        throw std::runtime_error("Failed to open the connection");

    return utils;
}

void disconnect_utils(std::unique_ptr<Utils>& utils){
    if(utils){
        utils->device.reset();
        utils->connection.reset();
        utils.reset();
    }
}

// void exit_gracefully(const char *message){
//     if(message)
//         printf("%s\n", message);
//     exit(0);
// }

class CV7_AHRS {
    public:
        CV7_AHRS(std::string port, uint32_t baud, uint16_t _sensor_sample_rate, uint16_t _filter_sample_rate) {
            utils = assign_serial(port, baud);
            
            if(commands_base::ping(*utils->device) != CmdResult::ACK_OK)
                throw std::runtime_error("ERROR: Could not ping the device!");

            sensor_sample_rate = _sensor_sample_rate;
            filter_sample_rate = _filter_sample_rate;

            if (sensor_sample_rate == 0 || filter_sample_rate == 0)
                throw std::runtime_error("ERROR: IMU sample rates must be greater than zero!");
            
            // if(commands_3dm::writeUartBaudrate(*utils->device, baud) != CmdResult::ACK_OK) {
            //     throw std::runtime_error("ERROR: Could not set the device baudrate!");
            // }
            // sleep(0.3);
            // disconnect_utils(utils);
            // utils = assign_serial(port, baud);
            // if(commands_3dm::saveUartBaudrate(*utils->device) != CmdResult::ACK_OK) {
            //     throw std::runtime_error("ERROR: Could not save the device baudrate!");
            // }
            

            // if(commands_base::setIdle(*utils->device) != CmdResult::ACK_OK) {

            //     // auto utils = std::unique_ptr<Utils>(new Utils());
            //     utils = assign_serial(port, baud);
            //     if(commands_base::setIdle(*utils->device) != CmdResult::ACK_OK) {
            //         throw std::runtime_error("ERROR: Could not set the device idel!");
            //     };
            // }
            
            // else if( baud != default_baud_rate ){
            //     if(commands_3dm::writeUartBaudrate(*utils->device, baud) != CmdResult::ACK_OK) {
            //         throw std::runtime_error("ERROR: Could not set the device baudrate!");
            //     }
            //     sleep(1);
            //     if(commands_3dm::saveUartBaudrate(*utils->device) != CmdResult::ACK_OK) {
            //         throw std::runtime_error("ERROR: Could not save the device baudrate!");
            //     }
            //     disconnect_utils(utils);
            //     utils = assign_serial(port, baud);
            // }

            acceleration = Eigen::Vector3f::Zero();
            twist = Eigen::Vector3f::Zero();
            attitude = Eigen::Quaternionf::Identity();
            twist_bias = Eigen::Vector3f::Zero();
            running = false;
        }

        void start() {
            running = true;
            std::unique_ptr<DeviceInterface>& device = utils->device;

            // // while (commands_base::ping(*device) != CmdResult::ACK_OK){
            // //     sleep(0.5);
            // //     std::cout << "while loop\n";
            // // }
            // if(commands_base::ping(*device) != CmdResult::ACK_OK)
            //     throw std::runtime_error("ERROR: Could not ping the device!");
            // if(commands_base::setIdle(*device) != CmdResult::ACK_OK)
            //     throw std::runtime_error("ERROR: Could not set the device to idle!");
            // if(commands_3dm::defaultDeviceSettings(*device) != CmdResult::ACK_OK)
            //     throw std::runtime_error("ERROR: Could not load default device settings!");

            if(commands_base::ping(*device) != CmdResult::ACK_OK)
                throw std::runtime_error("ERROR: Could not ping the device!");
            // while (commands_base::ping(*device) != CmdResult::ACK_OK){
            //     std::this_thread::sleep_for(std::chrono::milliseconds(500));
            //     std::cout << "Waiting for connection ...\n";
            // }

            uint16_t sensor_base_rate;
            if(commands_3dm::getBaseRate(*device, data_sensor::DESCRIPTOR_SET, &sensor_base_rate) != CmdResult::ACK_OK)
                throw std::runtime_error("ERROR: Could not get sensor base rate format!");

            if(sensor_sample_rate > sensor_base_rate)
                throw std::runtime_error("ERROR: Sensor sample rate exceeds the CV7 base rate!");

            const uint16_t sensor_decimation = sensor_base_rate / sensor_sample_rate;
            std::vector<DescriptorRate> sensor_descriptors = {
                { data_sensor::DATA_COMP_QUATERNION, sensor_decimation },
            };
            // Raw stream for set_raw_callback(), accel before gyro: on_scaled_gyro()
            // completes the pair. This is about 28 kB/s more on the UART.
            if (raw_callback) {
                sensor_descriptors.push_back({ data_sensor::DATA_ACCEL_SCALED, sensor_decimation });
                sensor_descriptors.push_back({ data_sensor::DATA_GYRO_SCALED,  sensor_decimation });
            }

            if(commands_3dm::writeMessageFormat(*device, data_sensor::DESCRIPTOR_SET, sensor_descriptors.size(), sensor_descriptors.data()) != CmdResult::ACK_OK)
                throw std::runtime_error("ERROR: Could not set sensor message format!");

            // Identity sensor-to-vehicle transform: every output below is in the
            // printed sensor frame (FRD), and the quaternion is sensor -> NED.
            // The mount and the ROS frame are applied by the node (mount.hpp).
            // Written every start so a transform saved in the device cannot
            // leak in. Until 2026-12-01 this wrote roll = pi, which MicroStrain
            // applies to some outputs and not others, and the host undid it.
            if(commands_3dm::writeSensor2VehicleTransformEuler(*device, 0.0f, 0.0f, 0.0f) != CmdResult::ACK_OK)
                throw std::runtime_error("ERROR: Could not set sensor-to-vehicle transformation!");
            
            uint16_t filter_base_rate;
            if(commands_3dm::getBaseRate(*device, data_filter::DESCRIPTOR_SET, &filter_base_rate) != CmdResult::ACK_OK)
                throw std::runtime_error("ERROR: Could not get filter base rate format!");

            if(filter_sample_rate > filter_base_rate)
                throw std::runtime_error("ERROR: Filter sample rate exceeds the CV7 base rate!");

            const uint16_t filter_decimation = filter_base_rate / filter_sample_rate;
            std::array<DescriptorRate, 3> filter_descriptors = {{
                { data_filter::DATA_COMPENSATED_ACCELERATION, filter_decimation },
                { data_filter::DATA_COMPENSATED_ANGULAR_RATE, filter_decimation },
                { data_filter::DATA_GRAVITY_VECTOR,           filter_decimation },
            }};

            if(commands_3dm::writeMessageFormat(*device, data_filter::DESCRIPTOR_SET, filter_descriptors.size(), filter_descriptors.data()) != CmdResult::ACK_OK)
                throw std::runtime_error("ERROR: Could not set filter message format!");

            if(commands_3dm::writeComplementaryFilter(*device, true, false, 10., 1.) != CmdResult::ACK_OK)
                throw std::runtime_error("ERROR: Could not set north complement off!");

            // CV7 initializes from its saved configuration at power-up. A filter
            // reset is not required before starting the configured data streams.

            DispatchHandler sensor_data_handlers[4];
            device->registerExtractor(sensor_data_handlers[0], &raw_attitude);
            device->registerExtractor(sensor_data_handlers[1], &raw_gyro);
            device->registerExtractor(sensor_data_handlers[2], &raw_accel);
            device->registerExtractor(sensor_data_handlers[3], &g);

            DispatchHandler raw_data_handlers[2];
            if (raw_callback) {
                device->registerDataCallback<data_sensor::ScaledAccel, CV7_AHRS, &CV7_AHRS::on_scaled_accel>(raw_data_handlers[0], this);
                device->registerDataCallback<data_sensor::ScaledGyro,  CV7_AHRS, &CV7_AHRS::on_scaled_gyro>(raw_data_handlers[1], this);
            }

            // bool filter_state_ahrs = false;
            
            while(running) {
                device->update();
                // if((!filter_state_ahrs)){
                //     if (filter_status.filter_state == data_filter::FilterMode::AHRS) filter_state_ahrs = true;
                //     else continue;
                // }
                std::lock_guard<std::mutex> lock(_imu_mutex);
                attitude = Eigen::Quaternionf(raw_attitude.q[0], raw_attitude.q[1], raw_attitude.q[2], raw_attitude.q[3]);
                // Sensor frame. Comp accel is the specific force (-g at rest)
                // and the gravity vector is +g in the same frame, so their sum
                // is the gravity-free acceleration.
                acceleration = Eigen::Vector3f(raw_accel.accel) + Eigen::Vector3f(g.gravity);
                twist = Eigen::Vector3f(raw_gyro.gyro) - twist_bias;
            }
        }

        void calibrate(int block_time_ms, bool calibrate_gravity = false){
            Eigen::Vector3f acceleration_;
            Eigen::Vector3f twist_;
            Eigen::Quaternionf attitude_;
            Eigen::Vector3f t_sum(0, 0, 0);
            for (int i = 0; i < 1000; i++) {
                this->get(acceleration_, twist_, attitude_);
                std::this_thread::sleep_for(std::chrono::microseconds(900));
                t_sum += twist_;
            }
            twist_bias = t_sum / 1000.0;
        }

        void get(Eigen::Vector3f &acceleration_, Eigen::Vector3f &twist_, Eigen::Quaternionf &attitude_){
            std::lock_guard<std::mutex> lock(_imu_mutex);
            acceleration_ = acceleration;
            twist_ = twist;
            attitude_ = attitude;
        }

        void stop() {
            running = false;
        }

        // Scaled accel [m/s^2, gravity kept] and gyro [rad/s] in the sensor
        // frame, once per sample at the sensor rate, on the device thread.
        using RawCallback = std::function<void(const Eigen::Vector3f&, const Eigen::Vector3f&)>;

        // Call before start(). Adds the raw fields to the sensor stream.
        void set_raw_callback(RawCallback cb) {
            raw_callback = std::move(cb);
        }

    private:
        void on_scaled_accel(const data_sensor::ScaledAccel& data, Timestamp /*timestamp*/) {
            constexpr float G = 9.80665f;  // ScaledAccel is in g
            raw_scaled_accel = Eigen::Vector3f(data.scaled_accel) * G;
        }

        void on_scaled_gyro(const data_sensor::ScaledGyro& data, Timestamp /*timestamp*/) {
            raw_callback(raw_scaled_accel, Eigen::Vector3f(data.scaled_gyro));
        }

        RawCallback raw_callback;
        Eigen::Vector3f raw_scaled_accel = Eigen::Vector3f::Zero();
        data_filter::CompAngularRate raw_gyro;
        data_filter::CompAccel raw_accel;
        data_sensor::CompQuaternion raw_attitude;
        data_filter::GravityVector g;
        uint16_t sensor_sample_rate;
        uint16_t filter_sample_rate;
        std::unique_ptr<Utils> utils;
        Eigen::Vector3f acceleration;
        Eigen::Vector3f twist;
        Eigen::Quaternionf attitude;
        Eigen::Vector3f twist_bias;
        std::mutex _imu_mutex;
        std::atomic<bool> running;

        // std::unique_ptr<Utils> assign_serial(std::string port, uint32_t baud){
        //     auto utils = std::unique_ptr<Utils>(new Utils());
        //     if( baud == 0 )
        //         throw std::runtime_error("Serial baud rate must be a decimal integer greater than 0.");

        //     using SerialConnection = mip::platform::SerialConnection;
        //     utils->connection = std::unique_ptr<SerialConnection>(new SerialConnection(port, baud));
        //     utils->device = std::unique_ptr<mip::DeviceInterface>(new mip::DeviceInterface(utils->connection.get(), utils->buffer, sizeof(utils->buffer), mip::C::mip_timeout_from_baudrate(baud), 500));

        //     if( !utils->connection->connect() )
        //         throw std::runtime_error("Failed to open the connection");

        //     return utils;
        // }

};

#endif
#endif
