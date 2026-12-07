#include "corgi_force_control/force_control.hpp"

#include <algorithm>

namespace {
// Force command fades to zero over the last 10 deg of leg extension.
constexpr double kForceFadeTheta = 10.0 / 180.0 * M_PI;
// Caps on the joint PD gains sent to the motors (N m/rad, N m s/rad).
constexpr double kMaxJointKp = 500.0;
constexpr double kMaxJointKd = 25.0;
// Workspace guard: past kGuardTheta of leg extension the leg is near its
// singular, fully extended pose, where the Cartesian impedance has almost no
// stiffness along theta and its coupling terms fight the motor PD. Such a leg
// runs joint PD towards its commanded pose until theta is back below
// kGuardReleaseTheta.
constexpr double kGuardTheta = 150.0 / 180.0 * M_PI;
constexpr double kGuardReleaseTheta = 140.0 / 180.0 * M_PI;
constexpr double kGuardKp = 90.0;   // walk_open's joint gains
constexpr double kGuardKd = 1.75;
}  // namespace

ForceControlNode::ForceControlNode()
    : Node("force_control"),
      sim_(this->get_parameter_or<bool>("use_sim_time", false)),
      kinematics_(sim_),
      phi_vel_prev_modules_(4, Eigen::MatrixXd::Zero(3, 1)),
      phi_prev_modules_(4, Eigen::MatrixXd::Zero(3, 1))
{
    RCLCPP_INFO(this->get_logger(), "Force Control Starts");
    if (!declare_leg_model_parameters(*this, sim_, kinematics_, leg_gravity_)) {
        throw std::invalid_argument("invalid leg model parameters");
    }
    // Wait for clock synchronization
    RCLCPP_INFO(this->get_logger(), "Waiting for clock synchronization...");
    while (rclcpp::ok()) {
        rclcpp::spin_some(this->get_node_base_interface());
        if (this->now().seconds() > 0.0) {
            RCLCPP_INFO(this->get_logger(), "Clock synced! Sim Time: %.2f", this->now().seconds());
            break;
        }
        rclcpp::sleep_for(std::chrono::milliseconds(100));
    }

    imp_cmd_sub_ = this->create_subscription<corgi_msgs::msg::ImpedanceCmdStamped>(
        "impedance/command", 10, 
        std::bind(&ForceControlNode::imp_cmd_cb, this, std::placeholders::_1));
    
    force_state_sub_ = this->create_subscription<corgi_msgs::msg::ForceStateStamped>(
        "force/state", 10, 
        std::bind(&ForceControlNode::force_state_cb, this, std::placeholders::_1));
    
    for (int i = 0; i < 4; ++i) leg_frames_[i] = corgi_force::leg_frame(i, sim_);
    if (sim_) {
        directions_sub_ = this->create_subscription<std_msgs::msg::Float64MultiArray>(
            "motor/directions", rclcpp::QoS(1).transient_local(),
            [this](const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
                directions_received_ = corgi_force::update_directions(msg->data, leg_frames_);
                if (!directions_received_) RCLCPP_ERROR(this->get_logger(), "Invalid motor/directions: expected 20 signs (+1 or -1)");
            });
    }

    motor_state_sub_ = this->create_subscription<corgi_msgs::msg::MotorStateStamped>(
        "motor/state", 10, 
        std::bind(&ForceControlNode::motor_state_cb, this, std::placeholders::_1));
    
    imu_sub_ = this->create_subscription<corgi_msgs::msg::ImuStamped>(
        "imu", 10, 
        std::bind(&ForceControlNode::imu_cb, this, std::placeholders::_1));
    
    motor_cmd_pub_ = this->create_publisher<corgi_msgs::msg::MotorCmdStamped>(
        "motor/command", 10);
}

void ForceControlNode::imp_cmd_cb(const corgi_msgs::msg::ImpedanceCmdStamped::SharedPtr msg) {
    imp_cmd_ = *msg;
    imp_cmd_received_ = true;
}

void ForceControlNode::force_state_cb(const corgi_msgs::msg::ForceStateStamped::SharedPtr msg) {
    force_state_ = *msg;
}

void ForceControlNode::motor_state_cb(const corgi_msgs::msg::MotorStateStamped::SharedPtr msg) {
    motor_state_ = *msg;
}

void ForceControlNode::imu_cb(const corgi_msgs::msg::ImuStamped::SharedPtr msg) {
    imu_ = *msg;
    imu_received_ = true;
}

void ForceControlNode::force_control(corgi_msgs::msg::ImpedanceCmd* imp_cmd_, 
                                       Eigen::MatrixXd phi_vel_prev_, 
                                       corgi_msgs::msg::MotorState* motor_state_, 
                                       corgi_msgs::msg::ForceState* force_state_, 
                                       corgi_msgs::msg::MotorCmd* motor_cmd_, 
                                       const Eigen::Matrix3d& world_from_leg,
                                       const corgi_force::LegFrame& frame) {
    // force command (3D): the force the foot applies to the ground. Feed-forward
    // only; the force estimate is for corgi_mpc.
    (void)force_state_;
    Eigen::MatrixXd force_des(3, 1);
    force_des << imp_cmd_->fx, imp_cmd_->fy, imp_cmd_->fz;

    LegModel& legmodel = kinematics_.get_leg_model();

    // Use contact_map_3d to get alpha and contact point
    Eigen::Vector3d normal = world_from_leg.transpose() * Eigen::Vector3d::UnitZ();
    Eigen::Vector3d model = frame.model_angles(motor_state_->theta, motor_state_->beta, motor_state_->gamma);
    // The contact polynomials are fitted on [theta0, max_theta]; outside it (a
    // linkage pushed past its stop, possible in simulation) the Jacobian and
    // the joint gains derived from it diverge.
    model.x() = std::clamp(model.x(), legmodel.theta0, legmodel.max_theta);
    double model_beta = model.y();
    double model_gamma = model.z();
    legmodel.contact_map_3d(model.x(), model_beta, model_gamma,
                           std::array<double, 3>{normal.x(), normal.y(), normal.z()});

    // calculate jacobian (foot_link decides how a foot contact loads the motors)
    Eigen::Matrix3d J_leg = kinematics_.contact_jacobian_3d(model.x(), model_beta, model_gamma);
    // Cartesian commands and impedance axes are world-frame; columns are [L,R,H].
    Eigen::Matrix3d J_fb = world_from_leg * corgi_force::motor_jacobian(J_leg, frame);

    // A leg near full extension cannot push: fade the force command to zero
    // over the last kForceFadeTheta before max_theta, so an unloaded leg is
    // not driven past its stop.
    const double extension_margin = legmodel.max_theta - model.x();
    if (extension_margin < kForceFadeTheta) force_des *= std::max(0.0, extension_margin) / kForceFadeTheta;

    Eigen::MatrixXd phi_vel(3, 1);
    phi_vel << motor_state_->velocity_l, motor_state_->velocity_r, motor_state_->velocity_h;
    Eigen::MatrixXd vel_fb = J_fb * phi_vel;
    Eigen::MatrixXd acc_fb = (vel_fb - J_fb * phi_vel_prev_) * 1000;
    
    // impedance control
    Eigen::MatrixXd M = Eigen::MatrixXd::Zero(3, 3);
    Eigen::MatrixXd B = Eigen::MatrixXd::Zero(3, 3);
    Eigen::MatrixXd K = Eigen::MatrixXd::Zero(3, 3);
    Eigen::MatrixXd eta_cmd(3, 1);
    Eigen::MatrixXd trq_cmd_base(3, 1);
    Eigen::MatrixXd trq_cmd(3, 1);

    M(0, 0) = imp_cmd_->mx; M(1, 1) = imp_cmd_->my; M(2, 2) = imp_cmd_->mz;
    B(0, 0) = imp_cmd_->bx; B(1, 1) = imp_cmd_->by; B(2, 2) = imp_cmd_->bz;
    K(0, 0) = imp_cmd_->kx; K(1, 1) = imp_cmd_->ky; K(2, 2) = imp_cmd_->kz;

    Eigen::Vector3d target_model = frame.model_angles(imp_cmd_->theta, imp_cmd_->beta, imp_cmd_->gamma);
    target_model.x() = std::max(target_model.x(), 17.0 / 180.0 * M_PI);
    eta_cmd = frame.motor_angles(target_model);
    // Statics: torque + leg weight = J^T * (force the foot applies to the ground).
    trq_cmd_base = J_fb.transpose() * (force_des + M*(-acc_fb))
                 - leg_gravity_.motor_torque(model_beta, world_from_leg, frame);

    // calculate phi command
    Eigen::MatrixXd phi_des(3, 1);
    phi_des << eta_cmd(1, 0) + eta_cmd(0, 0) - 17/180.0*M_PI,
               eta_cmd(1, 0) - eta_cmd(0, 0) + 17/180.0*M_PI,
               eta_cmd(2, 0);

    // Use body-relative motor angles, matching the low-level PD feedback.
    Eigen::MatrixXd phi_fb(3, 1);
    phi_fb << motor_state_->beta + motor_state_->theta - 17/180.0*M_PI,
              motor_state_->beta - motor_state_->theta + 17/180.0*M_PI,
              motor_state_->gamma;

    Eigen::MatrixXd phi_err = phi_des-phi_fb;

    // Equivalent joint PD gains
    Eigen::MatrixXd K_joint = J_fb.transpose() * K * J_fb;
    Eigen::MatrixXd B_joint = J_fb.transpose() * B * J_fb;

    // Extract diagonal terms for actual PD controller (capped: a safety net
    // for near-singular Jacobians; normal walking stays far below the caps)
    double kp_l_cmd = std::min(K_joint(0, 0), kMaxJointKp);
    double kp_r_cmd = std::min(K_joint(1, 1), kMaxJointKp);
    double kp_h_cmd = std::min(K_joint(2, 2), kMaxJointKp);

    double kd_l_cmd = std::min(B_joint(0, 0), kMaxJointKd);
    double kd_r_cmd = std::min(B_joint(1, 1), kMaxJointKd);
    double kd_h_cmd = std::min(B_joint(2, 2), kMaxJointKd);

    // Initial torque command
    trq_cmd = trq_cmd_base;

    // Coupling compensation
    for (int i=0; i<3; ++i) {
        for (int j=0; j<3; ++j) {
            if (i != j) {
                trq_cmd(i) += K_joint(i, j) * phi_err(j);
                trq_cmd(i) += B_joint(i, j) * (-phi_vel(j));
            }
        }
    }

    // send to motor command
    motor_cmd_->theta = eta_cmd(0, 0);
    motor_cmd_->beta = eta_cmd(1, 0);
    motor_cmd_->gamma = eta_cmd(2, 0);
    motor_cmd_->kp_l = kp_l_cmd;
    motor_cmd_->kp_r = kp_r_cmd;
    motor_cmd_->kp_h = kp_h_cmd;
    motor_cmd_->kd_l = kd_l_cmd;
    motor_cmd_->kd_r = kd_r_cmd;
    motor_cmd_->kd_h = kd_h_cmd;
    motor_cmd_->torque_l = trq_cmd(0, 0);
    motor_cmd_->torque_r = trq_cmd(1, 0);
    motor_cmd_->torque_h = trq_cmd(2, 0);
}

void ForceControlNode::position_control(corgi_msgs::msg::ImpedanceCmd* imp_cmd_, 
                                        corgi_msgs::msg::MotorCmd* motor_cmd_) {
    motor_cmd_->theta = imp_cmd_->theta;
    motor_cmd_->beta = imp_cmd_->beta;
    motor_cmd_->gamma = imp_cmd_->gamma;
    motor_cmd_->kp_r = 50;
    motor_cmd_->kp_l = 50;
    motor_cmd_->kp_h = 50;
    motor_cmd_->kd_r = 1;
    motor_cmd_->kd_l = 1;
    motor_cmd_->kd_h = 1;
    motor_cmd_->torque_r = 0;
    motor_cmd_->torque_l = 0;
    motor_cmd_->torque_h = 0;
}

void ForceControlNode::timer_cb() {
    // Match ABAD/gslip startup behavior: an impedance command is required,
    // while motor and IMU feedback may arrive after publishing begins.
    if (!imp_cmd_received_ || (sim_ && !directions_received_)) return;

    Eigen::Matrix3d world_from_body = Eigen::Matrix3d::Identity();
    if (imu_received_) {
        Eigen::Quaterniond quaternion(
            imu_.orientation.w, imu_.orientation.x,
            imu_.orientation.y, imu_.orientation.z);
        if (!corgi_force::body_rotation(quaternion, sim_, world_from_body)) return;
    }

    std::vector<corgi_msgs::msg::ImpedanceCmd*> imp_cmd_modules = {
        &imp_cmd_.module_a,
        &imp_cmd_.module_b,
        &imp_cmd_.module_c,
        &imp_cmd_.module_d
    };

    std::vector<corgi_msgs::msg::ForceState*> force_state_modules = {
        &force_state_.module_a,
        &force_state_.module_b,
        &force_state_.module_c,
        &force_state_.module_d
    };

    std::vector<corgi_msgs::msg::MotorState*> motor_state_modules = {
        &motor_state_.module_a,
        &motor_state_.module_b,
        &motor_state_.module_c,
        &motor_state_.module_d
    };

    std::vector<corgi_msgs::msg::MotorCmd*> motor_cmd_modules = {
        &motor_cmd_.module_a,
        &motor_cmd_.module_b,
        &motor_cmd_.module_c,
        &motor_cmd_.module_d
    };

    for (int i=0; i<4; i++){
        // Leg extension (theta) from the motor angles; the guard uses the raw value.
        const double theta_fb = leg_frames_[i].model_angles(motor_state_modules[i]->theta, motor_state_modules[i]->beta,
                                                            motor_state_modules[i]->gamma).x();
        if (!out_of_workspace_[i] && theta_fb > kGuardTheta) {
            out_of_workspace_[i] = true;
            RCLCPP_WARN(this->get_logger(), "Leg %d theta %.1f deg past %.0f: joint PD until below %.0f",
                        i, theta_fb * 180.0 / M_PI, kGuardTheta * 180.0 / M_PI, kGuardReleaseTheta * 180.0 / M_PI);
        } else if (out_of_workspace_[i] && theta_fb < kGuardReleaseTheta) {
            out_of_workspace_[i] = false;
            RCLCPP_INFO(this->get_logger(), "Leg %d back in the workspace (theta %.1f deg)", i, theta_fb * 180.0 / M_PI);
        }

        if (out_of_workspace_[i]) {
            position_control(imp_cmd_modules[i], motor_cmd_modules[i]);
            for (double *kp : {&motor_cmd_modules[i]->kp_l, &motor_cmd_modules[i]->kp_r, &motor_cmd_modules[i]->kp_h}) *kp = kGuardKp;
            for (double *kd : {&motor_cmd_modules[i]->kd_l, &motor_cmd_modules[i]->kd_r, &motor_cmd_modules[i]->kd_h}) *kd = kGuardKd;
        }
        else if (imp_cmd_modules[i]->kx == 0 && imp_cmd_modules[i]->ky == 0 && imp_cmd_modules[i]->kz == 0 && 
            imp_cmd_modules[i]->bx == 0 && imp_cmd_modules[i]->by == 0 && imp_cmd_modules[i]->bz == 0) {
            position_control(imp_cmd_modules[i], motor_cmd_modules[i]);
        }
        else {
            const auto& frame = leg_frames_[i];
            Eigen::Matrix3d world_from_leg = world_from_body * frame.body_from_leg;
            force_control(imp_cmd_modules[i], phi_vel_prev_modules_[i], motor_state_modules[i],
                          force_state_modules[i], motor_cmd_modules[i], world_from_leg, frame);

        }
        phi_vel_prev_modules_[i] << motor_state_modules[i]->velocity_l, motor_state_modules[i]->velocity_r, motor_state_modules[i]->velocity_h;
    }

    // dynamic friction compensation
    if (!kinematics_.is_sim()){
        for (int i=0; i<4; i++) {
            double phi_l = motor_state_modules[i]->theta + motor_state_modules[i]->beta - 17/180.0*M_PI;
            double phi_r = motor_state_modules[i]->beta - motor_state_modules[i]->theta + 17/180.0*M_PI;
            double gamma_fb = motor_state_modules[i]->gamma;

            if (phi_r > phi_prev_modules_[i](1, 0)){
                motor_cmd_modules[i]->torque_r -= friction_[2*i];
            }
            else {
                motor_cmd_modules[i]->torque_r += friction_[2*i];
            }

            if (phi_l > phi_prev_modules_[i](0, 0)){
                motor_cmd_modules[i]->torque_l -= friction_[2*i+1];
            }
            else {
                motor_cmd_modules[i]->torque_l += friction_[2*i+1];
            }
            
            // NOTE: assuming zero constant friction for gamma for now since it wasn't specified.
            // if needed, similar compensation can be added.

            phi_prev_modules_[i] << phi_l, phi_r, gamma_fb;
        }
    }

    motor_cmd_.header.stamp = this->now();
    
    motor_cmd_pub_->publish(motor_cmd_);

    loop_count_++;
}

void ForceControlNode::run() {
    rclcpp::Duration period(0, 1000000); // 1ms
    rclcpp::Time next_time = this->now();
    
    while (rclcpp::ok()) {
        rclcpp::spin_some(this->get_node_base_interface());
        
        timer_cb();
        
        next_time += period;
        if(!this->get_clock()->sleep_until(next_time)){
            RCLCPP_WARN(this->get_logger(), "Sleep until failed!");
            break;
        }
    }
}


int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<ForceControlNode>();
    node->run();
    rclcpp::shutdown();
    return 0;
}
