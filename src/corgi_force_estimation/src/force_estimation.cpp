#include <algorithm>
#include "corgi_force_estimation/force_estimation.hpp"

KinematicsHelper::KinematicsHelper(bool sim)
    : sim_(sim),
      leg_model_(sim),
      foot_model_(sim),
      H_l_coef_(2, 8),
      H_r_coef_(2, 8),
      F_l_coef_(2, 8),
      F_r_coef_(2, 8),
      U_l_coef_(2, 8),
      U_r_coef_(2, 8),
      L_l_coef_(2, 8),
      L_r_coef_(2, 8),
      G_coef_(2, 8),
      O_r_coef_(2, 8),
      J_l_coef_(2, 8),
      J_r_coef_(2, 8)
{
    initialize_coefficients();
}

void KinematicsHelper::initialize_coefficients() {
    for (int i=0; i<8; i++){
        H_l_coef_(0, i) = H_x_coef[i];
        H_l_coef_(1, i) = H_y_coef[i];

        H_r_coef_(0, i) = -H_x_coef[i];
        H_r_coef_(1, i) = H_y_coef[i];

        U_l_coef_(0, i) = U_x_coef[i];
        U_l_coef_(1, i) = U_y_coef[i];

        U_r_coef_(0, i) = -U_x_coef[i];
        U_r_coef_(1, i) = U_y_coef[i];

        L_l_coef_(0, i) = L_x_coef[i];
        L_l_coef_(1, i) = L_y_coef[i];

        L_r_coef_(0, i) = -L_x_coef[i];
        L_r_coef_(1, i) = L_y_coef[i];

        F_l_coef_(0, i) = F_x_coef[i];
        F_l_coef_(1, i) = F_y_coef[i];

        F_r_coef_(0, i) = -F_x_coef[i];
        F_r_coef_(1, i) = F_y_coef[i];

        G_coef_(0, i) = 0;
        G_coef_(1, i) = G_y_coef[i];

        // In the beta=0 plane, O_r is R above G.
        O_r_coef_(0, i) = 0;
        O_r_coef_(1, i) = G_y_coef[i] + (i == 0 ? leg_model_.R : 0.0);

        // Upper point J_l coefficients (140 degrees)
        J_l_coef_(0, i) = J_x_coef[i];
        J_l_coef_(1, i) = J_y_coef[i];

        // Upper point J_r coefficients (140 degrees, symmetric)
        J_r_coef_(0, i) = -J_x_coef[i];
        J_r_coef_(1, i) = J_y_coef[i];
    }
}

Eigen::MatrixXd KinematicsHelper::calculate_P_poly(int rim, double alpha) {
    Eigen::MatrixXd P_poly(2, 8);

    double scaled_radius = leg_model_.radius / leg_model_.R;

    if (rim == 1 && alpha > -M_PI*2.0/3.0) {
        Eigen::Rotation2D<double> rotation(alpha+M_PI);
        Eigen::Matrix2d rot_alpha = rotation.toRotationMatrix();
        P_poly = rot_alpha * (H_l_coef_-U_l_coef_) * scaled_radius + U_l_coef_;
    }
    else if (rim == 2) {
        Eigen::Rotation2D<double> rotation(alpha);
        Eigen::Matrix2d rot_alpha = rotation.toRotationMatrix();
        P_poly = rot_alpha * (G_coef_-L_l_coef_) * scaled_radius + L_l_coef_;
    }
    else if (rim == 3) {
        Eigen::Rotation2D<double> rotation(alpha);
        Eigen::Matrix2d rot_alpha = rotation.toRotationMatrix();
        P_poly = rot_alpha * (G_coef_-L_l_coef_) * leg_model_.r / leg_model_.R + G_coef_;
    }
    else if (rim == 4) {
        Eigen::Rotation2D<double> rotation(alpha);
        Eigen::Matrix2d rot_alpha = rotation.toRotationMatrix();
        P_poly = rot_alpha * (G_coef_-L_r_coef_) * scaled_radius + L_r_coef_;
    }
    else if (rim == 5 && alpha < M_PI*2.0/3.0) {
        Eigen::Rotation2D<double> rotation(alpha-M_PI);
        Eigen::Matrix2d rot_alpha = rotation.toRotationMatrix();
        P_poly = rot_alpha * (H_r_coef_-U_r_coef_) * scaled_radius + U_r_coef_;
    }
    else {
        P_poly = Eigen::MatrixXd::Zero(2, 8);
    }

    return P_poly;
}

Eigen::MatrixXd KinematicsHelper::calculate_P_poly_3d(double alpha) {
    double a_mod = std::remainder(alpha, 360.0);
    int rim = (a_mod >= -40.0 && a_mod <= 40.0) ? 1 : (a_mod > 40.0 ? 2 : 3);
    return calculate_P_poly_3d(rim, alpha);
}

Eigen::MatrixXd KinematicsHelper::calculate_P_poly_3d(int rim, double alpha) {
    return calculate_P_poly_3d(rim, alpha, leg_model_.foot_radius);
}

Eigen::MatrixXd KinematicsHelper::calculate_P_poly_3d(int rim, double alpha, double contact_radius) {
    // Freeze the selected material parameter when differentiating in theta.
    // Alpha is in degrees; explicit rim selection resolves shared endpoints.
    double a_mod = std::remainder(alpha, 360.0);
    Eigen::MatrixXd P_poly = Eigen::MatrixXd::Zero(2, 8);
    if (rim == 1) {
        Eigen::Matrix2d rotation = Eigen::Rotation2Dd(a_mod * M_PI / 180.0).toRotationMatrix();
        P_poly = rotation * (G_coef_ - O_r_coef_) * (contact_radius / leg_model_.R) + O_r_coef_;
    } else if (rim == 2) {
        Eigen::Matrix2d rotation = Eigen::Rotation2Dd((a_mod - 180.0) * M_PI / 180.0).toRotationMatrix();
        P_poly = rotation * (H_r_coef_ - U_r_coef_) * (contact_radius / leg_model_.R) + U_r_coef_;
    } else if (rim == 3) {
        Eigen::Matrix2d rotation = Eigen::Rotation2Dd((a_mod + 180.0) * M_PI / 180.0).toRotationMatrix();
        P_poly = rotation * (H_l_coef_ - U_l_coef_) * (contact_radius / leg_model_.R) + U_l_coef_;
    }
    return P_poly;
}

Eigen::MatrixXd KinematicsHelper::calculate_jacobian(const Eigen::MatrixXd& P_theta,
                                                      const Eigen::MatrixXd& P_theta_deriv,
                                                      double beta) {
    double cos_beta = cos(beta);
    double sin_beta = sin(beta);

    double dtheta_dphiR = -0.5;
    double dtheta_dphiL =  0.5;
    double dbeta_dphiR  =  0.5;
    double dbeta_dphiL  =  0.5;

    double dPx_dtheta = P_theta_deriv(0, 0)*cos_beta - P_theta_deriv(1, 0)*sin_beta;
    double dPy_dtheta = P_theta_deriv(0, 0)*sin_beta + P_theta_deriv(1, 0)*cos_beta;
    double dPx_dbeta  = P_theta(0, 0)*(-sin_beta) - P_theta(1, 0)*cos_beta;
    double dPy_dbeta  = P_theta(0, 0)*cos_beta + P_theta(1, 0)*(-sin_beta);

    double J11 = dPx_dtheta * dtheta_dphiL + dPx_dbeta * dbeta_dphiL;
    double J12 = dPx_dtheta * dtheta_dphiR + dPx_dbeta * dbeta_dphiR;
    double J21 = dPy_dtheta * dtheta_dphiL + dPy_dbeta * dbeta_dphiL;
    double J22 = dPy_dtheta * dtheta_dphiR + dPy_dbeta * dbeta_dphiR;

    Eigen::MatrixXd jacobian(2, 2);
    jacobian << J11, J12, J21, J22;

    return jacobian;
}

Eigen::MatrixXd KinematicsHelper::calculate_jacobian_3d(const Eigen::MatrixXd& P_theta,
                                                      const Eigen::MatrixXd& P_theta_deriv,
                                                      double beta,
                                                      double gamma,
                                                      double d_wheel) {
    double cos_beta = cos(beta);
    double sin_beta = sin(beta);

    double dtheta_dphiR = -0.5;
    double dtheta_dphiL =  0.5;
    double dbeta_dphiR  =  0.5;
    double dbeta_dphiL  =  0.5;

    double dPx_dtheta = P_theta_deriv(0, 0)*cos_beta - P_theta_deriv(1, 0)*sin_beta;
    double dPy_dtheta = P_theta_deriv(0, 0)*sin_beta + P_theta_deriv(1, 0)*cos_beta;
    double dPx_dbeta  = P_theta(0, 0)*(-sin_beta) - P_theta(1, 0)*cos_beta;
    double dPy_dbeta  = P_theta(0, 0)*cos_beta + P_theta(1, 0)*(-sin_beta);

    double J11 = dPx_dtheta * dtheta_dphiL + dPx_dbeta * dbeta_dphiL;
    double J12 = dPx_dtheta * dtheta_dphiR + dPx_dbeta * dbeta_dphiR;
    double J21 = dPy_dtheta * dtheta_dphiL + dPy_dbeta * dbeta_dphiL;
    double J22 = dPy_dtheta * dtheta_dphiR + dPy_dbeta * dbeta_dphiR;

    double sin_g = std::sin(gamma);
    double cos_g = std::cos(gamma);
    double z_2D = P_theta(0, 0) * sin_beta + P_theta(1, 0) * cos_beta;

    Eigen::MatrixXd jacobian(3, 3);
    jacobian << J11, J12, 0,
               -J21 * sin_g, -J22 * sin_g, -d_wheel * sin_g - z_2D * cos_g,
                J21 * cos_g,  J22 * cos_g,  d_wheel * cos_g - z_2D * sin_g;

    return jacobian;
}

bool KinematicsHelper::parse_foot_link(const std::string& name, FootLink& link) {
    if (name == "axis") link = FootLink::Axis;
    else if (name == "F_l") link = FootLink::F_l;
    else if (name == "F_r") link = FootLink::F_r;
    else return false;
    return true;
}

Eigen::Matrix3d KinematicsHelper::contact_jacobian_3d(double theta, double beta, double gamma) {
    Eigen::MatrixXd P_poly = calculate_P_poly_3d(leg_model_.rim, leg_model_.alpha, leg_model_.contact_radius);
    Eigen::MatrixXd P_theta = Eigen::MatrixXd::Zero(2, 1);
    Eigen::MatrixXd P_theta_deriv = Eigen::MatrixXd::Zero(2, 1);
    for (int i = 0; i < 8; i++) P_theta += P_poly.col(i) * std::pow(theta, i);
    for (int i = 1; i < 8; i++) P_theta_deriv += i * P_poly.col(i) * std::pow(theta, i - 1);
    Eigen::Matrix3d jacobian = calculate_jacobian_3d(P_theta, P_theta_deriv, beta, gamma, leg_model_.d_wheel);
    if (leg_model_.rim != 1 || foot_link_ == FootLink::Axis) return jacobian;

    // Foot held on a lower link: differentiate the contact point as a point
    // fixed to the frame (G -> F_l or F_r) of that link. Sagittal plane, same
    // (x, z) convention as calculate_jacobian_3d.
    const bool left = foot_link_ == FootLink::F_l;
    auto link_frame = [&](double t, double b, Eigen::Vector2d& origin, Eigen::Vector2d& axis) {
        foot_model_.forward(t, b);
        const auto& link = left ? foot_model_.F_l : foot_model_.F_r;
        origin << foot_model_.G[0], foot_model_.G[1];
        axis = (Eigen::Vector2d(link[0], link[1]) - origin).normalized();
    };
    const double cb = std::cos(beta), sb = std::sin(beta);
    const Eigen::Vector2d contact(P_theta(0, 0) * cb - P_theta(1, 0) * sb,
                                  P_theta(0, 0) * sb + P_theta(1, 0) * cb);
    Eigen::Vector2d origin, axis;
    link_frame(theta, beta, origin, axis);
    const double along = (contact - origin).dot(axis);
    const double across = (contact - origin).dot(Eigen::Vector2d(-axis.y(), axis.x()));
    auto point = [&](double t, double b) {
        link_frame(t, b, origin, axis);
        return Eigen::Vector2d(origin + along * axis + across * Eigen::Vector2d(-axis.y(), axis.x()));
    };
    // theta = (phi_L - phi_R) / 2 + theta0, beta = (phi_L + phi_R) / 2
    constexpr double h = 1e-6;
    Eigen::Matrix2d sagittal;
    sagittal.col(0) = (point(theta + h / 2, beta + h / 2) - point(theta - h / 2, beta - h / 2)) / (2 * h);
    sagittal.col(1) = (point(theta - h / 2, beta + h / 2) - point(theta + h / 2, beta - h / 2)) / (2 * h);
    const double sg = std::sin(gamma), cg = std::cos(gamma);
    for (int col = 0; col < 2; ++col) {
        jacobian(0, col) = sagittal(0, col);
        jacobian(1, col) = -sagittal(1, col) * sg;
        jacobian(2, col) = sagittal(1, col) * cg;
    }
    return jacobian;
}

bool declare_leg_model_parameters(rclcpp::Node& node, bool sim, KinematicsHelper& kinematics,
                                  corgi_force::LegGravity& gravity) {
    const std::string foot_link = node.declare_parameter<std::string>("foot_link", sim ? "F_l" : "axis");
    KinematicsHelper::FootLink link;
    if (!KinematicsHelper::parse_foot_link(foot_link, link)) {
        RCLCPP_ERROR(node.get_logger(), "foot_link must be axis, F_l or F_r (got %s)", foot_link.c_str());
        return false;
    }
    kinematics.set_foot_link(link);
    const bool leg_gravity = node.declare_parameter<bool>("leg_gravity", sim);
    gravity = corgi_force::LegGravity{};
    if (leg_gravity) {
        gravity.m_cz = node.declare_parameter<double>("leg_m_cz", -0.070);
        gravity.m_cz_theta = node.declare_parameter<double>("leg_m_cz_theta", -0.105);
        gravity.m_d_abad = node.declare_parameter<double>("abad_m_d", -0.150);
    }
    RCLCPP_INFO(node.get_logger(), "Leg model: foot_link %s, leg gravity %s (m_cz %.3f, m_cz_theta %.3f, abad_m_d %.3f)",
                foot_link.c_str(), leg_gravity ? "on" : "off", gravity.m_cz, gravity.m_cz_theta, gravity.m_d_abad);
    return true;
}

// ============================================================================
// ForceEstimator Implementation
// ============================================================================

ForceEstimator::ForceEstimator(bool sim)
    : kinematics_(sim)
{
}

Eigen::MatrixXd ForceEstimator::estimate(double theta, double beta, double gamma, double torque_l, double torque_r, double torque_h) {
    return estimate(theta, beta, gamma, torque_l, torque_r, torque_h,
                    Eigen::Matrix3d::Identity(), corgi_force::LegFrame{});
}

Eigen::MatrixXd ForceEstimator::estimate(double theta, double beta, double gamma, double torque_l, double torque_r, double torque_h,
                                        const Eigen::Matrix3d& world_from_body, const corgi_force::LegFrame& frame) {
    Eigen::Matrix3d world_from_leg = world_from_body * frame.body_from_leg;
    Eigen::Vector3d normal = world_from_leg.transpose() * Eigen::Vector3d::UnitZ();
    Eigen::Vector3d model = frame.model_angles(theta, beta, gamma);
    LegModel& leg_model = kinematics_.get_leg_model();
    // The contact polynomials are fitted on [theta0, max_theta]; outside it
    // (a linkage pushed past its stop, possible in simulation) they diverge.
    theta = std::clamp(model.x(), leg_model.theta0, leg_model.max_theta);
    double model_beta = model.y();
    double model_gamma = model.z();
    leg_model.contact_map_3d(theta, model_beta, model_gamma,
                            std::array<double, 3>{normal.x(), normal.y(), normal.z()});

    Eigen::Matrix3d model_jacobian = kinematics_.contact_jacobian_3d(theta, model_beta, model_gamma);
    Eigen::Matrix3d jacobian = world_from_leg * corgi_force::motor_jacobian(model_jacobian, frame);
    Eigen::Vector3d torque(torque_l, torque_r, torque_h);
    // Statics: torque + leg weight + J^T * (ground reaction) = 0.
    torque += gravity_.motor_torque(model_beta, world_from_leg, frame);
    // Least-squares reaction force remains finite at singular contact configurations.
    return jacobian.transpose().completeOrthogonalDecomposition().solve(-torque);
}

// ============================================================================
// ForceEstimationNode Implementation
// ============================================================================

ForceEstimationNode::ForceEstimationNode()
    : Node("force_estimation"),
      sim_(false),
      mass_(0.0),
      phi_prev_modules_(4, Eigen::MatrixXd::Zero(2, 1))
{
    RCLCPP_INFO(this->get_logger(), "Force Estimation Starts");

    this->get_parameter_or("use_sim_time", sim_, false);
    estimator_ = std::make_unique<ForceEstimator>(sim_);
    corgi_force::LegGravity leg_gravity;
    if (!declare_leg_model_parameters(*this, sim_, estimator_->kinematics(), leg_gravity)) {
        throw std::invalid_argument("invalid leg model parameters");
    }
    estimator_->set_leg_gravity(leg_gravity);
    // Without the leg gravity model, keep the old constant leg-weight offset.
    mass_ = this->get_parameter("leg_gravity").as_bool() ? 0.0 : 0.9;

    if (sim_) {
        RCLCPP_INFO(this->get_logger(), "Waiting for Webots clock...");
        while (rclcpp::ok()) {
            rclcpp::spin_some(this->get_node_base_interface());
            if (this->now().seconds() > 0.0) {
                RCLCPP_INFO(this->get_logger(), "Clock synced! Sim Time: %.2f", this->now().seconds());
                break;
            }
            rclcpp::sleep_for(std::chrono::milliseconds(100));
        }
    } else {
        RCLCPP_INFO(this->get_logger(), "Real hardware mode: using system wall clock.");
    }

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
        std::bind(&ForceEstimationNode::motor_state_cb, this, std::placeholders::_1));

    imu_sub_ = this->create_subscription<corgi_msgs::msg::ImuStamped>(
        "imu", 1,
        std::bind(&ForceEstimationNode::imu_cb, this, std::placeholders::_1));

    force_state_pub_ = this->create_publisher<corgi_msgs::msg::ForceStateStamped>("force/state", 10);


}

void ForceEstimationNode::motor_state_cb(const corgi_msgs::msg::MotorStateStamped::SharedPtr msg) {
    motor_state_ = *msg;
    motor_state_received_ = true;
}

void ForceEstimationNode::imu_cb(const corgi_msgs::msg::ImuStamped::SharedPtr msg) {
    imu_ = *msg;
    imu_received_ = true;
}

void ForceEstimationNode::timer_cb() {
    if (!motor_state_received_ || !imu_received_ || (sim_ && !directions_received_)) return;
    Eigen::Quaterniond quaternion(imu_.orientation.w, imu_.orientation.x, imu_.orientation.y, imu_.orientation.z);
    Eigen::Matrix3d world_from_body;
    if (!corgi_force::body_rotation(quaternion, sim_, world_from_body)) return;

    std::vector<corgi_msgs::msg::MotorState*> motor_state_modules = {
        &motor_state_.module_a,
        &motor_state_.module_b,
        &motor_state_.module_c,
        &motor_state_.module_d
    };

    std::vector<corgi_msgs::msg::ForceState*> force_state_modules = {
        &force_state_.module_a,
        &force_state_.module_b,
        &force_state_.module_c,
        &force_state_.module_d
    };

    if (!sim_){
        // dynamic friction compensation
        for (int i=0; i<4; i++) {
            double phi_l = motor_state_modules[i]->theta + motor_state_modules[i]->beta - 17/180.0*M_PI;
            double phi_r = motor_state_modules[i]->beta - motor_state_modules[i]->theta + 17/180.0*M_PI;

            if (phi_r > phi_prev_modules_[i](1, 0)){
                motor_state_modules[i]->torque_r += friction_[2*i];
            }
            else {
                motor_state_modules[i]->torque_r -= friction_[2*i];
            }

            if (phi_l > phi_prev_modules_[i](0, 0)){
                motor_state_modules[i]->torque_l += friction_[2*i+1];
            }
            else {
                motor_state_modules[i]->torque_l -= friction_[2*i+1];
            }

            phi_prev_modules_[i] << phi_l, phi_r;
        }
    }

    for (int i=0; i<4; i++){
        Eigen::MatrixXd force_est;

        const auto& frame = leg_frames_[i];
        force_est = estimator_->estimate(motor_state_modules[i]->theta,
                                         motor_state_modules[i]->beta,
                                         motor_state_modules[i]->gamma,
                                         motor_state_modules[i]->torque_l,
                                         motor_state_modules[i]->torque_r,
                                         motor_state_modules[i]->torque_h,
                                         world_from_body, frame);
        // World-frame ground reaction, positive upward; preserve leg-weight correction.
        force_state_modules[i]->fx = force_est(0, 0);
        force_state_modules[i]->fy = force_est(1, 0);
        force_state_modules[i]->fz = force_est(2, 0) - mass_ * gravity_;
    }

    force_state_.header.stamp = this->now();
    force_state_.header.frame_id = "world";
    force_state_pub_->publish(force_state_);
}

void ForceEstimationNode::run() {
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

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<ForceEstimationNode>();
    node->run();
    rclcpp::shutdown();
    return 0;
}
