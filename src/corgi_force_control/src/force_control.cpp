#include <string>
#include <sched.h>
#include <cerrno>
#include <cstring>
#include <cstdlib>
#include "corgi_force_control/force_control.hpp"
#include "corgi_utils/leg_frame.hpp"

ForceControlNode::ForceControlNode()
    : Node("force_control"),
      sim_(this->get_parameter("use_sim_time").as_bool()),
      kinematics_(sim_),
      phi_vel_prev_modules_(4, Eigen::MatrixXd::Zero(3, 1)),
      phi_prev_modules_(4, Eigen::MatrixXd::Zero(3, 1))
{
    RCLCPP_INFO(this->get_logger(), "Force Control Starts");
    // Until 2026-12-28 sim_ was a constant false, so the friction feedforward,
    // which is meant for hardware only, also ran in simulation.
    RCLCPP_WARN(this->get_logger(), "FRICTION FF GATE: %s (use_sim_time=%s)",
                sim_ ? "off, simulation" : "on, hardware", sim_ ? "true" : "false");

    // ---- CLOCK FF SIGN CHECK -----------------------------------------------
    //
    // PROOF OF SIGN, at startup, from the same LegModel the law uses.
    //
    // e_t = (-e_r_z, 0, e_r_x) is a fixed +90 deg rotation of the radial unit
    // vector. K and B take it as the outer product e_t*e_t^T, so its sign has
    // never mattered and nothing in the tree ever established it. The clocked
    // feedforward is LINEAR in e_t: get the sign wrong and the term doubles the
    // brake instead of cancelling it, which would read as a clean falsification
    // of a correct hypothesis. So assert it rather than reason about it.
    //
    // The assertion: sweeping beta forward must move the contact point along
    // +e_t. Checked by central difference at three poses across the stance
    // sweep, at the gait's median theta (85.4 deg, S151).
    {
        LegModel& lm = kinematics_.get_leg_model();
        const double th = 85.4 / 180.0 * M_PI;
        const double db = 1e-4;
        const double betas[3] = {-0.1614, 0.0, +0.1609};   // v070 TD, mid, LO
        double cosines[3] = {0.0, 0.0, 0.0};
        bool sign_ok = true;
        for (int i = 0; i < 3; ++i) {
            lm.contact_map_3d(th, betas[i], 0.0);
            const double rx = lm.contact_p_3d[0], rz = lm.contact_p_3d[2];
            const double rn = std::sqrt(rx*rx + rz*rz);
            const double etx = -rz / rn, etz = rx / rn;

            lm.contact_map_3d(th, betas[i] + db, 0.0);
            const double px = lm.contact_p_3d[0], pz = lm.contact_p_3d[2];
            lm.contact_map_3d(th, betas[i] - db, 0.0);
            const double mx = lm.contact_p_3d[0], mz = lm.contact_p_3d[2];

            const double dx = (px - mx) / (2.0 * db), dz = (pz - mz) / (2.0 * db);
            const double dn = std::sqrt(dx*dx + dz*dz);
            cosines[i] = (dn > 1e-12) ? (etx*dx + etz*dz) / dn : 0.0;
            if (!(cosines[i] > 0.5)) sign_ok = false;
        }
        RCLCPP_WARN(this->get_logger(),
                    "CLOCK FF SIGN CHECK: cos(e_t, d(contact)/dbeta) = "
                    "%+.4f %+.4f %+.4f at beta = -0.1614 / 0.0 / +0.1609, "
                    "theta = 85.4 deg -- %s (need all > +0.5)",
                    cosines[0], cosines[1], cosines[2],
                    sign_ok ? "PASS" : "FAIL");
        if (!sign_ok) {
            RCLCPP_FATAL(this->get_logger(),
                         "CLOCK FF SIGN CHECK FAILED: +dbeta_ref would push the "
                         "contact point BACKWARD along e_t, so the clocked "
                         "feedforward would ADD to the brake it is meant to "
                         "cancel. Refusing to run. Flip the sign of e_t in "
                         "force_control(), re-run this check, and note it in "
                         "the log before any campaign.");
            throw std::runtime_error("clock FF sign check failed");
        }
    }
    
    // Friction feedforward shaping. scale 0.0 turns the term off entirely,
    // which is the one-run test for whether it is the jerk.
    friction_ff_scale_ =
        this->declare_parameter<double>("friction_ff_scale", friction_ff_scale_);
    friction_deadband_ =
        this->declare_parameter<double>("friction_deadband_rad", friction_deadband_);
    cmd_slew_theta_ =
        this->declare_parameter<double>("cmd_slew_theta_deg_s", cmd_slew_theta_);
    cmd_slew_beta_ =
        this->declare_parameter<double>("cmd_slew_beta_deg_s", cmd_slew_beta_);
    if (cmd_slew_theta_ > 0.0 || cmd_slew_beta_ > 0.0) {
        RCLCPP_WARN(this->get_logger(),
                    "CMD SLEW: theta %.0f deg/s, beta %.0f deg/s. Template v070 needs 462 and 188 deg/s at its 0.2642 s stride, so this should never bite in healthy operation -- if CMD SLEW BIT appears, the command stream is stepping.",
                    cmd_slew_theta_, cmd_slew_beta_);
    } else {
        RCLCPP_WARN(this->get_logger(),
                    "CMD SLEW: OFF (cmd_slew_theta_deg_s / cmd_slew_beta_deg_s are 0). Nothing limits a single-tick command step.");
    }

    RCLCPP_WARN(this->get_logger(),
                "FRICTION FF: scale=%.2f deadband=%.5f rad (%.4f deg; CAN LSB "
                "is 0.1648 deg). Latched direction, nothing until real "
                "motion. scale=0 disables the term.",
                friction_ff_scale_, friction_deadband_,
                friction_deadband_ * 180.0 / M_PI);

    // Bisect scales for the 2026-09-02 pitch-excited limit cycle on the
    // mirrored legs (B, C). Measured in the straps: force_control's own
    // feedforward does net POSITIVE work on B and C (+10 N.m.rad/s on the r
    // motors) and net zero on A and D, and a slow HELD pitch sustains it, so
    // the term is in the position path. Each scale defaults to 1.0
    // (bit-identical: x*1.0 == x) and 0.0 removes exactly one term at
    // launch, no rebuild between A/Bs.
    //   phi_pitch_scale  -- the IMU pitch added into phi_fb (feedback leg angle)
    //   coupling_scale   -- the off-diagonal K/B coupling compensation on trq_cmd
    //   inertia_ff_scale -- the M*(-acc_fb) term inside trq_cmd_base
    phi_pitch_scale_ =
        this->declare_parameter<double>("phi_pitch_scale", phi_pitch_scale_);
    coupling_scale_ =
        this->declare_parameter<double>("coupling_scale", coupling_scale_);
    inertia_ff_scale_ =
        this->declare_parameter<double>("inertia_ff_scale", inertia_ff_scale_);
    RCLCPP_WARN(this->get_logger(),
                "BISECT SCALES: phi_pitch=%.2f coupling=%.2f inertia_ff=%.2f "
                "(all 1.0 = the unmodified law; 0.0 removes that term)",
                phi_pitch_scale_, coupling_scale_, inertia_ff_scale_);

    // Gamma zero trims (deg on the command line, rad inside) and the gain
    // slew (ms). See force_control(). Defaults are bit-identical.
    {
        const char legs[4] = {'a', 'b', 'c', 'd'};
        for (int i = 0; i < 4; ++i) {
            gamma_trim_[i] = this->declare_parameter<double>(std::string("gamma_trim_") + legs[i] + "_deg", 0.0) * M_PI / 180.0;
        }
    }
    gain_slew_s_ = this->declare_parameter<double>("gain_slew_ms", 0.0) / 1000.0;
    slew_liftoff_only_ = this->declare_parameter<bool>("gain_slew_liftoff_only", true);
    RCLCPP_WARN(this->get_logger(),
                "ZERO TRIMS gamma (deg): A %.2f B %.2f C %.2f D %.2f (0 = none; a trim is the encoder reading at a level hold "
                "with the command at 0 -- after trimming the state still reads +trim; cmd -> +trim and torque_h -> 0)",
                gamma_trim_[0] * 180.0 / M_PI, gamma_trim_[1] * 180.0 / M_PI, gamma_trim_[2] * 180.0 / M_PI, gamma_trim_[3] * 180.0 / M_PI);
    RCLCPP_WARN(this->get_logger(),
                "GAIN SLEW: %.0f ms ramp of kx/kz/bx/bz %s (0 = off; #49); ky/by (ABAD) still step (#36 wrap)",
                gain_slew_s_ * 1000.0,
                slew_liftoff_only_ ? "INTO FLIGHT only (stance jumps to the request)"
                                   : "at every gain-set switch, both directions");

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

    // BEST_EFFORT, KeepLast(1). This is a 1 kHz control stream in which
    // only the newest sample has value. RELIABLE asks the writer to
    // retransmit stale ones and KEEP_LAST(10) queues 10 ms of backlog to
    // chew through; measured 2026-09-01 this subscription delivered
    // ~45 Hz against a 1 kHz producer, so the leg was held ~20 ms then
    // STEPPED by up to the full template range (17.57 deg of an 18.499
    // deg span). NOTE the bag did NOT miss the same fraction: it recorded
    // several hundred Hz of distinct values with occasional 95-226 ms
    // GAPS. So this is not yet proven to be transport. The IMP_CMD RX /
    // IMP_CMD TX pair below is what settles it -- read both before
    // believing this comment.
    //
    // Only the READER changes: a RELIABLE writer matches a BEST_EFFORT
    // reader, but a BEST_EFFORT writer does NOT match a RELIABLE reader,
    // so touching the writer could silently unmatch a subscriber and stop
    // the robot. This direction cannot.
    // Depth 5, not 1. The loop consumes at most ONE message per tick,
    // so with two free-running 1 kHz loops that are not phase-locked,
    // depth 1 discards every jitter surplus PERMANENTLY -- measured
    // 2026-09-01 as ~780 Hz received against a clean 1000 Hz producer.
    // Depth 5 lets a burst wait one tick instead, at a bounded cost of
    // at most 5 ms of latency and only while saturated. BEST_EFFORT is
    // the part that mattered; the depth was an over-correction.
    rclcpp::QoS imp_qos(rclcpp::KeepLast(5));
    imp_qos.best_effort();
    imp_cmd_sub_ = this->create_subscription<corgi_msgs::msg::ImpedanceCmdStamped>(
        "impedance/command", imp_qos,
        std::bind(&ForceControlNode::imp_cmd_cb, this, std::placeholders::_1));
    
    force_state_sub_ = this->create_subscription<corgi_msgs::msg::ForceStateStamped>(
        "force/state", 10, 
        std::bind(&ForceControlNode::force_state_cb, this, std::placeholders::_1));
    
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

    if (!imp_cmd_seen_) {
        imp_cmd_seen_ = true;
        RCLCPP_WARN(this->get_logger(),
                    "first /impedance/command received -- now publishing. "
                    "Held the output until this moment on purpose: a "
                    "zero-initialised command is theta=0 with kp=50, which "
                    "folds the legs.");
    }

    // Report the ARRIVAL rate once a second. motor_cmd's theta/beta are a
    // pure passthrough of this message, so they can only change as often as
    // it lands: at ~45 Hz against a 1 kHz producer the leg is stepped by
    // however far the template moved in between, which is the jerk. This
    // line is how a run states whether that is still happening.
    ++imp_rx_count_;
    const double now_s = this->now().seconds();
    if (imp_rx_t0_ == 0.0) {
        imp_rx_t0_ = now_s;
        imp_rx_last_ = now_s;
        imp_rx_count_ = 0;
        return;
    }

    // The WORST gap, not just the mean. 780 Hz is equally consistent with
    // harmless uniform jitter (worst gap ~3 ms) and with one 300 ms stall
    // per second (worst gap 300 ms) -- and only the second one is a stutter
    // you can feel. A 17.57 deg beta step needs >=102 consecutive template
    // rows, so the historical holds were >=102 ms; a single-digit worst gap
    // means that phenomenon is gone, whatever the mean says.
    const double gap = now_s - imp_rx_last_;
    imp_rx_last_ = now_s;
    if (gap > imp_rx_worst_gap_) imp_rx_worst_gap_ = gap;

    if (now_s - imp_rx_t0_ >= 1.0) {
        const double hz = imp_rx_count_ / (now_s - imp_rx_t0_);
        // Measured every second, PRINTED every 10 s -- or at once when it
        // matters: rate off by more than 1 %, or a gap over 5 ms.
        static double last_print = 0.0;
        if (std::fabs(hz - 1000.0) > 10.0 || imp_rx_worst_gap_ > 0.005 ||
            now_s - last_print >= 10.0) {
            RCLCPP_WARN(this->get_logger(),
                        "IMP_CMD RX: %.0f Hz, worst gap %.1f ms  (producer runs at "
                        "1000 Hz. The GAP is the number that matters: under ~5 ms "
                        "is jitter, over ~25 ms the leg is being STEPPED)",
                        hz, imp_rx_worst_gap_ * 1000.0);
            last_print = now_s;
        }
        imp_rx_t0_ = now_s;
        imp_rx_count_ = 0;
        imp_rx_worst_gap_ = 0.0;
    }
}

void ForceControlNode::force_state_cb(const corgi_msgs::msg::ForceStateStamped::SharedPtr msg) {
    force_state_ = *msg;
}

void ForceControlNode::motor_state_cb(const corgi_msgs::msg::MotorStateStamped::SharedPtr msg) {
    motor_state_ = *msg;
}

void ForceControlNode::imu_cb(const corgi_msgs::msg::ImuStamped::SharedPtr msg) {
    imu_ = *msg;
}

void ForceControlNode::quaternion_to_euler(const Eigen::Quaterniond& q, double& roll, double& pitch, double& yaw) {
    Eigen::Quaterniond q_norm = q.normalized();

    roll = std::atan2(2.0 * (q_norm.w() * q_norm.x() + q_norm.y() * q_norm.z()),
                      1.0 - 2.0 * (q_norm.x() * q_norm.x() + q_norm.y() * q_norm.y()));

    pitch = std::asin(2.0 * (q_norm.w() * q_norm.y() - q_norm.z() * q_norm.x()));

    yaw = std::atan2(2.0 * (q_norm.w() * q_norm.z() + q_norm.x() * q_norm.y()),
                     1.0 - 2.0 * (q_norm.y() * q_norm.y() + q_norm.z() * q_norm.z()));
}

void ForceControlNode::force_control(corgi_msgs::msg::ImpedanceCmd* imp_cmd_, 
                                       Eigen::MatrixXd phi_vel_prev_, 
                                       corgi_msgs::msg::MotorState* motor_state_, 
                                       corgi_msgs::msg::ForceState* force_state_, 
                                       corgi_msgs::msg::MotorCmd* motor_cmd_, 
                                       double pitch) {
    // force command (3D)
    // Gamma zero trim (2026-09-06, log S325.13; review wf_930d9335): the ABAD
    // encoders read +0.3..+0.9 deg at a level hold with the command at 0 --
    // the same value at a wrapped (~130 N.m/rad) and an unwrapped (~460)
    // ABAD gain, i.e. a zero error, not a deflection (#35). A trim is that
    // reading: the law sees (encoder - trim) and commands (target + trim).
    // After trimming, /motor/state STILL reads +trim at a planted hold; what
    // changes is torque_h (toward 0) and cmd - state (toward 0). Beta is NOT
    // trimmed: its hold offsets change sign between runs and are friction on
    // the 600 N/m tangential spring, for which this correction has the wrong
    // sign. 0.0 = bit-identical.
    const double beta_meas = motor_state_->beta;
    const double gamma_meas = motor_state_->gamma - trim_gamma_cur_;
    // ImpedanceCmd fx fy fz is the force the leg puts on the ground in the
    // BODY frame (CONVENTIONS.md section 4); J_fb works in the leg model's
    // frame (x back, y outward, z up). Convert once, here, with the map
    // force_estimation uses the other way (corgi_utils/leg_frame.hpp).
    // Until 2026-11-13 the command went into J^T unconverted: +fx came out as
    // -fx at the ground on every leg (sim plates and the robot, log 344, a
    // 180 deg plate-vs-command phase on the fore-aft rock), and +fy as -fy on
    // B and C, which gslip_pronk's lat_sign undid. fz was already right.
    const Eigen::Vector3d f_cmd_leg = corgi::body_to_leg_model(
        Eigen::Vector3d(imp_cmd_->fx, imp_cmd_->fy, imp_cmd_->fz), leg_idx_cur_);
    Eigen::MatrixXd force_des(3, 1);
    force_des << f_cmd_leg.x(), f_cmd_leg.y(), f_cmd_leg.z();

    // body frame, both sides (ForceState is body frame too); not used below
    Eigen::MatrixXd force_err(3, 1);
    force_err << imp_cmd_->fx - force_state_->fx,
                 imp_cmd_->fy - force_state_->fy,
                 imp_cmd_->fz - force_state_->fz;
    
    // position command and state (3D)
    Eigen::MatrixXd pos_des(3, 1);

    LegModel& legmodel = kinematics_.get_leg_model();
            
    Eigen::MatrixXd P_poly = Eigen::MatrixXd::Zero(2, 8);
    Eigen::MatrixXd P_poly_deriv = Eigen::MatrixXd::Zero(2, 7);
    Eigen::MatrixXd P_theta = Eigen::MatrixXd::Zero(2, 1);
    Eigen::MatrixXd P_theta_deriv = Eigen::MatrixXd::Zero(2, 1);
    
    // Use contact_map_3d to get alpha and contact point
    legmodel.contact_map_3d(motor_state_->theta, beta_meas + pitch, gamma_meas);
    
    // calculate jacobian
    P_poly = kinematics_.calculate_P_poly_3d(legmodel.alpha);
    for (int i=0; i<7; i++) P_poly_deriv.col(i) = P_poly.col(i+1)*(i+1);
    for (int i=0; i<8; i++) P_theta += P_poly.col(i) * pow(motor_state_->theta, i); 
    for (int i=0; i<7; i++) P_theta_deriv += P_poly_deriv.col(i) * pow(motor_state_->theta, i);

    double beta_fb = beta_meas + pitch;
    double gamma_fb = gamma_meas;
    double cos_beta = std::cos(beta_fb);
    double sin_beta = std::sin(beta_fb);
    double cos_gamma = std::cos(gamma_fb);
    double sin_gamma = std::sin(gamma_fb);

    double p_poly_x = P_theta(0, 0);
    double p_poly_z = P_theta(1, 0);
    double p_beta_x = p_poly_x * cos_beta - p_poly_z * sin_beta;
    double p_beta_z = p_poly_x * sin_beta + p_poly_z * cos_beta;
    double p_expected_x = p_beta_x;
    double p_expected_y = legmodel.d_wheel * cos_gamma - p_beta_z * sin_gamma;
    double p_expected_z = legmodel.d_wheel * sin_gamma + p_beta_z * cos_gamma;
    double err_x = legmodel.contact_p_3d[0] - p_expected_x;
    double err_y = legmodel.contact_p_3d[1] - p_expected_y;
    double err_z = legmodel.contact_p_3d[2] - p_expected_z;

    Eigen::MatrixXd J_fb(3, 3);
    J_fb = kinematics_.calculate_jacobian_3d(P_theta, P_theta_deriv, beta_meas + pitch, gamma_meas, legmodel.d_wheel);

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

    // Gain slew (#49, 2026-09-06; v2 after review wf_930d9335): at every
    // gain-set switch (stance <-> flight) the commanded Cartesian gains step
    // (k_radial -> k_flight, b_tangential -> b_flight ...) and the joint PD
    // turns the step into a 40-51 N.m torque spike per leg on every stride,
    // at any stance stiffness. Ramp the SAGITTAL gains kx/kz/bx/bz linearly
    // over gain_slew_s_ seconds of wall time, all four in lockstep, restarting
    // from the current value if the request changes mid-ramp. K and B are
    // then built from the slewed values, so the diagonals and the coupling
    // stay consistent and every mode stays positive throughout. ky/by (the
    // ABAD) are NOT slewed: the flight set's kp_h sits above the 12-bit CAN
    // ceiling and a ramp through it would sweep the delivered gain through
    // zero (#36) -- the ABAD keeps today's step. The pose-driven variation
    // inside a phase lives in J_fb and passes through untouched. 0 = off
    // (bit-identical).
    double kx_s = imp_cmd_->kx, kz_s = imp_cmd_->kz, bx_s = imp_cmd_->bx, bz_s = imp_cmd_->bz;
    if (gain_slew_s_ > 0.0) {
        const int L = leg_idx_cur_;
        const double req[4] = {kx_s, kz_s, bx_s, bz_s};
        if (!slew_valid_[L]) {
            for (int k = 0; k < 4; ++k) { slew_start_[L][k] = req[k]; slew_target_[L][k] = req[k]; }
            slew_s_[L] = 1.0; slew_valid_[L] = true;
        }
        bool changed = false;
        for (int k = 0; k < 4; ++k) if (req[k] != slew_target_[L][k]) changed = true;
        if (changed) {
            ++slew_switch_n_;
            if (slew_s_[L] < 1.0) { ++slew_cut_n_; if (slew_s_[L] < slew_cut_min_s_) slew_cut_min_s_ = slew_s_[L]; }
            for (int k = 0; k < 4; ++k) {
                slew_start_[L][k] = slew_start_[L][k] + slew_s_[L] * (slew_target_[L][k] - slew_start_[L][k]);
                slew_target_[L][k] = req[k];
            }
            slew_s_[L] = 0.0;
        }
        // Ramp INTO flight only, by default (v4, from ladder_slew1): the spike
        // this exists to remove sits ~10 ms after the switch to the flight set
        // (777/792 per-leg peaks, log S325.13), while ramping at TOUCHDOWN
        // holds the tangential spring near k_flight for the ramp's length and
        // fights the stance sweep -- 30 ms of it cost ~30 % of the hop energy
        // (landings 29 -> 21 m/s2, peak current 41 -> 25 A). In stance, jump
        // straight to the request.
        if (slew_liftoff_only_ && imp_cmd_->leg_frame) slew_s_[L] = 1.0;
        else slew_s_[L] = std::min(1.0, slew_s_[L] + slew_dt_ / gain_slew_s_);
        double out[4];
        for (int k = 0; k < 4; ++k) out[k] = slew_start_[L][k] + slew_s_[L] * (slew_target_[L][k] - slew_start_[L][k]);
        kx_s = out[0]; kz_s = out[1]; bx_s = out[2]; bz_s = out[3];
    }

    M(0, 0) = imp_cmd_->mx; M(1, 1) = imp_cmd_->my; M(2, 2) = imp_cmd_->mz;

    // The leg-frame basis, built from the MEASURED contact point:
    //   e_r  radial, hip -> contact, projected into the sagittal (x-z) plane
    //   e_t  tangential, perpendicular to e_r in that plane
    //   e_y  lateral, body y
    //
    // Hoisted out of the leg_frame branch (2026-08-22) because the clocked
    // feedforward below needs e_t in BOTH phases: Lu & Lin eq 11 regulates the
    // leg in stance and in flight (p5, S2.3), and the flight branch commands
    // isotropic gains for which the rotation is the identity anyway.
    Eigen::Vector3d e_r(legmodel.contact_p_3d[0], 0.0, legmodel.contact_p_3d[2]);
    const double radial_norm = e_r.norm();
    const bool leg_basis_ok = radial_norm >= 1e-9;
    Eigen::Vector3d e_t(0.0, 0.0, 0.0);
    if (leg_basis_ok) {
        e_r /= radial_norm;
        e_t = Eigen::Vector3d(-e_r(2), 0.0, e_r(0));
    }

    // With the gain slew on, ALWAYS build in the leg frame (review
    // wf_5b550d3e): the producer flips leg_frame on the same tick as the
    // gain set, and a scalar ramp placed on body axes on that tick swaps the
    // stiff and the compliant axis instead of ramping them. The flight set
    // is isotropic in kx/kz, so its leg-frame build kx*(e_r e_r^T + e_t
    // e_t^T) is the same matrix as the body-frame diag(kx, ky, kz) -- exact
    // once the ramp completes, and the ramp itself stays in one basis.
    if (imp_cmd_->leg_frame || gain_slew_s_ > 0.0) {
        // The G-SLIP spring acts along the leg, so the commanded stiffness is
        // given in the leg frame and rotated here. Building the basis from the
        // contact point keeps K and B free of sign conventions -- e_t enters as
        // the outer product e_t*e_t^T, where its sign cancels. NOTE that the
        // feedforward below is LINEAR in e_t, so its sign does NOT cancel; that
        // is what the constructor's sign self-check exists to catch.
        if (!leg_basis_ok) {
            // Degenerate (contact directly under the hip axis): fall back to
            // body-frame axes rather than normalising a zero vector.
            K(0, 0) = kx_s; K(1, 1) = imp_cmd_->ky; K(2, 2) = kz_s;
            B(0, 0) = bx_s; B(1, 1) = imp_cmd_->by; B(2, 2) = bz_s;
        } else {
            Eigen::Vector3d e_y(0.0, 1.0, 0.0);

            K = kx_s * (e_r * e_r.transpose())
              + imp_cmd_->ky * (e_y * e_y.transpose())
              + kz_s * (e_t * e_t.transpose());
            B = bx_s * (e_r * e_r.transpose())
              + imp_cmd_->by * (e_y * e_y.transpose())
              + bz_s * (e_t * e_t.transpose());
        }
    } else {
        B(0, 0) = bx_s; B(1, 1) = imp_cmd_->by; B(2, 2) = bz_s;
        K(0, 0) = kx_s; K(1, 1) = imp_cmd_->ky; K(2, 2) = kz_s;
    }

    // ---- The clocked-torque feedforward (Lu & Lin 2024 eq 11's D term) -------
    //
    // The damper above brakes to ZERO velocity: its torque is -B_joint*phi_dot,
    // executed as the driver's diagonal kd plus the off-diagonal coupling below.
    // eq 11 damps to the CLOCK'S rate instead:  k_D*(dtheta_fp - dtheta).
    // The difference is a constant feedforward +B*v_ref, which is what this is.
    //
    // v_ref is the commanded tangential contact velocity: the leg-angle rate
    // dbeta_ref times the lever |hip -> contact|, which is radial_norm -- the
    // SAME measured geometry e_t came from, so the lever is never re-derived
    // anywhere else. Together with the B term above the tangential law is now
    // bz*(v_ref - v_measured).
    //
    // Co-gated with the damping it corrects by construction: same bz, same e_t,
    // same degeneracy guard. dbeta_ref == 0 reproduces the old behaviour bitwise.
    Eigen::MatrixXd f_clock = Eigen::MatrixXd::Zero(3, 1);
    if (leg_basis_ok && imp_cmd_->dbeta_ref != 0.0) {
        f_clock = bz_s * (imp_cmd_->dbeta_ref * radial_norm) * e_t;
    }

    // PROOF OF ACTION, from inside the law itself.
    //
    // S151 established that a printed PARAMETER proves only that it was
    // read -- S138's apex channel printed its parameters faithfully for ten
    // runs and never fired. This line is different: it prints the value the
    // impedance law just computed, from the live message and the measured
    // pose. If it reads 0.00 on an arm that commanded a non-zero scale, the
    // term did not reach the law and the run is void.
    //
    // Throttled to 5 s. Which leg wins the throttle is arbitrary and does not
    // matter -- all four are commanded the same clock.
    //
    // Needed because the arm-vs-arm statistical check is confounded: measured
    // on banked config-of-record captures, the stance median of
    // (t_ff_L + t_ff_R) moves 3.9 N.m between two cells that BOTH ran with no
    // feedforward at all, purely from the pose change. That is 60% of the
    // signal this term is meant to add.
    // ONLY when the term is actually live. The first version printed on every
    // throttle window regardless, which sounds harmless and is not: with
    // clock_ff_phase = "stance", 59.4% of the v070 cycle is flight where
    // dbeta_ref is 0, so a correctly engaged arm printed "tau_beta=+0.000"
    // most of the time -- and the harness assert reads ONE line with head -1.
    // A correct arm would have been marked INVALID roughly 3 times in 5.
    // Printing only when non-zero makes the LINE ITSELF the evidence.
    if (leg_basis_ok && imp_cmd_->dbeta_ref != 0.0) {
        RCLCPP_WARN_THROTTLE(
            this->get_logger(), *this->get_clock(), 5000,
            "CLOCK FF ACTIVE: dbeta_ref=%+.4f rad/s bz=%.1f lever=%.4f m "
            "-> |f_clock|=%.3f N, tau_beta=%+.3f N.m (%.3f N.m/motor)",
            imp_cmd_->dbeta_ref, bz_s, radial_norm, f_clock.norm(),
            bz_s * imp_cmd_->dbeta_ref * radial_norm * radial_norm,
            0.5 * bz_s * imp_cmd_->dbeta_ref * radial_norm * radial_norm);
    }

    eta_cmd << imp_cmd_->theta, imp_cmd_->beta, imp_cmd_->gamma;
    trq_cmd_base = J_fb.transpose() * (force_des + f_clock + inertia_ff_scale_ * (M*(-acc_fb)));

    // calculate phi command
    Eigen::MatrixXd phi_des(3, 1);
    phi_des << eta_cmd(1, 0) + eta_cmd(0, 0) - 17/180.0*M_PI,
               eta_cmd(1, 0) - eta_cmd(0, 0) + 17/180.0*M_PI,
               eta_cmd(2, 0);

    Eigen::MatrixXd phi_fb(3, 1);
    phi_fb << beta_meas + phi_pitch_scale_ * pitch + motor_state_->theta - 17/180.0*M_PI,
              beta_meas + phi_pitch_scale_ * pitch - motor_state_->theta + 17/180.0*M_PI,
              gamma_meas;

    Eigen::MatrixXd phi_err = phi_des-phi_fb;

    // Equivalent joint PD gains
    Eigen::MatrixXd K_joint = J_fb.transpose() * K * J_fb;
    Eigen::MatrixXd B_joint = J_fb.transpose() * B * J_fb;

    // Extract diagonal terms for actual PD controller
    double kp_l_cmd = K_joint(0, 0);
    double kp_r_cmd = K_joint(1, 1);
    double kp_h_cmd = K_joint(2, 2);

    double kd_l_cmd = B_joint(0, 0);
    double kd_r_cmd = B_joint(1, 1);
    double kd_h_cmd = B_joint(2, 2);

    // Initial torque command
    trq_cmd = trq_cmd_base;

    // Coupling compensation
    for (int i=0; i<3; ++i) {
        for (int j=0; j<3; ++j) {
            if (i != j) {
                trq_cmd(i) += coupling_scale_ * K_joint(i, j) * phi_err(j);
                trq_cmd(i) += coupling_scale_ * B_joint(i, j) * (-phi_vel(j));
            }
        }
    }

    // send to motor command
    motor_cmd_->theta = eta_cmd(0, 0);
    motor_cmd_->beta = eta_cmd(1, 0);
    motor_cmd_->gamma = eta_cmd(2, 0) + trim_gamma_cur_;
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
    // Clamp to min_theta, the same clamp the else branch already applies
    // before force_control(). This branch did NOT have it: it passed theta
    // straight through, which is how it came to command theta = 0 -- a fully
    // folded leg -- with a live kp of 50 while the robot stood at 18.6 deg
    // (2026-09-01). The vault's implementation log has meanwhile been
    // asserting that this branch clamps to 17 deg; now it does.
    //
    // A no-op for any correct producer: the v070 template spans 83.2-100.0
    // deg and anything below 17 deg is outside the leg model's range.
    motor_cmd_->theta = (imp_cmd_->theta < 17/180.0*M_PI)
                            ? 17/180.0*M_PI
                            : imp_cmd_->theta;
    motor_cmd_->beta = imp_cmd_->beta;
    motor_cmd_->gamma = imp_cmd_->gamma + trim_gamma_cur_;   // same encoder-frame target as force_control()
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
    // Publish NOTHING until something has told us what to command.
    //
    // A default-constructed ImpedanceCmd has every gain at 0, so the
    // dispatch below takes the position_control branch, which commands
    // theta = 0 (below min_theta 16.9 deg -- a fully folded leg) with a
    // live kp of 50. That is not a neutral default; it is a hard pull
    // toward closed, and it ran on every startup with every producer --
    // reported 2026-09-01 as "delayed start then a sudden jump" on both
    // gslip_pronk and corgi_csv_control.
    //
    // Holding the output leaves the robot under whatever the FSM last
    // commanded, which is the correct thing to do while waiting.
    if (!imp_cmd_seen_) {
        const double now_w = this->now().seconds();
        if (imp_wait_t0_ == 0.0) imp_wait_t0_ = now_w;
        if (now_w - imp_wait_t0_ >= 2.0) {
            imp_wait_t0_ = now_w;
            RCLCPP_WARN(this->get_logger(),
                        "waiting for the first /impedance/command -- "
                        "publishing NOTHING until then (a zero-initialised "
                        "command is theta=0 with kp=50, i.e. fold the legs). "
                        "%zu publisher(s) seen on the topic.",
                        this->count_publishers("impedance/command"));
        }
        return;
    }

    // The producer has gone away -- stop asserting a setpoint.
    //
    // Dropping the trigger ends gslip_pronk's gait loop and it stops
    // publishing, but THIS node does not exit: it went on re-sending the
    // last pronk pose at 1 kHz forever. Start corgi_homing (Set Home) and
    // there are then two writers on motor/command -- one holding the pronk
    // pose at kp_h ~710, one ramping to 18.4 deg at kp 90 -- and the
    // firmware takes them alternately. Reported from the robot 2026-09-01
    // as the robot "spazzing out" after Set Home with the pronk launch
    // still open.
    //
    // Same principle as the startup guard above, at the other end of the
    // run: publish only while something is telling us what to publish.
    //
    // 500 ms is measured, not chosen: the worst observed arrival gap is
    // 19.0 ms at reader depth 5, so this is ~26x the worst real hiccup and
    // cannot fire on jitter. Benign either way -- the firmware holds its
    // last command, which is exactly what was being re-sent.
    {
        const double silent = this->now().seconds() - imp_rx_last_;
        if (silent > 0.5) {
            if (!imp_stream_dead_) {
                imp_stream_dead_ = true;
                RCLCPP_WARN(this->get_logger(),
                            "impedance/command silent for %.1f s -- NO LONGER "
                            "PUBLISHING motor/command. The firmware holds its "
                            "last command. This frees the topic so homing or "
                            "csv control cannot end up fighting a stale "
                            "controller at 1 kHz.", silent);
            }
            return;
        }
        if (imp_stream_dead_) {
            imp_stream_dead_ = false;
            RCLCPP_WARN(this->get_logger(),
                        "impedance/command resumed -- publishing again.");
        }
    }

    Eigen::Quaterniond body_angle_quat;
    double roll = 0;
    double pitch = 0;
    double yaw = 0;

    body_angle_quat = {imu_.orientation.w, imu_.orientation.x, imu_.orientation.y, imu_.orientation.z};
    quaternion_to_euler(body_angle_quat, roll, pitch, yaw);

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

    unsigned zero_gain_mask = 0;
    double zero_gain_theta = 0.0;
    // Tick interval for the gain slew in the NODE clock (so a ramp is the same
    // number of controller milliseconds in Webots at any real-time factor),
    // clamped so that a burst of catch-up ticks after a stall advances the
    // ramp by about nothing.
    {
        const double wall = this->now().seconds();   // node clock: sim time in Webots, system time on the robot
        double dt = (slew_last_wall_ > 0.0) ? (wall - slew_last_wall_) : 0.001;
        if (dt < 0.0) dt = 0.0;
        if (dt > 0.002) dt = 0.002;
        slew_dt_ = dt; slew_last_wall_ = wall;
    }
    for (int i=0; i<4; i++){
        leg_idx_cur_ = i;                  // both branches below read these
        trim_gamma_cur_ = gamma_trim_[i];
        if (imp_cmd_modules[i]->kx == 0 && imp_cmd_modules[i]->ky == 0 && imp_cmd_modules[i]->kz == 0 && 
            imp_cmd_modules[i]->bx == 0 && imp_cmd_modules[i]->by == 0 && imp_cmd_modules[i]->bz == 0) {
            // Record, do not log here: this is inside a 4-leg loop at 1 kHz, and
            // an unthrottled per-leg warn is 4000 lines/s. Flooding the launch
            // pipe until write() blocks the control thread is a fault this file
            // has already caused once (leg_model.cpp, S313/S318.5).
            zero_gain_mask |= (1u << i);
            zero_gain_theta = imp_cmd_modules[i]->theta;
            position_control(imp_cmd_modules[i], motor_cmd_modules[i]);
        }
        else {
            if (imp_cmd_modules[i]->theta < 17/180.0*M_PI) { imp_cmd_modules[i]->theta = 17/180.0*M_PI; }

            // Same pitch sign for all four legs. Until 2026-09-02 legs B and
            // C (i == 1, 2) received -pitch on the assumption that their beta
            // arrives mirrored. It does not: the bridge publishes motor/state
            // frame-consistent (measured beta reads the same sign on all four
            // legs, -6..-7 deg, against one commanded -9.25 deg), so B/C were
            // evaluated at beta - pitch instead of beta + pitch -- a 2*pitch
            // error in contact_map_3d, J_fb and phi_fb that only appears when
            // the body pitches, only on the mirrored legs, and only through
            // this path. In the straps that made the coupling term pump
            // energy into B and C (+10 N.m.rad/s on the r motors, net zero on
            // A and D) and limit-cycle under any held pitch; limp and IDLE
            // holds were quiet. Bisected with phi_pitch_scale/coupling_scale.
            force_control(imp_cmd_modules[i], phi_vel_prev_modules_[i], motor_state_modules[i], force_state_modules[i], motor_cmd_modules[i], pitch);

        }
        phi_vel_prev_modules_[i] << motor_state_modules[i]->velocity_l, motor_state_modules[i]->velocity_r, motor_state_modules[i]->velocity_h;
    }

    // The all-zero-gain branch, announced. Verified 2026-09-01 that
    // nothing in the built tree needs it -- but it is two commands away:
    //   ros2 param set /gslip_pronk_node k_flight 0.0
    //   ros2 param set /gslip_pronk_node b_flight 0.0
    // The flight arm derives all six gains from that pair, and it governs
    // the standup ramp and the pre-trigger hold as well as flight, so two
    // numbers put every leg into fixed kp-50 joint PD for most of a run.
    if (zero_gain_mask) {
        ++zero_gain_ticks_;
        char legs[5] = {0, 0, 0, 0, 0};
        int n = 0;
        for (int i = 0; i < 4; ++i) {
            if (zero_gain_mask & (1u << i)) legs[n++] = static_cast<char>('A' + i);
        }
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                             "ZERO-GAIN COMMAND on leg(s) %s: all six "
                             "impedance gains are 0, so force_control is in "
                             "position_control -- fixed joint PD (kp 50, "
                             "kd 1, torque 0), NOT impedance. Commanded "
                             "theta %.1f deg. %llu tick(s) since the last "
                             "report. Usual cause: k_flight/b_flight set to "
                             "zero, or a producer publishing a "
                             "default-constructed module.",
                             legs, zero_gain_theta * 180.0 / M_PI,
                             zero_gain_ticks_);
        zero_gain_ticks_ = 0;
    }

    // dynamic friction compensation
    if (!kinematics_.is_sim()){
        for (int i=0; i<4; i++) {
            double phi_l = motor_state_modules[i]->theta + motor_state_modules[i]->beta - 17/180.0*M_PI;
            double phi_r = motor_state_modules[i]->beta - motor_state_modules[i]->theta + 17/180.0*M_PI;
            double gamma_fb = motor_state_modules[i]->gamma;

            // Deadband + direction latch. The raw form was
            //     if (phi > phi_prev) -= f;  else += f;
            // which, on a CAN position word quantised at 0.1648 deg while
            // the standup ramp advances 0.0413 deg per tick, holds
            // phi == phi_prev for ~4 ticks in 5 -- so it read QUANTISATION,
            // not direction, and chattered +/-0.625 N.m (1.25 peak to peak)
            // at up to 1 kHz against a 2.6-3.3 N.m load. The equal case
            // fell to `else`, so a stationary joint also carried a
            // permanent +friction bias. Live in EVERY phase, standup and
            // pronk alike, which is why nothing about scheduling, QoS or
            // startup order ever touched the symptom.
            //
            // Corroborated in Alex's bag: cmd_trq_r_a has a monotonicity
            // ratio of 0.00 -- it reverses constantly and goes nowhere.
            //
            // (The latch changed WHEN the sign flips; the sign itself was
            // corrected separately, below.) phi_prev advances ONLY on a decisive move, so slow real
            // motion accumulates instead of being lost to rounding, and the
            // direction starts at 0 so a parked leg carries no bias.
            // Seed from the first real reading: phi_prev starts at 0, so the
            // first tick otherwise "moves" by the whole startup angle and
            // latches that direction until the motor really reverses.
            if (!phi_prev_seeded_) {
                phi_prev_modules_[i](0, 0) = phi_l;
                phi_prev_modules_[i](1, 0) = phi_r;
            }

            const double d_r = phi_r - phi_prev_modules_[i](1, 0);
            if (d_r > friction_deadband_) {
                fric_dir_[i][1] = +1;
                phi_prev_modules_[i](1, 0) = phi_r;
            } else if (d_r < -friction_deadband_) {
                fric_dir_[i][1] = -1;
                phi_prev_modules_[i](1, 0) = phi_r;
            }
            // SIGN (2026-11-13): ADD friction in the direction of motion.
            // +torque drives +phi on every motor (measure_friction.py
            // 2026-10-29, run 20261029_210644: tau(phi rising) > tau(phi
            // falling) on all eight, 10/20/40 deg/s, each torque against its
            // own velocity), so the motor has to push WITH the motion to beat
            // friction. Until this date the term was subtracted, which added
            // friction instead of cancelling it (log 344, A2). The
            // conversion at the bridge keeps tau and phi in one frame, so
            // the sign is the same on every leg.
            if (fric_dir_[i][1] > 0)
                motor_cmd_modules[i]->torque_r += friction_ff_scale_ * friction_[2*i];
            else if (fric_dir_[i][1] < 0)
                motor_cmd_modules[i]->torque_r -= friction_ff_scale_ * friction_[2*i];

            const double d_l = phi_l - phi_prev_modules_[i](0, 0);
            if (d_l > friction_deadband_) {
                fric_dir_[i][0] = +1;
                phi_prev_modules_[i](0, 0) = phi_l;
            } else if (d_l < -friction_deadband_) {
                fric_dir_[i][0] = -1;
                phi_prev_modules_[i](0, 0) = phi_l;
            }
            if (fric_dir_[i][0] > 0)
                motor_cmd_modules[i]->torque_l += friction_ff_scale_ * friction_[2*i+1];
            else if (fric_dir_[i][0] < 0)
                motor_cmd_modules[i]->torque_l -= friction_ff_scale_ * friction_[2*i+1];

            // gamma has no friction term specified; only its history is kept.
            phi_prev_modules_[i](2, 0) = gamma_fb;
        }
        // only once a real state has arrived (an all-default message has stamp 0)
        if (motor_state_.header.stamp.sec != 0 || motor_state_.header.stamp.nanosec != 0) phi_prev_seeded_ = true;
    }

    // WHICH legs are outside the leg model's range. leg_model cannot say:
    // it is one shared instance reused for all four legs, so its clamp
    // report names a value but never a module. This does. Measured
    // 2026-09-01, 3 of 4 contact_map_3d calls per tick were clamped, and
    // every one of them corrupts that leg's torque/kp/kd through J_fb,
    // e_t and contact_p_3d -- commanded theta/beta are untouched.
    {
        const double now_s = this->now().seconds();
        if (state_probe_t0_ == 0.0) {
            state_probe_t0_ = now_s;
        } else if (now_s - state_probe_t0_ >= 1.0) {
            state_probe_t0_ = now_s;
            const double r2d = 180.0 / M_PI;
            // Printed every 10 s, or at once when a leg leaves the leg model's
            // range or a gain ramp is cut. At 1 Hz these three lines buried
            // everything else in the launch log.
            static double last_print = 0.0;
            static long last_cut_n = 0;
            const auto outside = [r2d](double th) {
                return th * r2d < 16.9 || th * r2d > 160.0;
            };
            const bool alarm = outside(motor_state_.module_a.theta) ||
                               outside(motor_state_.module_b.theta) ||
                               outside(motor_state_.module_c.theta) ||
                               outside(motor_state_.module_d.theta) ||
                               slew_cut_n_ > last_cut_n;
            if (alarm || now_s - last_print >= 10.0) {
                last_print = now_s;
                last_cut_n = slew_cut_n_;
                RCLCPP_WARN(this->get_logger(),
                            "MEASURED THETA (deg): A %.2f  B %.2f  C %.2f  D %.2f"
                            "  -- leg model accepts 16.9 to 160.0; the v070"
                            " template spans 83.2 to 100.0",
                            motor_state_.module_a.theta * r2d,
                            motor_state_.module_b.theta * r2d,
                            motor_state_.module_c.theta * r2d,
                            motor_state_.module_d.theta * r2d);
                RCLCPP_WARN(this->get_logger(),
                            "MEASURED GAMMA (deg) state/cmd/torque_h(N.m): A %.2f/%.2f/%.1f  B %.2f/%.2f/%.1f  C %.2f/%.2f/%.1f  D %.2f/%.2f/%.1f"
                            "  -- with trims the state stays at +trim; cmd -> +trim and torque_h -> 0 mean the trim sign is right",
                            motor_state_.module_a.gamma * r2d, motor_cmd_.module_a.gamma * r2d, motor_state_.module_a.torque_h,
                            motor_state_.module_b.gamma * r2d, motor_cmd_.module_b.gamma * r2d, motor_state_.module_b.torque_h,
                            motor_state_.module_c.gamma * r2d, motor_cmd_.module_c.gamma * r2d, motor_state_.module_c.torque_h,
                            motor_state_.module_d.gamma * r2d, motor_cmd_.module_d.gamma * r2d, motor_state_.module_d.torque_h);
                if (gain_slew_s_ > 0.0) {
                    RCLCPP_WARN(this->get_logger(),
                                "GAIN SLEW: %ld gain-set switches so far, %ld ramps cut short by the next switch (shortest reached %.0f %% of %.0f ms)"
                                " -- a cut ramp means the delivered stiffness never reached the request that phase",
                                slew_switch_n_, slew_cut_n_, 100.0 * slew_cut_min_s_, gain_slew_s_ * 1000.0);
                }
            }
        }
    }

    motor_cmd_.header.stamp = this->now();
    
    // Slew limit, applied to what is actually PUBLISHED so nothing
    // upstream can bypass it. Seeded on the first tick (never limits it),
    // then each axis may move at most rate*dt per tick. A no-op unless
    // the command steps harder than any legitimate template motion.
    if (cmd_slew_theta_ > 0.0 || cmd_slew_beta_ > 0.0) {
        corgi_msgs::msg::MotorCmd* mods[4] = {
            &motor_cmd_.module_a, &motor_cmd_.module_b,
            &motor_cmd_.module_c, &motor_cmd_.module_d};
        const double dt_s = 0.001;   // the 1 kHz control tick
        const double d2r = M_PI / 180.0;
        const double max_th = cmd_slew_theta_ * d2r * dt_s;
        const double max_be = cmd_slew_beta_ * d2r * dt_s;
        bool bit = false;
        for (int i = 0; i < 4; ++i) {
            if (!cmd_slew_primed_) {
                cmd_slew_prev_th_[i] = mods[i]->theta;
                cmd_slew_prev_be_[i] = mods[i]->beta;
                continue;
            }
            if (max_th > 0.0) {
                const double d = mods[i]->theta - cmd_slew_prev_th_[i];
                if (d > max_th)       { mods[i]->theta = cmd_slew_prev_th_[i] + max_th; bit = true; }
                else if (d < -max_th) { mods[i]->theta = cmd_slew_prev_th_[i] - max_th; bit = true; }
            }
            if (max_be > 0.0) {
                const double d = mods[i]->beta - cmd_slew_prev_be_[i];
                if (d > max_be)       { mods[i]->beta = cmd_slew_prev_be_[i] + max_be; bit = true; }
                else if (d < -max_be) { mods[i]->beta = cmd_slew_prev_be_[i] - max_be; bit = true; }
            }
            cmd_slew_prev_th_[i] = mods[i]->theta;
            cmd_slew_prev_be_[i] = mods[i]->beta;
        }
        cmd_slew_primed_ = true;
        if (bit) {
            ++cmd_slew_hits_;
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                                 "CMD SLEW BIT on %ld tick(s) so far -- the "
                                 "command stream is stepping faster than any "
                                 "template motion. The limiter is covering "
                                 "for it; the cause is still upstream.",
                                 cmd_slew_hits_);
        }
    }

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
        // Ctrl-C invalidates the context between the ok() check and this
        // call. Whether sleep_until() returns false or THROWS is a race:
        // force_estimation aborted here until the previous commit, and then
        // force_control started aborting in its place. Guard both.
        if (!rclcpp::ok()) break;
        try {
        if(!this->get_clock()->sleep_until(next_time)){
            RCLCPP_WARN(this->get_logger(), "Sleep until failed!");
            break;
        }
        } catch (const rclcpp::exceptions::RCLError&) {
            break;   // shutdown already invalidated the context
        } catch (const std::runtime_error&) {
            break;   // same, thrown as a plain runtime_error by rclcpp
        }
    }
}



// S313: real-time scheduling for the 1 kHz loop. Two of three hardware
// air runs on 2026-08-31 published motor commands whose VALUES changed at
// ~15 Hz while every timestamp still said 1 kHz -- this loop was
// publishing on schedule but consuming STALE imp_cmd, i.e. spin_some was
// starved of CPU. The robot is then step-commanded in ~50x jumps (the
// observed "spazzing"). SCHED_FIFO makes the loop immune to that load.
// Needs CAP_SYS_NICE or root; without it we warn and continue at normal
// priority rather than refusing to start. Off with CORGI_RT_PRIORITY=0.
static void corgi_try_realtime(const rclcpp::Logger& log) {
    const char* env = std::getenv("CORGI_RT_PRIORITY");
    int prio = env ? std::atoi(env) : 80;
    if (prio <= 0) {
        RCLCPP_WARN(log, "REALTIME: disabled (CORGI_RT_PRIORITY=%d)", prio);
        return;
    }
    struct sched_param sp;
    sp.sched_priority = prio;
    if (sched_setscheduler(0, SCHED_FIFO, &sp) == 0) {
        RCLCPP_WARN(log, "REALTIME: SCHED_FIFO priority %d ACQUIRED -- the "
                         "1 kHz loop is protected from desktop/encoder load",
                    prio);
    } else {
        RCLCPP_WARN(log, "REALTIME: could NOT set SCHED_FIFO %d (%s). Running "
                         "at normal priority: commands may degrade to ~15 Hz "
                         "under CPU load (S313). Fix: sudo setcap "
                         "cap_sys_nice+ep on the binary, or 'chrt -f %d'.",
                    prio, std::strerror(errno), prio);
    }
}

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<ForceControlNode>();
    corgi_try_realtime(node->get_logger());
    node->run();
    rclcpp::shutdown();
    return 0;
}
