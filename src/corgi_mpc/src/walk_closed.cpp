// Walking with the convex MPC on the ABAD Corgi.
//
// WalkGait supplies the leg trajectory (theta, beta; gamma = 0) and the swing
// phases. The MPC turns the body state into ground reaction forces for the
// stance legs, which go out as feed-forward forces on impedance/command.
//
// Frames: forces and the body state are in the world frame (z up), the same
// frame force_control uses for the impedance command.

#include <array>
#include <cmath>
#include <vector>

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/vector3.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_msgs/msg/bool.hpp"
#include "corgi_msgs/msg/impedance_cmd_stamped.hpp"
#include "corgi_msgs/msg/trigger_stamped.hpp"
#include "corgi_msgs/msg/motor_state_stamped.hpp"
#include "corgi_msgs/msg/contact_state_stamped.hpp"
#include "corgi_msgs/msg/imu_stamped.hpp"
#include "corgi_msgs/msg/sim_leg_contact_stamped.hpp"
#include "corgi_msgs/msg/gmo_contact_state_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "tf2_msgs/msg/tf_message.hpp"

#include "corgi_utils/leg_model.hpp"
#include "corgi_utils/robot_params.hpp"
#include "corgi_force_estimation/frame_transform.hpp"
#include "corgi_walk/walk_gait.hpp"

#include "mpc.hpp"
#include "corgi_walk/body_sway.hpp"
#include "corgi_walk/stair_plan.hpp"
#include "stair_reference.hpp"
#include "height_estimator.hpp"
#include "measured_contact.hpp"

namespace {

const double kWheelTheta = 17.0 / 180.0 * M_PI;

struct Gains {
    double kx, ky, kz, bx, by, bz;
};

void set_gains(corgi_msgs::msg::ImpedanceCmd *cmd, const Gains &g) {
    cmd->mx = 0.0; cmd->my = 0.0; cmd->mz = 0.0;
    cmd->kx = g.kx; cmd->ky = g.ky; cmd->kz = g.kz;
    cmd->bx = g.bx; cmd->by = g.by; cmd->bz = g.bz;
}

// WalkGait keeps all legs in one sagittal frame with +x forward. The leg
// model's frame is x back on every leg (CONVENTIONS.md), so beta is mirrored.
Eigen::Vector3d gait_to_motor(double theta, double beta) {
    return Eigen::Vector3d(theta, -beta, 0.0);
}

} // namespace

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = rclcpp::Node::make_shared("corgi_mpc");
    RCLCPP_INFO(node->get_logger(), "Corgi MPC Starts");

    bool sim = false;
    node->get_parameter("use_sim_time", sim);

    // Gait
    const double stand_height = node->declare_parameter<double>("stand_height", 0.25); // hip height above the ground
    const double velocity     = node->declare_parameter<double>("velocity", 0.1);
    const double step_length  = node->declare_parameter<double>("step_length", 0.3);
    const double step_height  = node->declare_parameter<double>("step_height", 0.04);
    const double duration     = node->declare_parameter<double>("duration", 20.0);     // s of walking, ramp-up included
    // Blind stair walking (MIT Cheetah 3, Di Carlo et al. 2018): a raised swing
    // apex instead of terrain knowledge. Default step_height: no change.
    const double swing_height_stair = node->declare_parameter<double>("swing_height_stair", step_height);
    // Known stair ahead along world +x (simulation, state_source:=sim_driver).
    // stair.riser 0 (default) keeps the flat-ground reference.
    StairReference stair;
    stair.first_riser = node->declare_parameter<double>("stair.first_riser", stair.first_riser);
    stair.riser       = node->declare_parameter<double>("stair.riser", stair.riser);
    stair.tread       = node->declare_parameter<double>("stair.tread", stair.tread);
    stair.steps       = node->declare_parameter<int>("stair.steps", stair.steps);
    stair.smooth      = node->declare_parameter<double>("stair.smooth", stair.smooth);
    stair.pitch_gain  = node->declare_parameter<double>("stair.pitch_gain", stair.pitch_gain);
    // Move footholds off the riser edges (WalkGait::edge_safe_foothold). Off by
    // default: with the walk's fixed timing a foothold can only move a few cm
    // before the stance sweep leaves the foot arc.
    const bool stair_edge_footholds = node->declare_parameter<bool>("stair.edge_footholds", false);
    stair.hip_spacing = corgi_robot::wheel_base;
    // Start standing on the stair with the body near this world x, tilted with
    // the stair (the simulator must spawn the robot there); 0: on the floor.
    const double stair_start_x = node->declare_parameter<double>("stair.start_x", 0.0);
    // Play back a gait cycle found offline (optimize_stair_plan) instead of
    // planning with WalkGait. It sets the stair and the start; start_x is where
    // the body (CoM) starts at the earliest. Empty: off.
    const std::string plan_file = node->declare_parameter<std::string>("plan.file", "");
    const bool use_plan = !plan_file.empty();
    StairPlan plan;
    double plan_phase = 0.0;
    StairPlanTracker plan_tracker;
    plan_tracker.gain = node->declare_parameter<double>("plan.track", plan_tracker.gain);
    if (use_plan) {
        plan = load_stair_plan(plan_file);
        stair.riser = plan.riser;
        stair.tread = plan.tread;
        stair.smooth = plan.tread;
        plan_phase = stair_plan_start(plan, stair_start_x - stair.first_riser);
    }
    // Fall detection: past this roll or pitch the walk stops for good (no
    // gait, no MPC forces, zero foot force) and the legs go limp.
    const double max_tilt = node->declare_parameter<double>("fall.max_tilt", 45.0) * M_PI / 180.0;
    // Scales the swing impedance that holds the legs after a fall. With the
    // default 0, force_control holds them with its plain joint PD.
    const double fall_hold_scale = node->declare_parameter<double>("fall.hold_scale", 0.0);
    // Impedance about the gait trajectory, world x / y / z
    Gains stance, swing;
    stance.kx = node->declare_parameter<double>("stance.kx", 2000.0);
    stance.ky = node->declare_parameter<double>("stance.ky", 2000.0);
    stance.kz = node->declare_parameter<double>("stance.kz", 2000.0);
    stance.bx = node->declare_parameter<double>("stance.bx", 200.0);
    stance.by = node->declare_parameter<double>("stance.by", 200.0);
    stance.bz = node->declare_parameter<double>("stance.bz", 200.0);
    swing.kx = node->declare_parameter<double>("swing.kx", 2000.0);
    swing.ky = node->declare_parameter<double>("swing.ky", 2000.0);
    swing.kz = node->declare_parameter<double>("swing.kz", 2000.0);
    swing.bx = node->declare_parameter<double>("swing.bx", 200.0);
    swing.by = node->declare_parameter<double>("swing.by", 200.0);
    swing.bz = node->declare_parameter<double>("swing.bz", 200.0);
    // Gains on all axes while the legs unfold and until the MPC takes over;
    // k 0: the walking gains. Legs in the air need more than soft stance gains.
    const double stand_up_k = node->declare_parameter<double>("stand_up.k", 0.0);
    const double stand_up_b = node->declare_parameter<double>("stand_up.b", 100.0);
    // Body state sources
    const std::string position_topic = node->declare_parameter<std::string>("position_topic", "odometry/legacy/position");
    const std::string velocity_topic = node->declare_parameter<std::string>("velocity_topic", "odometry/legacy/velocity");
    const std::string height_topic   = node->declare_parameter<std::string>("height_topic", "odometry/legacy/z_position_hip");
    const std::string contact_topic  = node->declare_parameter<std::string>("contact_topic", "odometry/legacy/contact");
    const std::string config_path    = node->declare_parameter<std::string>("config_path", "");
    // odom_legacy: the topics above. sim_driver (simulation only): Webots ground
    // truth, /tf odom -> base_link and sim/body/velocity from corgi_sim.
    // esekf: attitude, body rates, velocity and x, y from corgi_odometry (/ekf),
    // height from the standing legs. Nothing from the simulator's truth, unless
    // position_source is sim: x, y and height from the simulator (stairs, until
    // something measures where the stair is).
    const std::string state_source   = node->declare_parameter<std::string>("state_source", "odom_legacy");
    if (state_source != "odom_legacy" && state_source != "sim_driver" && state_source != "esekf") {
        RCLCPP_ERROR(node->get_logger(), "state_source must be odom_legacy, sim_driver or esekf");
        return 1;
    }
    const std::string position_source = node->declare_parameter<std::string>("position_source", "state");
    if (position_source != "state" && !(position_source == "sim" && state_source == "esekf")) {
        RCLCPP_ERROR(node->get_logger(), "position_source must be state, or sim with state_source:=esekf");
        return 1;
    }
    // World x, y and height known: the simulator's.
    const bool true_position = state_source == "sim_driver" || position_source == "sim";
    // Touchdown and lift-off: timing (WalkGait's schedule only, as before) or
    // contact events from sim (sim_contact_topic, the simulator's ground truth).
    // gmo: the schedule with corgi_odometry's measured contact on top, for any
    // gait (measured_contact.hpp).
    const std::string contact_source    = node->declare_parameter<std::string>("contact_source", "timing");
    const std::string sim_contact_topic = node->declare_parameter<std::string>("sim_contact_topic", "sim/leg_contact");
    if (contact_source != "timing" && contact_source != "sim" && contact_source != "gmo") {
        RCLCPP_ERROR(node->get_logger(), "contact_source must be timing, sim or gmo");
        return 1;
    }
    if (contact_source == "sim" && !sim) {
        RCLCPP_ERROR(node->get_logger(), "contact_source:=sim needs use_sim_time:=true");
        return 1;
    }
    const bool contact_events = contact_source == "sim";
    // Contact-event tuning (WalkGait): contact before this swing fraction is
    // ignored (lift-off); foot speed down while searching for late contact.
    const double contact_early_ratio  = node->declare_parameter<double>("contact.early_ratio", 0.5);
    const double contact_search_speed = node->declare_parameter<double>("contact.search_speed", 0.2);
    RCLCPP_INFO(node->get_logger(), "Contact source: %s", contact_source.c_str());

    if (stair.active()) {
        if (!true_position) {
            RCLCPP_ERROR(node->get_logger(), "stair.* needs state_source:=sim_driver or position_source:=sim (the stair is placed in world x)");
            return 1;
        }
        RCLCPP_INFO(node->get_logger(), "Stair reference: %d steps of %.3f m x %.3f m from x = %.2f m, smooth %.2f m, pitch gain %.2f",
                    stair.steps, stair.riser, stair.tread, stair.first_riser, stair.smooth, stair.pitch_gain);
    }

    if (state_source != "odom_legacy" && !sim) {
        RCLCPP_ERROR(node->get_logger(), "state_source:=%s needs use_sim_time:=true", state_source.c_str());
        return 1;
    }

    if (sim) {
        RCLCPP_INFO(node->get_logger(), "Waiting for clock synchronization...");
        while (rclcpp::ok()) {
            rclcpp::spin_some(node);
            if (node->now().seconds() > 0.0) {
                RCLCPP_INFO(node->get_logger(), "Clock synced! Sim Time: %.2f", node->now().seconds());
                break;
            }
            rclcpp::sleep_for(std::chrono::milliseconds(100));
        }
    }

    ModelPredictiveController mpc;
    mpc.load_config(config_path);

    // ---- Communication ----
    bool trigger = false;
    bool imu_received = false;
    bool motor_state_received = false;
    corgi_msgs::msg::MotorStateStamped motor_state;
    corgi_msgs::msg::ImuStamped imu;
    geometry_msgs::msg::Vector3 odom_pos, odom_vel;
    double odom_z = stand_height;
    const bool use_ekf = state_source == "esekf";
    const bool use_sim_state = true_position;
    const bool use_gmo = contact_source == "gmo";
    bool sim_pos_received = false, sim_vel_received = false;
    geometry_msgs::msg::Vector3 sim_pos, sim_vel;

    std::array<corgi_force::LegFrame, 4> leg_frames;
    for (int i = 0; i < 4; ++i) leg_frames[i] = corgi_force::leg_frame(i);

    auto imp_cmd_pub = node->create_publisher<corgi_msgs::msg::ImpedanceCmdStamped>("impedance/command", 10);
    auto contact_pub = node->create_publisher<corgi_msgs::msg::ContactStateStamped>(contact_topic, 10);
    // [x, ground under the body, z_ref, pitch_ref, z, pitch] for logging
    auto body_ref_pub = node->create_publisher<std_msgs::msg::Float64MultiArray>("mpc/body_reference", 10);
    // [x, z] of each leg's current foothold in world x (gait terrain), for logging
    auto foothold_pub = node->create_publisher<std_msgs::msg::Float64MultiArray>("walk/footholds", 10);
    // Measured contact points [x, y, z] per leg (world x, y; z above the start floor), for logging
    auto foot_pub = node->create_publisher<std_msgs::msg::Float64MultiArray>("mpc/foot_positions", 10);
    auto trigger_sub = node->create_subscription<corgi_msgs::msg::TriggerStamped>(
        "trigger", 10, [&](const corgi_msgs::msg::TriggerStamped::SharedPtr msg) { trigger = msg->enable; });
    auto motor_state_sub = node->create_subscription<corgi_msgs::msg::MotorStateStamped>(
        "motor/state", 10, [&](const corgi_msgs::msg::MotorStateStamped::SharedPtr msg) {
            motor_state = *msg;
            motor_state_received = true;
        });
    auto imu_sub = node->create_subscription<corgi_msgs::msg::ImuStamped>(
        "imu", 10, [&](const corgi_msgs::msg::ImuStamped::SharedPtr msg) {
            imu = *msg;
            imu_received = true;
        });
    auto odom_pos_sub = node->create_subscription<geometry_msgs::msg::Vector3>(
        position_topic, 10, [&](const geometry_msgs::msg::Vector3::SharedPtr msg) { odom_pos = *msg; });
    auto odom_vel_sub = node->create_subscription<geometry_msgs::msg::Vector3>(
        velocity_topic, 10, [&](const geometry_msgs::msg::Vector3::SharedPtr msg) { odom_vel = *msg; });
    auto odom_z_sub = node->create_subscription<std_msgs::msg::Float64>(
        height_topic, 10, [&](const std_msgs::msg::Float64::SharedPtr msg) { odom_z = msg->data; });
    rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr sim_tf_sub;
    rclcpp::Subscription<geometry_msgs::msg::Vector3>::SharedPtr sim_vel_sub;
    if (use_sim_state) {
        sim_tf_sub = node->create_subscription<tf2_msgs::msg::TFMessage>(
            "/tf", 10, [&](const tf2_msgs::msg::TFMessage::SharedPtr msg) {
                for (const auto &tf : msg->transforms) {
                    if (tf.child_frame_id != "base_link") continue;
                    sim_pos.x = tf.transform.translation.x;
                    sim_pos.y = tf.transform.translation.y;
                    sim_pos.z = tf.transform.translation.z;
                    sim_pos_received = true;
                }
            });
        sim_vel_sub = node->create_subscription<geometry_msgs::msg::Vector3>(
            "sim/body/velocity", 10, [&](const geometry_msgs::msg::Vector3::SharedPtr msg) {
                sim_vel = *msg;
                sim_vel_received = true;
            });
    }

    // Measured contact per leg for WalkGait's contact events (contact_source sim)
    std::array<bool, 4> leg_contact = {false, false, false, false};
    bool leg_contact_received = false;
    rclcpp::Subscription<corgi_msgs::msg::SimLegContactStamped>::SharedPtr sim_contact_sub;
    if (contact_source == "sim") {
        sim_contact_sub = node->create_subscription<corgi_msgs::msg::SimLegContactStamped>(
            sim_contact_topic, 10, [&](const corgi_msgs::msg::SimLegContactStamped::SharedPtr msg) {
                leg_contact = {msg->module_a.contact, msg->module_b.contact, msg->module_c.contact, msg->module_d.contact};
                leg_contact_received = true;
            });
    }
    nav_msgs::msg::Odometry ekf;
    bool ekf_received = false;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr ekf_sub;
    if (use_ekf) {
        // Queue of 1: spin_some takes one message per 100 Hz step, the oldest
        // one queued. 10 of them made the estimate 19 ms old and the body shake
        // at 11 Hz.
        ekf_sub = node->create_subscription<nav_msgs::msg::Odometry>(
            "/ekf", 1, [&](const nav_msgs::msg::Odometry::SharedPtr msg) {
                ekf = *msg;
                ekf_received = true;
            });
    }
    std::array<bool, 4> gmo_contact = {true, true, true, true};
    bool gmo_received = false;
    rclcpp::Time gmo_time = node->now();
    rclcpp::Subscription<corgi_msgs::msg::GMOContactStateStamped>::SharedPtr gmo_sub;
    if (use_gmo) {
        gmo_sub = node->create_subscription<corgi_msgs::msg::GMOContactStateStamped>(
            "gmo/contact_state", 1, [&](const corgi_msgs::msg::GMOContactStateStamped::SharedPtr msg) {
                gmo_contact = {msg->module_a.contact, msg->module_b.contact, msg->module_c.contact, msg->module_d.contact};
                gmo_received = true;
                gmo_time = node->now();
            });
    }
    // Stance flags the MPC uses, every control step (for logging).
    auto stance_pub = node->create_publisher<corgi_msgs::msg::ContactStateStamped>("mpc/contact", 10);
    // Whether the MPC solved this step (false: the previous forces were held).
    auto solved_pub = node->create_publisher<std_msgs::msg::Bool>("mpc/solved", 10);
    int unsolved_count = 0;
    corgi_msgs::msg::ContactStateStamped stance_msg;

    corgi_msgs::msg::ImpedanceCmdStamped imp_cmd;
    corgi_msgs::msg::ContactStateStamped contact_state;
    std::array<corgi_msgs::msg::ImpedanceCmd *, 4> imp_cmd_modules = {
        &imp_cmd.module_a, &imp_cmd.module_b, &imp_cmd.module_c, &imp_cmd.module_d};
    std::array<corgi_msgs::msg::ContactState *, 4> contact_state_modules = {
        &contact_state.module_a, &contact_state.module_b, &contact_state.module_c, &contact_state.module_d};
    std::array<corgi_msgs::msg::MotorState *, 4> motor_state_modules = {
        &motor_state.module_a, &motor_state.module_b, &motor_state.module_c, &motor_state.module_d};

    rclcpp::Duration period = rclcpp::Duration::from_seconds(mpc.dt);
    rclcpp::Time next_time = node->now();
    auto sleep_one_period = [&]() {
        next_time += period;
        return node->get_clock()->sleep_until(next_time);
    };
    auto publish_cmd = [&]() {
        imp_cmd.header.stamp = node->now();
        imp_cmd_pub->publish(imp_cmd);
    };

    if (use_plan && (contact_events || !true_position)) {
        RCLCPP_ERROR(node->get_logger(), "plan.file needs contact_source timing or gmo, and state_source:=sim_driver or position_source:=sim");
        return 1;
    }

    // ---- Gait ----
    LegModel legmodel(sim);
    WalkGait walk_gait(sim, 0.0, mpc.freq);
    walk_gait.stand_height = stand_height;
    walk_gait.step_height = step_height;
    std::array<double, 8> init_eta = walk_gait.get_init_eta(step_length);
    walk_gait.initialize(init_eta.data(), step_length);
    walk_gait.set_stand_height(stand_height);
    walk_gait.set_step_height(step_height);
    walk_gait.set_swing_height(swing_height_stair);
    walk_gait.early_contact_ratio = contact_early_ratio;
    walk_gait.search_speed = contact_search_speed;
    // Swing commands stay this far off 17 deg, the end of the leg's range; the leg
    // has no mechanical stop there (flat walking
    // stays above 20 deg anyway; a stair can ask for more fold than exists).
    walk_gait.min_swing_theta = node->declare_parameter<double>("swing.min_theta", 20.0) * M_PI / 180.0;
    // Swings are planned to stay above swing.reach_theta: an apex the leg
    // cannot reach (a stair step-up) is lowered instead of folding the leg
    // into its stop. Flat walking stays above 20 deg, so it is unchanged.
    walk_gait.swing_reach_theta = node->declare_parameter<double>("swing.reach_theta", 20.0) * M_PI / 180.0;
    // Spread the joint motion evenly over the swing (0: planned timing).
    walk_gait.swing_even_speed = node->declare_parameter<double>("swing.even_speed", 0.0);
    // Contact on a leg folded below this is an edge hit, not a touchdown.
    walk_gait.contact_min_theta = node->declare_parameter<double>("contact.min_theta", 25.0) * M_PI / 180.0;
    // Contact this far below and short of a step-up's tread hits the riser or
    // the floor before it, not a touchdown. Acts only on swings that step up.
    walk_gait.step_up_margin = node->declare_parameter<double>("contact.step_up_margin", 0.01);
    RCLCPP_INFO(node->get_logger(), "Swing apex %.3f m (step_height %.3f m)", swing_height_stair, step_height);
    walk_gait.set_step_length(step_length);
    walk_gait.set_velocity(0.0);
    if (stair.active()) {
        // Footholds on the treads (clear of the riser edges), hips riding the
        // smoothed stair, swing apex raised by each step up.
        std::vector<WalkGait::Riser> risers;
        if (stair_edge_footholds)
            for (int k = 0; k < stair.steps; ++k) risers.push_back({stair.first_riser + k * stair.tread, stair.riser});
        walk_gait.set_terrain([&stair](double x) { return stair.terrain(x); },
                              [&stair](double x) { return stair.smoothed(x); }, risers);
    }
    // Shift the body over the feet that stay down before a leg lifts (0: off, the
    // body goes straight ahead). The legs carry the shift as well as the MPC
    // reference: their pose springs would otherwise hold the body back.
    BodySway sway;
    sway.margin = node->declare_parameter<double>("sway.margin", 0.0);
    sway.limit = node->declare_parameter<double>("sway.limit", sway.limit);
    // Phase hold on a stair: without it the body covers less than a tread per
    // cycle, the footholds drift across the treads and some leg is stretched to
    // its limit. Stance rate change per metre of lag, 0: off.
    const double phase_gain = node->declare_parameter<double>("stair.phase_gain", 0.0);
    // Largest theta commanded while walking (deg), 0: off. There is no mechanical stop.
    const double max_theta_cmd = node->declare_parameter<double>("max_theta", 0.0) * M_PI / 180.0;
    double planned_travel = 0.0, travel_start = 0.0;
    SwayTracker lateral;
    lateral.gain = node->declare_parameter<double>("sway.track", 0.0);
    double body_shift_y = 0.0, body_line_y = 0.0; // measured in the last control step
    BodySway::Shift shift;
    std::array<std::array<double, 2>, 4> leg_shift{}; // the part of it each leg pose carries
    const double foot_y = corgi_robot::abad_track / 2.0 + corgi_robot::abad_axis_to_wheel_plane;
    const std::array<double, 4> leg_side = {1.0, -1.0, -1.0, 1.0}; // left +1, right -1
    // Leg pose (motor convention, level frame) with the hip moved by dx forward, dy left.
    auto move_hip = [&](const Eigen::Vector3d &pose, int leg, double dx, double dy) {
        const auto q = move_hip_over_foot(legmodel, {pose.x(), -pose.y(), pose.z()}, dx, leg_side[leg] * dy,
                                          legmodel.min_theta, legmodel.max_theta);
        return Eigen::Vector3d(q[0], -q[1], q[2]);
    };
    double gait_pitch = 0.0; // body pitch the leg poses are turned by (0 on flat ground)
    const StairPlanKinematics plan_kin(legmodel);
    std::array<double, 2> plan_shortfall{}, plan_offset{};  // measured in the last control step
    double plan_track_y = 0.0;                               // world y of the plan's y = 0
    // Gait eta (level frame) and gamma of the plan at its present phase.
    std::array<double, 4> plan_gamma{};
    if (use_plan) {
        const auto body = plan.body(plan_phase);
        gait_pitch = -body.tilt;
        for (int i = 0; i < 4; ++i) {
            const auto q = stair_plan_pose(plan, plan_kin, i, plan_phase);
            init_eta[2 * i] = q.theta;
            const double beta = q.beta + gait_pitch;
            init_eta[2 * i + 1] = (i == 1 || i == 2) ? beta : -beta;
            plan_gamma[i] = q.gamma;
        }
        const double up = mpc.com_offset.z();
        RCLCPP_INFO(node->get_logger(), "Plan %s: start phase %.4f, spawn body at x %.4f z %.4f pitch %.2f deg", plan_file.c_str(), plan_phase,
                    stair.first_riser + body.p[0] + up * std::sin(body.tilt), body.p[2] - up * std::cos(body.tilt), gait_pitch * 180.0 / M_PI);
    } else if (stair.active() && stair_start_x > 0.0) {
        // Walk the gait (not the robot) up to start_x, to the next moment all
        // four feet are down: that pose is where the robot starts from.
        walk_gait.set_velocity(velocity);
        std::array<std::array<double, 4>, 2> eta;
        bool swinging = true, was_swinging = false;
        do {
            was_swinging = swinging;
            eta = walk_gait.step();
            const auto swing_phase = walk_gait.get_swing_phase();
            swinging = swing_phase[0] || swing_phase[1] || swing_phase[2] || swing_phase[3];
        } while (rclcpp::ok() && !(walk_gait.body_x() >= stair_start_x && was_swinging && !swinging));
        walk_gait.set_velocity(0.0);
        gait_pitch = stair.pitch(walk_gait.body_x());
        for (int i = 0; i < 4; ++i) {
            init_eta[2 * i] = eta[0][i];
            const double beta = eta[1][i] + gait_pitch;
            init_eta[2 * i + 1] = (i == 1 || i == 2) ? beta : -beta;
        }
        const auto feet = walk_gait.get_footholds();
        RCLCPP_INFO(node->get_logger(), "Stair start: mid-hip x %.4f, ground %.4f m, pitch %.2f deg, feet x/z A %.3f/%.2f B %.3f/%.2f C %.3f/%.2f D %.3f/%.2f",
                    walk_gait.body_x(), stair.ground(walk_gait.body_x()), gait_pitch * 180.0 / M_PI,
                    feet[0][0], feet[0][1], feet[1][0], feet[1][1], feet[2][0], feet[2][1], feet[3][0], feet[3][1]);
    }

    // Standing pose in motor coordinates (init_eta stores beta negated for A and D)
    std::array<Eigen::Vector3d, 4> stand_pose;
    for (int i = 0; i < 4; ++i) {
        double gait_beta = (i == 1 || i == 2) ? init_eta[2 * i + 1] : -init_eta[2 * i + 1];
        stand_pose[i] = gait_to_motor(init_eta[2 * i], gait_beta);
        stand_pose[i].z() += plan_gamma[i];
    }

    // ---- Stand up from wheel mode ----
    // With all swing gains 0, swing legs use force_control's joint position
    // control, which ignores the foot force: stand up on the stance gains then.
    const bool swing_position_control = swing.kx == 0.0 && swing.ky == 0.0 && swing.kz == 0.0
                                        && swing.bx == 0.0 && swing.by == 0.0 && swing.bz == 0.0;
    Gains stand_up = swing_position_control ? stance : swing;
    if (stand_up_k > 0.0) stand_up = {stand_up_k, stand_up_k, stand_up_k, stand_up_b, stand_up_b, stand_up_b};
    const double weight_per_leg = mpc.m * mpc.gravity / 4.0;
    for (int i = 0; i < 4; ++i) {
        Eigen::Vector3d wheel_pose = Eigen::Vector3d(kWheelTheta, 0.0, 0.0);
        imp_cmd_modules[i]->theta = wheel_pose.x();
        imp_cmd_modules[i]->beta = wheel_pose.y();
        imp_cmd_modules[i]->gamma = wheel_pose.z();
        // The command is the force the foot applies to the ground.
        imp_cmd_modules[i]->fx = 0.0;
        imp_cmd_modules[i]->fy = 0.0;
        imp_cmd_modules[i]->fz = -weight_per_leg;
        set_gains(imp_cmd_modules[i], stand_up);
    }

    if (!sim) {
        RCLCPP_INFO(node->get_logger(), "Wait For Force Control Node ...");
        for (int i = 0; i < 3 * mpc.freq && rclcpp::ok(); i++) sleep_one_period();
    }

    RCLCPP_INFO(node->get_logger(), "Transform Starts");
    const int transform_steps = 3 * mpc.freq;
    std::array<Eigen::Vector3d, 4> start_pose;
    for (int i = 0; i < 4; ++i) {
        start_pose[i] << imp_cmd_modules[i]->theta, imp_cmd_modules[i]->beta, imp_cmd_modules[i]->gamma;
    }
    for (int k = 1; k <= transform_steps && rclcpp::ok(); k++) {
        double ratio = static_cast<double>(k) / transform_steps;
        for (int i = 0; i < 4; ++i) {
            Eigen::Vector3d pose = start_pose[i] + ratio * (stand_pose[i] - start_pose[i]);
            imp_cmd_modules[i]->theta = pose.x();
            imp_cmd_modules[i]->beta = pose.y();
            imp_cmd_modules[i]->gamma = pose.z();
        }
        publish_cmd();
        sleep_one_period();
    }
    RCLCPP_INFO(node->get_logger(), "Transform Finished");

    for (int k = 0; k < 2 * mpc.freq && rclcpp::ok(); k++) {
        rclcpp::spin_some(node);
        publish_cmd();
        sleep_one_period();
    }

    // ---- Wait for the trigger ----
    RCLCPP_INFO(node->get_logger(), "Waiting for trigger ...");
    while (rclcpp::ok() && !trigger) {
        rclcpp::spin_some(node);
        publish_cmd();
        sleep_one_period();
    }

    RCLCPP_INFO(node->get_logger(), "Wait For Odometry Node Initializing ...");
    for (auto &state : contact_state_modules) state->contact = true;
    for (int k = 0; k < (sim ? 1 : 3) * mpc.freq && rclcpp::ok(); k++) {
        rclcpp::spin_some(node);
        contact_state.header.stamp = node->now();
        contact_pub->publish(contact_state);
        publish_cmd();
        sleep_one_period();
    }

    // Age of the estimate (s). When messages get lost or queue up the estimator
    // falls behind; walking on that made the robot fall in Isaac Sim.
    auto estimate_age = [&]() {
        const auto type = node->get_clock()->get_clock_type();
        double age = 0.0;
        if (use_ekf) age = std::max(age, ekf_received ? (node->now() - rclcpp::Time(ekf.header.stamp, type)).seconds() : 1e3);
        if (use_gmo) age = std::max(age, gmo_received ? (node->now() - gmo_time).seconds() : 1e3);
        return age;
    };
    if (estimate_age() > 0.05) {
        // Better to keep standing than to walk on missing or old measurements.
        RCLCPP_ERROR(node->get_logger(), "corgi_odometry's state is missing or %.0f ms old after the trigger: not walking", 1e3 * estimate_age());
        return 1;
    }

    for (auto &cmd : imp_cmd_modules) set_gains(cmd, stance);

    // ---- MPC loop ----
    RCLCPP_INFO(node->get_logger(), "MPC Controller Starts ...");
    int target_loop = static_cast<int>(duration * mpc.freq);
    const int ramp_loop = mpc.freq; // 1 s
    std::array<bool, 4> in_stance = {true, true, true, true};
    std::array<bool, 4> loaded = in_stance;  // legs the MPC may use; differs from in_stance only with contact_source gmo
    MeasuredContact measured_contact;
    HeightEstimator height;
    // The estimator starts at yaw 0. force_control turns the forces into the
    // legs with the IMU's heading, so the estimate is turned to that.
    Eigen::Matrix3d world_from_ekf = Eigen::Matrix3d::Identity();
    if (use_ekf && imu_received) {
        Eigen::Matrix3d a, b;
        const auto &o = ekf.pose.pose.orientation;
        if (corgi_force::body_rotation(Eigen::Quaterniond(imu.orientation.w, imu.orientation.x, imu.orientation.y, imu.orientation.z), a) &&
            corgi_force::body_rotation(Eigen::Quaterniond(o.w, o.x, o.y, o.z), b)) {
            const double turn = std::atan2(a(1, 0), a(0, 0)) - std::atan2(b(1, 0), b(0, 0));
            world_from_ekf = Eigen::AngleAxisd(turn, Eigen::Vector3d::UnitZ()).toRotationMatrix();
            RCLCPP_INFO(node->get_logger(), "/ekf heading turned by %.1f deg to the IMU's heading", turn * 180.0 / M_PI);
        }
    }
    double target_vel = 0.0;
    double gait_offset = 0.0; // world x of the gait's x = 0
    bool reference_set = false;
    bool ground_located = false;
    // Measured contact points {world x, height above the start floor} from the
    // last control step, for the gait's step-up contact check.
    std::array<std::array<double, 2>, 4> measured_feet{};
    bool measured_feet_valid = false;
    double ground_z = 0.0;
    double yaw_ref = 0.0;
    Eigen::Vector2d pos_ref = Eigen::Vector2d::Zero();
    Eigen::Vector2d heading(1.0, 0.0);

    // Stopping: WalkGait advances the swing with the distance walked, so
    // slowing down keeps a leg in the air longer and at zero speed freezes it
    // there. After the walking time the robot keeps cruise speed until all
    // four feet are down (or settle_timeout passes), then stands.
    const int settle_timeout = 3 * mpc.freq;
    bool standing = false;
    bool fallen = false;

    int loop_count = 0;
    while (rclcpp::ok()) {
        rclcpp::spin_some(node);

        if (standing || fallen) {
            // Keep publishing the hold command set when the walk ended:
            // standing, the last stance pose with an even share of the
            // weight; fallen, the measured pose with zero force.
            publish_cmd();
            if (!sleep_one_period()) break;
            continue;
        }

        if (loop_count < target_loop && estimate_age() > 0.1) {
            RCLCPP_ERROR(node->get_logger(), "corgi_odometry's state is %.0f ms old: ending the walk", 1e3 * estimate_age());
            target_loop = loop_count;
        }

        // Velocity profile: ramp up, then cruise until the stop.
        if (loop_count < ramp_loop) {
            target_vel += velocity / ramp_loop;
        }
        walk_gait.set_velocity(target_vel);

        // Leg trajectory and stance / swing switching. With contact events
        // the gait gets the measured contact first: early contact ends a swing
        // at once, a leg still in the air at its planned touchdown keeps
        // extending and is loaded only once it touches.
        if (contact_events) {
            if (!leg_contact_received) {
                RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), 1000,
                                     "No contact on %s yet: touchdown by timing", sim_contact_topic.c_str());
            } else if (motor_state_received) {
                // Measured pose in the gait's convention (gait_to_motor's inverse:
                // motor beta = -gait beta), so a stance that starts at contact
                // starts where the foot is.
                std::array<std::array<double, 4>, 2> measured_eta;
                for (int i = 0; i < 4; ++i) {
                    measured_eta[0][i] = motor_state_modules[i]->theta;
                    measured_eta[1][i] = -motor_state_modules[i]->beta - gait_pitch;
                    if (sway.margin > 0.0) {
                        // The gait plans without the body shift: take it out.
                        const Eigen::Vector3d q = move_hip({measured_eta[0][i], -measured_eta[1][i], motor_state_modules[i]->gamma},
                                                           i, -leg_shift[i][0], -leg_shift[i][1]);
                        measured_eta[0][i] = q.x();
                        measured_eta[1][i] = -q.y();
                    }
                }
                walk_gait.set_contact(leg_contact, measured_eta);
                if (measured_feet_valid) walk_gait.set_measured_feet(measured_feet);
            } else {
                walk_gait.set_contact(leg_contact);
            }
        }
        const int apex_lowered_before = walk_gait.apex_lowered;
        const int rejected_before = walk_gait.short_contacts_rejected;
        std::array<std::array<double, 4>, 2> eta;
        if (use_plan) {
            plan_phase += target_vel / plan.tread * mpc.dt;
            plan_tracker.step(plan_shortfall, plan_offset, mpc.dt);
            for (int i = 0; i < 4; ++i) {
                const auto d = plan_tracker.leg(i, plan.leg(i, plan_phase).swinging, mpc.dt);
                const auto q = stair_plan_pose(plan, plan_kin, i, plan_phase, d[0], d[1]);
                eta[0][i] = std::clamp(q.theta, legmodel.min_theta, legmodel.max_theta);
                eta[1][i] = q.beta;
                plan_gamma[i] = q.gamma;
            }
            gait_pitch = -plan.body(plan_phase).tilt;
        } else {
            eta = walk_gait.step();
        }
        if (walk_gait.apex_lowered != apex_lowered_before) {
            const int leg = walk_gait.last_lowered_leg;
            RCLCPP_INFO(node->get_logger(), "Swing apex of leg %c lowered to %.3f m to stay above %.0f deg (%d so far)",
                        'A' + leg, walk_gait.planned_apex[leg], walk_gait.swing_reach_theta * 180.0 / M_PI, walk_gait.apex_lowered);
        }
        if (walk_gait.short_contacts_rejected != rejected_before) {
            RCLCPP_INFO(node->get_logger(), "Contact of leg %c short of its step up: not a touchdown (%d so far)",
                        'A' + walk_gait.last_rejected_leg, walk_gait.short_contacts_rejected);
        }
        std::array<int, 4> stance_flags = walk_gait.get_stance();
        if (use_plan) for (int i = 0; i < 4; ++i) stance_flags[i] = plan.leg(i, plan_phase).swinging ? 0 : 1;
        if (sway.margin > 0.0 && target_vel > 1e-3) {
            BodySway::Gait plan;
            const double world_x = walk_gait.body_x() + gait_offset;
            const auto footholds = walk_gait.get_footholds();
            plan.body_x = world_x;
            plan.velocity = target_vel;
            plan.step_length = step_length;
            plan.swing_time = walk_gait.get_swing_time();
            plan.duty = walk_gait.get_duty();
            plan.swinging = walk_gait.get_swing_phase();
            for (int i = 0; i < 4; ++i) {
                legmodel.contact_map_3d(eta[0][i], eta[1][i], 0.0);
                plan.contact_x[i] = world_x + (i < 2 ? 0.5 : -0.5) * corgi_robot::wheel_base + legmodel.contact_p[0];
                plan.foothold_x[i] = footholds[i][0];
                plan.foot_y[i] = leg_side[i] * foot_y;
            }
            plan.roll = walk_gait.stance_roll();
            shift = sway.step(plan, stand_height, mpc.dt);
            if (lateral.gain > 0.0) lateral.step(shift.position[1], body_shift_y, body_line_y, mpc.dt);
        }
        for (int i = 0; i < 4; ++i) {
            // The gait plans in a level frame; the leg pose is relative to the body.
            Eigen::Vector3d pose = gait_to_motor(eta[0][i], eta[1][i]);
            if (use_plan) pose.z() += plan_gamma[i];
            if (sway.margin > 0.0) {
                const double phase = (walk_gait.get_duty()[i] - 1.0) / walk_gait.get_swing_time() + 1.0;
                const double share = sway.leg_share(i, walk_gait.get_swing_phase()[i] == 1, phase, mpc.dt);
                double shift_y = shift.position[1];
                if (lateral.gain > 0.0 && target_vel > 1e-3) shift_y = lateral.leg(i, stance_flags[i] == 0, mpc.dt);
                leg_shift[i] = {share * shift.position[0], share * shift_y};
                pose = move_hip(pose, i, leg_shift[i][0], leg_shift[i][1]);
                if (stance_flags[i] == 0) pose.x() = std::max(pose.x(), walk_gait.min_swing_theta);
            }
            if (max_theta_cmd > 0.0) pose.x() = std::min(pose.x(), max_theta_cmd); // NaN stays NaN: caught below
            pose.y() -= gait_pitch;
            if (!pose.allFinite()) {
                // Never command NaN: it takes the simulator (or the motors) down.
                RCLCPP_ERROR_THROTTLE(node->get_logger(), *node->get_clock(), 1000, "No valid pose for leg %c, holding the last one", 'A' + i);
                pose << imp_cmd_modules[i]->theta, imp_cmd_modules[i]->beta, imp_cmd_modules[i]->gamma;
            }
            imp_cmd_modules[i]->theta = pose.x();
            imp_cmd_modules[i]->beta = pose.y();
            imp_cmd_modules[i]->gamma = pose.z();
            bool stance_now = stance_flags[i] == 1;
            loaded[i] = stance_now;
            if (use_gmo) {
                const auto leg = measured_contact.step(i, stance_now, gmo_contact[i]);
                stance_now = leg.stance;
                loaded[i] = leg.loaded;
            }
            if (!stance_now && in_stance[i]) {
                in_stance[i] = false;
                set_gains(imp_cmd_modules[i], swing);
            } else if (stance_now && !in_stance[i]) {
                in_stance[i] = true;
                set_gains(imp_cmd_modules[i], stance);
            }
        }
        stance_msg.header.stamp = node->now();
        stance_msg.module_a.contact = loaded[0];
        stance_msg.module_b.contact = loaded[1];
        stance_msg.module_c.contact = loaded[2];
        stance_msg.module_d.contact = loaded[3];
        stance_pub->publish(stance_msg);

        // Body state in the world frame
        Eigen::Matrix3d world_from_body = Eigen::Matrix3d::Identity();
        Eigen::Vector3d ang_vel_body = Eigen::Vector3d::Zero();
        if (use_ekf) {
            const auto &o = ekf.pose.pose.orientation;
            const auto &w = ekf.twist.twist.angular;
            if (!corgi_force::body_rotation(Eigen::Quaterniond(o.w, o.x, o.y, o.z), world_from_body)) world_from_body.setIdentity();
            world_from_body = world_from_ekf * world_from_body;
            ang_vel_body << w.x, w.y, w.z;
        } else if (imu_received) {
            Eigen::Quaterniond q(imu.orientation.w, imu.orientation.x, imu.orientation.y, imu.orientation.z);
            if (!corgi_force::body_rotation(q, world_from_body)) world_from_body.setIdentity();
            ang_vel_body << imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z;
        }
        double roll = std::atan2(world_from_body(2, 1), world_from_body(2, 2));
        double pitch = -std::asin(std::max(-1.0, std::min(1.0, world_from_body(2, 0))));
        double yaw = std::atan2(world_from_body(1, 0), world_from_body(0, 0));
        Eigen::Vector3d ang_vel = world_from_body * ang_vel_body;

        if (std::abs(roll) > max_tilt || std::abs(pitch) > max_tilt) {
            // Fallen: stop the gait and the MPC, zero the foot forces and set
            // the legs to their measured pose with the (scaled) swing gains.
            RCLCPP_ERROR(node->get_logger(), "Fall detected (roll %.1f deg, pitch %.1f deg, limit %.1f): walk stopped, leg gains x%.2f",
                         roll * 180.0 / M_PI, pitch * 180.0 / M_PI, max_tilt * 180.0 / M_PI, fall_hold_scale);
            for (int i = 0; i < 4; ++i) {
                if (motor_state_received) {
                    imp_cmd_modules[i]->theta = motor_state_modules[i]->theta;
                    imp_cmd_modules[i]->beta = motor_state_modules[i]->beta;
                    imp_cmd_modules[i]->gamma = motor_state_modules[i]->gamma;
                }
                imp_cmd_modules[i]->fx = 0.0;
                imp_cmd_modules[i]->fy = 0.0;
                imp_cmd_modules[i]->fz = 0.0;
                Gains hold = swing;
                hold.kx *= fall_hold_scale; hold.ky *= fall_hold_scale; hold.kz *= fall_hold_scale;
                hold.bx *= fall_hold_scale; hold.by *= fall_hold_scale; hold.bz *= fall_hold_scale;
                set_gains(imp_cmd_modules[i], hold);
            }
            fallen = true;
            publish_cmd();
            if (!sleep_one_period()) break;
            continue;
        }

        // Foot positions relative to the CoM, from the measured joint angles
        std::array<Eigen::Vector3d, 4> r;
        for (int i = 0; i < 4; ++i) {
            const corgi_force::LegFrame &frame = leg_frames[i];
            Eigen::Vector3d model(eta[0][i], -eta[1][i], 0.0);
            if (motor_state_received) {
                model = Eigen::Vector3d(motor_state_modules[i]->theta, motor_state_modules[i]->beta, motor_state_modules[i]->gamma);
            }
            Eigen::Matrix3d world_from_leg = world_from_body * frame.body_from_leg;
            Eigen::Vector3d normal = world_from_leg.transpose() * Eigen::Vector3d::UnitZ();
            legmodel.contact_map_3d(model.x(), model.y(), model.z(),
                                    std::array<double, 3>{normal.x(), normal.y(), normal.z()});
            std::array<double, 3> hip = corgi_robot::abad_origin(i);
            Eigen::Vector3d foot_body = Eigen::Vector3d(hip[0], hip[1], hip[2])
                                        + frame.body_from_leg * Eigen::Map<Eigen::Vector3d>(legmodel.contact_p_3d.data());
            r[i] = world_from_body * (foot_body - mpc.com_offset);
        }

        // Body position and velocity (world frame). The MPC height is the CoM
        // height above the ground.
        Eigen::Vector3d pos(odom_pos.x, odom_pos.y, odom_z);
        Eigen::Vector3d vel(odom_vel.x, odom_vel.y, odom_vel.z);
        if (use_sim_state) {
            if (sim_pos_received && sim_vel_received) {
                const double com_z = sim_pos.z + (world_from_body * mpc.com_offset).z();
                if (!ground_located) {
                    // The Webots floor is not at z = 0: locate it once, from the
                    // leg kinematics while all four feet are down.
                    // On a stair each foot is terrain(x) above that floor.
                    double foot_z = 0.0;
                    for (const auto &ri : r) foot_z += (ri.z() - stair.terrain(sim_pos.x + ri.x())) / 4.0;
                    ground_z = com_z + foot_z;
                    ground_located = true;
                }
                pos << sim_pos.x, sim_pos.y, com_z - ground_z;
                vel << sim_vel.x, sim_vel.y, sim_vel.z;
            } else {
                RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), 1000,
                    "state_source=sim_driver: no /tf base_link or sim/body/velocity yet, using legacy odometry");
            }
        }

        if (use_ekf) {
            const auto &p = ekf.pose.pose.position;
            const auto &v = ekf.twist.twist.linear;  // body frame
            vel = world_from_body * Eigen::Vector3d(v.x, v.y, v.z);
            if (!true_position) {
                pos = world_from_ekf * Eigen::Vector3d(p.x, p.y, 0.0);
                pos.z() = height.step({r[0].z(), r[1].z(), r[2].z(), r[3].z()}, loaded, vel.z(), mpc.dt);
            }
        }

        if (!reference_set) {
            // Walk along the heading the robot has when the controller starts.
            yaw_ref = yaw;
            heading << std::cos(yaw), std::sin(yaw);
            pos_ref << pos.x(), pos.y();
            travel_start = pos.x();
            reference_set = true;
        }
        pos_ref += target_vel * mpc.dt * heading;
        if (lateral.gain > 0.0) {
            // CoM offset from the stance feet, and those feet from their tracks.
            const Eigen::Vector2d left(-heading.y(), heading.x());
            double body = 0.0, track = 0.0;
            int down = 0;
            for (int i = 0; i < 4; ++i) {
                if (!in_stance[i]) continue;
                const double foot = left.dot(r[i].head<2>()) - leg_side[i] * foot_y;
                body -= foot;
                track += left.dot(pos.head<2>() - pos_ref) + foot;
                ++down;
            }
            if (down > 0) {
                body_shift_y = body / down;
                body_line_y = body_shift_y + track / down;
            }
        }

        Eigen::VectorXd x(mpc.n_x);
        x << roll, pitch, yaw,
             pos,
             ang_vel,
             vel,
             -mpc.gravity;
        // Keep the yaw error continuous across +-pi.
        x(2) = yaw_ref + std::remainder(yaw - yaw_ref, 2.0 * M_PI);

        // Height and pitch follow the stair under the body (flat: stand_height,
        // level). Sampled where the body will be along the horizon, from its
        // measured x, so the reference does not climb ahead of the robot.
        Eigen::VectorXd x_ref((mpc.N - 1) * mpc.n_x);
        for (int k = 0; k < mpc.N - 1; ++k) {
            Eigen::Vector2d pos_k = pos_ref + (k + 1) * mpc.dt * target_vel * heading;
            const double s_k = pos.x() + (k + 1) * mpc.dt * target_vel * heading.x();
            const double vx_k = target_vel * heading.x();
            // Body shift over the horizon (its position is not weighted by default,
            // its velocity is).
            const double t_k = (k + 1) * mpc.dt;
            const Eigen::Vector2d left(-heading.y(), heading.x());
            const Eigen::Vector2d shift_vel = (shift.velocity[0] + shift.acceleration[0] * t_k) * heading
                                              + (shift.velocity[1] + shift.acceleration[1] * t_k) * left;
            pos_k += shift.position[0] * heading + shift.position[1] * left + t_k * shift_vel;
            x_ref.segment(k * mpc.n_x, mpc.n_x) << 0.0, stair.pitch(s_k), yaw_ref,
                                                   pos_k.x(), pos_k.y(), stand_height + stair.ground(s_k),
                                                   0.0, stair.pitch_slope(s_k) * vx_k, 0.0,
                                                   target_vel * heading.x() + shift_vel.x(), target_vel * heading.y() + shift_vel.y(),
                                                   stair.ground_slope(s_k) * vx_k,
                                                   -mpc.gravity;
        }
        if (use_plan) {
            const double rate = target_vel / plan.tread * plan.period;  // plan time per real time
            for (int k = 0; k < mpc.N - 1; ++k) {
                const auto b = plan.body(plan_phase + (k + 1) * mpc.dt * target_vel / plan.tread);
                x_ref.segment(k * mpc.n_x, mpc.n_x) << 0.0, -b.tilt, yaw_ref,
                                                       stair.first_riser + b.p[0], plan_track_y + b.p[1], b.p[2],
                                                       0.0, -rate * b.tilt_rate, 0.0,
                                                       rate * b.vel[0], rate * b.vel[1], rate * b.vel[2],
                                                       -mpc.gravity;
            }
            // CoM and standing feet against the plan (the stair runs along world x).
            const auto b = plan.body(plan_phase);
            const Eigen::Vector3d com = Eigen::Vector3d(pos.x(), pos.y(), 0.0) + world_from_body * mpc.com_offset;
            if (loop_count == 0) plan_track_y = com.y() - b.p[1];
            plan_offset = {com.x() - stair.first_riser - b.p[0], com.y() - plan_track_y - b.p[1]};
            std::array<double, 2> feet{};
            int down = 0;
            for (int i = 0; i < 4; ++i) {
                if (!loaded[i] || stance_flags[i] == 0) continue;  // an early touchdown is not at its planned foothold yet
                const auto q = stair_plan_pose(plan, plan_kin, i, plan_phase);
                feet[0] += com.x() + r[i].x() - stair.first_riser - q.centre_x;
                feet[1] += com.y() + r[i].y() - plan_track_y - StairPlan::side(i) * StairPlan::foot_y;
                ++down;
            }
            for (int a = 0; a < 2 && down > 0; ++a) plan_shortfall[a] = feet[a] / down - plan_offset[a];
            shift.position = {plan_offset[0] + plan_shortfall[0], b.p[1]};
        }
        // The robot does not track the gait's hip x exactly (it lags on flat
        // ground by about 10 %): keep the gait's terrain lookups on the
        // measured body x.
        if (stair.active() && !use_plan) {
            gait_offset = pos.x() - shift.position[0] - walk_gait.body_x();
            walk_gait.set_world_offset(gait_offset);
            gait_pitch = stair.pitch(pos.x());
            planned_travel += target_vel * mpc.dt;
            if (phase_gain > 0.0) {
                const double lag = planned_travel - (pos.x() - shift.position[0] - travel_start);
                walk_gait.set_stance_rate(std::clamp(1.0 + phase_gain * lag, 0.5, 1.6));
            }
        }
        {
            std_msgs::msg::Float64MultiArray foot_msg;
            for (const auto &f : walk_gait.get_footholds()) { foot_msg.data.push_back(f[0]); foot_msg.data.push_back(f[1]); }
            foothold_pub->publish(foot_msg);
        }
        {
            std_msgs::msg::Float64MultiArray ref_msg;
            ref_msg.data = {pos.x(), stair.ground(pos.x()), x_ref(5), x_ref(1), pos.z(), pitch,
                            shift.position[0], shift.position[1], sway.zmp_now()[0], sway.zmp_now()[1]};
            body_ref_pub->publish(ref_msg);
        }
        {
            std_msgs::msg::Float64MultiArray foot_msg;
            for (const auto &ri : r)
                for (int k = 0; k < 3; ++k) foot_msg.data.push_back(pos(k) + ri(k));
            foot_pub->publish(foot_msg);
            if (use_sim_state && ground_located) {
                for (int i = 0; i < 4; ++i) measured_feet[i] = {pos.x() + r[i].x(), pos.z() + r[i].z()};
                measured_feet_valid = true;
            }
        }

        mpc.update_model(yaw, r);
        Eigen::VectorXd force = mpc.step(x, x_ref, loaded);
        {
            std_msgs::msg::Bool solved_msg;
            solved_msg.data = mpc.solved;
            solved_pub->publish(solved_msg);
        }
        if (!mpc.solved) {
            ++unsolved_count;
            RCLCPP_DEBUG(node->get_logger(), "MPC not solved (%d so far), stance %d%d%d%d", unsolved_count,
                         in_stance[0], in_stance[1], in_stance[2], in_stance[3]);
            RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), 1000, "MPC did not converge (OSQP status %d), holding the previous forces", mpc.last_status);
        }

        // The MPC gives the ground reaction on the robot; the command is the
        // opposite force, applied by the foot to the ground.
        for (int i = 0; i < 4; ++i) {
            imp_cmd_modules[i]->fx = -force(3 * i);
            imp_cmd_modules[i]->fy = -force(3 * i + 1);
            imp_cmd_modules[i]->fz = -force(3 * i + 2);
        }
        publish_cmd();

        RCLCPP_INFO_THROTTLE(node->get_logger(), *node->get_clock(), 1000,
            "v_ref %.2f | pos [%.3f %.3f %.3f] vel [%.3f %.3f %.3f] rpy(deg) [%.1f %.1f %.1f] | fz [%.0f %.0f %.0f %.0f] fy [%.0f %.0f %.0f %.0f]",
            target_vel, x(3), x(4), x(5), x(9), x(10), x(11),
            roll * 180.0 / M_PI, pitch * 180.0 / M_PI, yaw * 180.0 / M_PI,
            force(2), force(5), force(8), force(11), force(1), force(4), force(7), force(10));

        loop_count++;
        if (loop_count >= target_loop) {
            const bool all_stance = in_stance[0] && in_stance[1] && in_stance[2] && in_stance[3];
            if (all_stance || loop_count >= target_loop + settle_timeout) {
                if (!all_stance) {
                    RCLCPP_WARN(node->get_logger(), "Not all feet down %d cycles after the walk, stopping anyway", settle_timeout);
                }
                for (auto &cmd : imp_cmd_modules) {
                    set_gains(cmd, stance);
                    cmd->fx = 0.0;
                    cmd->fy = 0.0;
                    cmd->fz = -weight_per_leg;
                }
                standing = true;
                RCLCPP_INFO(node->get_logger(), "Finished");
            }
        }

        if (!sleep_one_period()) {
            RCLCPP_WARN(node->get_logger(), "Sleep until failed!");
            break;
        }
    }

    rclcpp::shutdown();
    return 0;
}
