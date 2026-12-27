#ifndef WALKGAIT_HPP
#define WALKGAIT_HPP

#include <iostream>
#include <cmath>
#include <stdexcept>
#include <vector>
#include <chrono>
#include <array>
#include <string>
#include <functional>
#include "corgi_utils/leg_model.hpp"
#include "corgi_utils/bezier.hpp"
#include "corgi_utils/swing_planner.hpp"
#include "corgi_utils/robot_params.hpp"

// Walk gait for the ABAD Corgi. The gait is planned in the sagittal plane with
// the ABAD joints held at gamma = 0, and the leg touches the ground on its foot
// arc (centre O_r, radius LegModel::foot_radius), which rolls during stance.
//
// stand_height is the height of the hip (ABAD axis) above the ground.
// step_length is the hip travel per gait cycle.
// theta/beta use the same convention as before: all legs share one sagittal
// frame with +x forward, so module A and D need their beta negated when sent
// to the motors.
class WalkGait {
    public:
        // BL: front to hind hip distance, BW: left to right wheel plane distance.
        WalkGait(bool sim=true, double CoM_bias=0.0, int rate=1000,
                 double BL=corgi_robot::wheel_base,
                 double BW=corgi_robot::abad_track + 2.0 * corgi_robot::abad_axis_to_wheel_plane,
                 double BH=corgi_robot::chassis_height);

        void initialize(double init_eta[8], double step_length_=0.3);
        std::array<std::array<double, 4>, 2> step();
        void set_velocity(double new_value);
        void set_stand_height(double new_value);
        void set_step_length(double new_value);
        void set_step_height(double new_value);
        // Swing apex above lift-off (m), in place of step_height in the swing
        // only; 0 (default) uses step_height. Terrain step-ups still add to it.
        // A blind stair walk raises it instead of knowing the stair.
        void set_swing_height(double new_value);
        void set_curvature(double new_value);

        // ---- Contact events (optional; timing only until set_contact is called) ----
        // Measured contact of each leg, called before every step(). From the
        // first call on, touchdown follows contact (MIT Cheetah 3, Di Carlo et
        // al. 2018): early contact (after early_contact_ratio of the swing)
        // ends the swing at once, with the foothold where the foot is; no
        // contact at the planned touchdown keeps extending the leg
        // (search_speed, up to search_max_theta) and starts its stance only at
        // contact. Lift-off stays on the gait's schedule. Forward walking only.
        void set_contact(const std::array<bool, 4>& contact);
        // Same, with the measured pose of each leg ({theta}, {beta} in the
        // gait's convention, as step() returns them): a leg whose stance
        // starts at a contact event starts it from where the foot really is,
        // not from its command, which leads (late contact) or trails (early
        // contact) the real foot.
        void set_contact(const std::array<bool, 4>& contact, const std::array<std::array<double, 4>, 2>& measured_eta);
        // 1 if the leg is in stance and touching the ground (the legs the
        // controller should load): with contact events, a searching leg is 0;
        // without them, 1 - swing phase.
        std::array<int, 4> get_stance() const;
        // 1 while a leg searches for late contact.
        std::array<int, 4> get_searching() const { return searching; }
        double early_contact_ratio = 0.5;              // swing fraction before which contact is ignored (lift-off)
        double search_speed = 0.2;                     // m/s the foot moves down while searching
        double search_max_theta = 140.0 * M_PI / 180.0;  // leg extension at which the search stops
        double min_swing_theta = 0.0;                    // swing commands stay above this (rad); 0: no limit
        // Swing planning keeps the whole planned swing above swing_reach_theta
        // (rad; 0: off): a swing that would fold the leg further gets a lower
        // apex, down to none. The planned swing is checked, not just its apex.
        double swing_reach_theta = 0.0;
        // Even out the joint speed over the swing: 0 (off) follows the planned
        // timing, 1 moves the faster motor at one speed all the way. Only the
        // timing along the planned path changes, not the path or the duration;
        // the ends keep the planned timing, which matches the ground speed.
        double swing_even_speed = 0.0;
        // Contact while the measured leg is folded below this (rad; 0: off) does
        // not start a stance (an edge or riser hit, not a foothold).
        double contact_min_theta = 0.0;
        // On a swing that steps up (foothold above its lift-off ground), contact
        // with the foot more than step_up_margin (m; 0: off) below AND short of
        // the planned foothold does not start a stance: the foot has hit the
        // riser face or the floor in front of it, not the tread. The foot is
        // the measured pose's contact point under the gait's hip.
        double step_up_margin = 0.0;
        int short_contacts_rejected = 0;
        int last_rejected_leg = 0;
        // True if leg i's contact now would be rejected by step_up_margin.
        bool short_of_step_up(int i);
        // Measured contact point of each leg, {world x, height above the start
        // ground}, e.g. from the joint angles and the measured body pose. When
        // set, step_up_margin compares it with the foothold; otherwise it uses
        // the measured leg pose under the gait's planned hip (no body pitch).
        void set_measured_feet(const std::array<std::array<double, 2>, 4>& feet);
        // Apex the last swing of each leg was planned with (m), and how many
        // swings had their apex lowered to stay above swing_reach_theta.
        std::array<double, 4> planned_apex = {0, 0, 0, 0};
        int apex_lowered = 0;
        int reach_holds = 0;  // stance steps held because the leg could not reach further
        int last_lowered_leg = 0;
        // Smallest theta of leg i's planned swing (rad), sampled.
        double planned_swing_min_theta(int i);
        void set_eta(std::array<std::array<double, 4>, 2> eta_);
        void set_duty(std::array<double, 4> duty_);
        std::array<int, 4> get_step_count();
        std::array<int, 4> get_swing_phase();
        std::array<double, 4> get_duty();
        double get_swing_time() const { return swing_time; }  // share of the cycle a leg swings
        // How far the contact point rolls forward under a foot during a stance (m).
        double stance_roll() { return 2.0 * leg_model.foot_radius * stance_beta((1.0 - swing_time) * step_length); }
        bool if_touchdown();
        // Standing pose (same layout as init_eta) for the current stand_height
        // and the given step length, with module A the first leg to swing.
        std::array<double, 8> get_init_eta(double step_length_);
        // Longest step_length the foot arc can cover at the given stand height.
        double max_step_length(double stand_height_);

        // ---- Terrain (optional; flat ground when unset) ----
        // Heights are relative to the ground the gait starts on and are
        // queried at world x = gait x + world offset.
        using HeightFn = std::function<double(double)>;
        struct Riser {
            double x;       // world x of the riser face (m)
            double height;  // step up at the riser (m)
        };
        // ground: terrain height at a contact point. hip_ground: smoothed
        // terrain under a hip (the hip rides stand_height above it). risers:
        // step faces, for edge-aware footholds; edge_margin: closest a contact
        // lands behind a riser's top edge (m).
        void set_terrain(HeightFn ground, HeightFn hip_ground, std::vector<Riser> risers, double edge_margin = 0.03);
        // Offset from gait x to world x; update it from the measured body
        // position, since the robot does not track the gait's hip x exactly.
        void set_world_offset(double offset);
        // Scale the hip travel of the stance legs, not the gait clock (1: as
        // planned). A robot that lags its stance legs covers less than a step
        // length per cycle; this lets it keep up, so the steps stay in phase
        // with the stair treads.
        void set_stance_rate(double scale) { stance_rate = scale; }
        // Body (mid-hip) x in the gait frame.
        double body_x() const;
        // Current foothold of each leg in world x and height.
        std::array<std::array<double, 2>, 4> get_footholds() const;

        double velocity     = 0.1;
        double stand_height = 0.25;
        double step_length  = 0.3;
        double step_height  = 0.04;
        double swing_height = 0.0;  // 0: step_height (see set_swing_height)

    private:
        LegModel leg_model;

        // Constant value
        const double BL;  // body length
        const double BW;  // body width
        const double BH;  // body height
        const double CoM_bias;
        const double swing_time = 0.2;
        const double max_beta = 40.0 * M_PI / 180.0;  // foot arc spans alpha in [-40, 40] deg
        double max_reach;  // largest hip to O_r distance the linkage can reach

        // Variable
        int rate;
        double dS;
        double incre_duty;
        double curvature    = 0.0;  // +: turn left, -:turn right, 0: straight

        // State
        std::array<double, 4> theta;
        std::array<double, 4> beta;
        std::array<std::array<double, 2>, 4> foothold;
        std::array<std::array<double, 2>, 4> hip;
        std::array<std::array<double, 2>, 4> next_hip;

        std::array<double, 4> duty;
        std::array<int, 4> swing_phase = {0, 0, 0, 0};
        // Contact events
        bool contact_events = false;
        std::array<bool, 4> contact = {true, true, true, true};
        bool measured_valid = false;
        std::array<std::array<double, 4>, 2> measured = {};
        // Start leg i's stance at a contact event: pose from the measurement if
        // there is one, foothold at its contact point.
        void start_stance_at_contact(int i);
        std::array<int, 4> early_stance = {0, 0, 0, 0};  // touched down before the planned touchdown
        std::array<int, 4> searching = {0, 0, 0, 0};     // planned touchdown passed without contact
        std::array<std::array<double, 2>, 4> measured_feet{};
        bool measured_feet_valid = false;
        static constexpr int kTiming = 60;
        std::array<std::array<double, kTiming + 1>, 4> swing_timing{};  // planned swing fraction at even steps of time
        void plan_swing_timing(int i);
        double swing_fraction(int i, double time) const;
        std::array<double, 4> step_up = {0, 0, 0, 0};    // foothold minus lift-off ground of the last swing (m)
        std::array<int, 4> rejected_now = {0, 0, 0, 0};  // contact already counted as rejected this touch
        // Foothold (gait frame) at the leg's current contact point, height from the terrain model.
        std::array<double, 2> contact_foothold(int i);
        std::array<int, 4> step_count  = {0, 0, 0, 0};
        std::array<double, 4> current_step_length = {step_length, step_length, step_length, step_length};
        std::array<double, 4> next_step_length    = {step_length, step_length, step_length, step_length};
        double new_step_length = step_length;
        int direction = 1;
        bool touchdown;

        // Intermediate variables
        double swing_phase_ratio;
        std::array<double, 2> result_eta;
        // Swing of each leg, planned as in LegWheel (corgi_utils/swing_planner.hpp).
        std::array<legwheel_swing::RimSwing, 4> sp;
        // Pose of each leg one control period earlier (for the lift-off velocity).
        std::array<std::array<double, 2>, 4> prev_eta;

        // For turning 
        double outer_radius;
        double inner_radius;
        double diff_step_length = 0.0;  // Differential step length 
        double new_diff_step_length = 0.0;  // New differential step length
        double diff_dS = 0.0;   // Differential dS
        int sign_diff[4] = {0, 0, 0, 0};   // Differential sign

        // Terrain
        HeightFn ground_fn;
        HeightFn hip_ground_fn;
        std::vector<Riser> risers;
        double edge_margin = 0.03;
        double world_offset = 0.0;
        double stance_rate = 1.0;
        double ground(double x) const { return ground_fn ? ground_fn(x + world_offset) : 0.0; }
        double hip_ground(double x) const { return hip_ground_fn ? hip_ground_fn(x + world_offset) : 0.0; }
        // Moves a touchdown contact x (gait frame) out of the band in front of
        // and on top of each riser edge where the wheel would run into the
        // riser or land on its edge; stance_roll is how far the contact rolls
        // forward during stance.
        double edge_safe_foothold(double x, double stance_roll) const;

        // Largest touchdown beta allowed at the current stand height.
        double beta_limit(double stand_height_);
        // Distance the contact point leads the hip at touchdown so that the
        // stance sweep is symmetric: stance_travel = 2*H_O*tan(b) + 2*R_arc*b.
        double touchdown_lead(double stance_travel);
        // Touchdown beta b of that symmetric stance sweep.
        double stance_beta(double stance_travel);
};//end class WalkGait

#endif // WALKGAIT_HPP
