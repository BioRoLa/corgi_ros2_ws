#include <iostream>
#include <cmath>
#include <stdexcept>
#include <vector>
#include <chrono>
#include <array>
#include <string>

#include "corgi_msgs/msg/motor_cmd_stamped.hpp"
#include "corgi_walk/walk_gait.hpp"
#include "corgi_utils/leg_model.hpp"
#include "corgi_utils/bezier.hpp"

WalkGait::WalkGait(bool sim, double CoM_bias, int rate, double BL, double BW, double BH) : /* Initializer List */
                                                                                           leg_model(sim),
                                                                                           CoM_bias(CoM_bias),
                                                                                           rate(rate),
                                                                                           BL(BL),
                                                                                           BW(BW),
                                                                                           BH(BH)
{
    // Initial dS & incre_duty
    dS = velocity / rate;
    incre_duty = dS / step_length;
    // Farthest the foot arc centre can be from the hip (5 mm short of full extension).
    leg_model.forward(leg_model.max_theta, 0.0);
    max_reach = std::hypot(leg_model.G[0], leg_model.G[1]) - leg_model.R - 0.005;
} // end WalkGait

double WalkGait::beta_limit(double stand_height_)
{
    double H_O = stand_height_ - leg_model.foot_radius; // hip above the foot arc centre
    if (H_O <= 0.0)
    {
        return 0.0;
    } // end if
    return H_O >= max_reach ? 0.0 : std::min(max_beta, std::acos(H_O / max_reach));
} // end beta_limit

double WalkGait::max_step_length(double stand_height_)
{
    double H_O = stand_height_ - leg_model.foot_radius;
    double b = beta_limit(stand_height_);
    return (2.0 * H_O * std::tan(b) + 2.0 * leg_model.foot_radius * b) / (1.0 - swing_time);
} // end max_step_length

double WalkGait::stance_beta(double stance_travel)
{
    // While the hip travels stance_travel, the leg sweeps from -b to +b: the
    // contact point shifts by H_O*tan(b) on each side of the hip and the foot
    // arc rolls R_arc*b on each side (LegWheel TrajectoryPlanner3D).
    double H_O = stand_height - leg_model.foot_radius;
    double R_arc = leg_model.foot_radius;
    double b_max = beta_limit(stand_height);
    double b = std::min(b_max, stance_travel / (2.0 * (H_O + R_arc)));
    for (int iter = 0; iter < 20; iter++)
    {
        double f = 2.0 * H_O * std::tan(b) + 2.0 * R_arc * b - stance_travel;
        double df = 2.0 * H_O / (std::cos(b) * std::cos(b)) + 2.0 * R_arc;
        double step = f / df;
        b -= step;
        if (std::abs(step) < 1e-12)
        {
            break;
        } // end if
    } // end for
    return std::max(0.0, std::min(b, b_max));
} // end stance_beta

double WalkGait::touchdown_lead(double stance_travel)
{
    return (stand_height - leg_model.foot_radius) * std::tan(stance_beta(stance_travel));
} // end touchdown_lead

std::array<double, 8> WalkGait::get_init_eta(double step_length_)
{
    double lead = touchdown_lead((1 - swing_time) * step_length_);
    // Stance progress of each leg when module A is about to swing (see initialize).
    double init_duty[4] = {1 - swing_time, 0.5 - swing_time, 0.75 - swing_time, 0.25 - swing_time};
    std::array<double, 8> init_eta;
    for (int i = 0; i < 4; i++)
    {
        double foot_x = lead * (1.0 - 2.0 * init_duty[i] / (1 - swing_time));
        std::array<double, 2> eta = leg_model.inverse(std::array<double, 2>{foot_x, -(stand_height - leg_model.foot_radius)}, "O_r");
        init_eta[2 * i] = eta[0];
        init_eta[2 * i + 1] = (i == 1 || i == 2) ? eta[1] : -eta[1];
    } // end for
    return init_eta;
} // end get_init_eta

void WalkGait::initialize(double init_eta[8], double step_length_)
{
    double init_theta[4] = {init_eta[0], init_eta[2], init_eta[4], init_eta[6]};
    double init_beta[4] = {-init_eta[1], init_eta[3], init_eta[5], -init_eta[7]};
    // Get foothold in hip coordinate from initial configuration
    double relative_foothold[4][2] = {};
    swing_phase = {0, 0, 0, 0};
    step_count = {0, 0, 0, 0};
    step_length = step_length_;
    new_step_length = step_length;
    incre_duty = dS / step_length;
    for (int i = 0; i < 4; i++)
    {
        // The foot arc (rim 1) is the only rim this gait plans contact on.
        leg_model.contact_map_3d(init_theta[i], init_beta[i], 0.0);
        if (leg_model.rim != 1)
        {
            std::cout << "Leg " << i << " does not stand on its foot arc with the given initial theta/beta." << std::endl;
        } // end if
        relative_foothold[i][0] = leg_model.contact_p[0];
        relative_foothold[i][1] = -stand_height;
    } // end for
    // Get initial leg duty
    int first_swing_leg = 0;
    for (int i = 1; i < 4; i++)
    {
        if (relative_foothold[i][0] < relative_foothold[first_swing_leg][0])
        {
            first_swing_leg = i;
        } // end if
    } // end for
    // Legs lift off a quarter cycle apart (LegWheel Walk phase offsets).
    if (first_swing_leg == 0)
    {
        duty = {1 - swing_time, 0.5 - swing_time, 0.75 - swing_time, 0.25 - swing_time};
    }
    else if (first_swing_leg == 1)
    {
        duty = {0.5 - swing_time, 1 - swing_time, 0.25 - swing_time, 0.75 - swing_time};
    }
    else if (first_swing_leg == 2)
    {
        duty = {0.25 - swing_time, 0.75 - swing_time, 1 - swing_time, 0.5 - swing_time};
    }
    else if (first_swing_leg == 3)
    {
        duty = {0.75 - swing_time, 0.25 - swing_time, 0.5 - swing_time, 1 - swing_time};
    } // end if else
    // Get foothold in world coordinate
    hip = {{{BL / 2, stand_height},
            {BL / 2, stand_height},
            {-BL / 2, stand_height},
            {-BL / 2, stand_height}}};
    next_hip = hip;
    // Initial leg configuration
    for (int i = 0; i < 4; i++)
    {
        foothold[i] = {next_hip[i][0] + relative_foothold[i][0], next_hip[i][1] + relative_foothold[i][1]};
        current_step_length[i] = step_length;
        next_step_length[i] = step_length;
    } // end for
    // Initial theta/beta
    for (int i = 0; i < 4; i++)
    {
        theta[i] = init_theta[i];
        beta[i] = init_beta[i];
        prev_eta[i] = {init_theta[i], init_beta[i]};
    } // end for
} // end initialize

std::array<std::array<double, 4>, 2> WalkGait::step()
{
    touchdown = false;
    for (int i = 0; i < 4; i++)
    {
        next_hip[i][0] += stance_rate * (dS + sign_diff[i] * diff_dS);
        // Each hip rides stand_height above the (smoothed) terrain under it.
        next_hip[i][1] = stand_height + hip_ground(next_hip[i][0]);
        duty[i] += incre_duty;
    } // end for
    for (int i = 0; i < 4; i++)
    {
        /* Keep duty in the range [0, 1] */
        if (duty[i] < 0)
        {
            duty[i] += 1.0;
        } // end if
        /* Calculate next foothold if entering swing phase */
        if ((duty[i] > (1 - swing_time)) && swing_phase[i] == 0 && !early_stance[i])
        {
            swing_phase[i] = 1;
            searching[i] = 0; // a leg that never found contact swings again on schedule
            const double lift_off_ground = foothold[i][1]; // before the next foothold overwrites it
            double total_step_length; // step length considering differential
            double swing_hip_move_d;  // hip moving distance during swing phase
            // change to new step length when front leg start to swing
            if (((direction == 1) && (i == 0 || i == 1)) || ((direction == -1) && (i == 2 || i == 3)))
            { // front leg swing
                // apply new step length and differential
                next_step_length[i] = new_step_length;
                double rest_time = 0.25 - swing_time; // time between front leg touchdown and next hind leg lift-off
                total_step_length = step_length + sign_diff[i] * diff_step_length;
                swing_hip_move_d = direction * swing_time * total_step_length;
                foothold[i] = {next_hip[i][0] + direction * touchdown_lead((1 - swing_time) * (new_step_length + sign_diff[i] * new_diff_step_length)) + swing_hip_move_d + direction * (rest_time * (step_length - new_step_length)) + CoM_bias, 0}; // touch-down lead of the contact point (in hip coordinate) + distance hip traveled during swing phase + hip travel difference during rest time because different incre_duty caused by change of step length + CoM_bias.
                diff_step_length = new_diff_step_length;
            }
            else
            {                               // hind leg swing
                int last_leg = (i + 2) % 4; // Contralateral front leg
                step_length = current_step_length[last_leg];
                next_step_length[i] = step_length; // apply hind step length corresponding to the front leg's.
                total_step_length = step_length + sign_diff[i] * diff_step_length;
                swing_hip_move_d = direction * swing_time * total_step_length;
                foothold[i] = {next_hip[i][0] + direction * touchdown_lead((1 - swing_time) * total_step_length) + swing_hip_move_d + CoM_bias, 0};
                incre_duty = dS / step_length; // change incre_duty corresponding to new step length when hind leg start to swing.
            } // end if else
            /* Swing setup, as in LegWheel: the swing is planned relative to the hip
               and tracks the rim point that will touch the ground. */
            double hip_velocity = (dS + sign_diff[i] * diff_dS) * rate;
            double swing_duration = swing_time * step_length / std::max(std::abs(velocity), 1e-3);
            double stance_travel = (1 - swing_time) * (step_length + std::abs(diff_step_length));
            // Terrain: keep the touchdown off riser edges, put the foothold on
            // the ground under it, and lift the apex by any step up.
            const double stance_roll = 2.0 * leg_model.foot_radius * stance_beta(stance_travel);
            foothold[i][0] = edge_safe_foothold(foothold[i][0], stance_roll);
            foothold[i][1] = ground(foothold[i][0]);
            step_up[i] = foothold[i][1] - lift_off_ground;
            const double hip_td_x = next_hip[i][0] + swing_hip_move_d;
            const double hip_above_td = stand_height + hip_ground(hip_td_x) - foothold[i][1];
            double apex = (swing_height > 0.0 ? swing_height : step_height)
                          + std::max(0.0, foothold[i][1] - lift_off_ground);
            // The apex must stay within the leg's reach from where it lifts off:
            // on a stair under a flat body reference the hip is lower above the
            // foot than stand_height, and an apex past the reach would fold the
            // leg against its 17 deg stop (same limit as set_stand_height /
            // set_swing_height, with the real hip height at lift-off).
            leg_model.contact_map_3d(theta[i], beta[i], 0.0);
            const double hip_above_lift_off = -leg_model.contact_p[1];
            apex = std::min(apex, std::max(0.0, hip_above_lift_off - leg_model.foot_radius - 0.005));
            double touchdown_x = foothold[i][0] - hip_td_x; // contact point ahead of the hip at touchdown
            auto plan_swing = [&](double h) {
                sp[i].plan(leg_model, {theta[i], beta[i]}, prev_eta[i], touchdown_x, hip_above_td, hip_velocity,
                           legwheel_swing::swing_velocity_scale(stance_beta(stance_travel)),
                           h, swing_duration, 1.0 / rate, direction);
            };
            plan_swing(apex);
            // Reach: lower the apex until the planned swing stays above
            // swing_reach_theta. Each plan is an optimisation (~2 ms), so only a
            // few are tried: first the lift that leaves the leg at
            // swing_reach_theta under the lift-off hip height, then less of it.
            if (swing_reach_theta > 0.0 && planned_swing_min_theta(i) < swing_reach_theta)
            {
                leg_model.forward(swing_reach_theta, 0.0);
                const double shortest = std::hypot(leg_model.O_r[0], leg_model.O_r[1]);
                const double reachable = std::max(0.0, hip_above_lift_off - leg_model.foot_radius - shortest);
                const double highest = std::min(apex, reachable);
                bool within = false;
                for (double share : {1.0, 0.85, 0.45})
                {
                    apex = share * highest;
                    plan_swing(apex);
                    within = planned_swing_min_theta(i) >= swing_reach_theta;
                    if (within) break;
                }
                if (!within)
                {
                    apex = 0.0;
                    plan_swing(apex);
                }
                ++apex_lowered;
                last_lowered_leg = i;
            }
            planned_apex[i] = apex;
            if (swing_even_speed > 0.0) plan_swing_timing(i);
        }
        else if ((direction == 1) && (duty[i] > 1.0))
        { // entering stance phase when velocirty > 0
            const bool was_swinging = swing_phase[i] == 1;
            touchdown = true;
            swing_phase[i] = 0;
            duty[i] -= 1.0; // Keep duty in the range [0, 1]
            early_stance[i] = 0;
            // Planned touchdown without contact: keep extending until contact.
            // A contact short of a step-up's tread is not a touchdown either.
            if (contact_events && was_swinging && (!contact[i] || short_of_step_up(i))) searching[i] = 1;
            if (sp[i].getDirection() == direction)
            { // if the leg swing a whole swing phase, instead of swing back.
                step_count[i] += 1;
                current_step_length[i] = next_step_length[i];
            } // end if
        }
        else if ((direction == -1) && (duty[i] < (1.0 - swing_time)))
        { // entering stance phase when velocirty < 0
            touchdown = true;
            swing_phase[i] = 0;
            if (sp[i].getDirection() == direction)
            { // if the leg swing a whole swing phase, instead of swing back.
                step_count[i] -= 1;
                current_step_length[i] = next_step_length[i];
            } // end if
        } // end if else
        /* Contact events: early touchdown ends the swing; contact ends a search. */
        if (contact_events && direction == 1)
        {
            // A leg folded below contact_min_theta has hit an edge or riser,
            // not a foothold: it keeps swinging (and searching) instead.
            const double contact_theta = measured_valid ? measured[0][i] : theta[i];
            bool folded = contact_min_theta > 0.0 && contact_theta < contact_min_theta;
            // A step-up swing that touches below and short of its tread has hit
            // the riser or the floor before it: keep swinging (or searching).
            const bool late_swing = swing_phase[i] == 1 && (duty[i] - (1 - swing_time)) / swing_time >= early_contact_ratio;
            if (!folded && contact[i] && (late_swing || searching[i]) && short_of_step_up(i))
            {
                folded = true;
                if (!rejected_now[i]) { ++short_contacts_rejected; last_rejected_leg = i; rejected_now[i] = 1; }
            }
            if (!contact[i]) rejected_now[i] = 0;
            if (swing_phase[i] == 1 && contact[i] && !folded
                && (duty[i] - (1 - swing_time)) / swing_time >= early_contact_ratio)
            {
                swing_phase[i] = 0;
                early_stance[i] = 1;
                touchdown = true;
                start_stance_at_contact(i);
            }
            else if (searching[i] && contact[i] && !folded)
            {
                searching[i] = 0;
                start_stance_at_contact(i);
            } // end if else
        } // end if
        /* Calculate next theta, beta */
        if (swing_phase[i] == 0)
        { // Stance phase
            // Roll on the foot arc with the ABAD joint held at gamma = 0.
            // A searching leg also moves its foot down (the hip up relative to it).
            double search_dz = (searching[i] && theta[i] < search_max_theta) ? search_speed / rate : 0.0;
            std::array<double, 3> eta_3d = leg_model.move_3d(theta[i], beta[i], 0.0, {next_hip[i][0] - hip[i][0], 0.0, next_hip[i][1] - hip[i][1] + search_dz});
            result_eta = {eta_3d[0], eta_3d[1]};
            if (!std::isfinite(eta_3d[0]) || !std::isfinite(eta_3d[1]) || eta_3d[0] > leg_model.max_theta || eta_3d[0] < leg_model.min_theta)
            { // Out of the leg's reach: hold the pose, the foot slips or lifts.
                result_eta = {theta[i], beta[i]};
                ++reach_holds;
            } // end if
        }
        else
        { // Swing phase
            if (sp[i].getDirection() == 1)
            { // direction == 1
                swing_phase_ratio = (duty[i] - (1 - swing_time)) / swing_time;
            }
            else
            { // direction == -1
                swing_phase_ratio = (1.0 - duty[i]) / swing_time;
            } // end if else
            if (swing_even_speed > 0.0 && direction == 1) swing_phase_ratio = swing_fraction(i, swing_phase_ratio);
            result_eta = sp[i].eta(leg_model, swing_phase_ratio, {theta[i], beta[i]});
            // Optionally keep the swing off the linkage's 17 deg stop, which the
            // leg overshoots when commanded right at it (min_swing_theta).
            result_eta[0] = std::max(result_eta[0], min_swing_theta);
        } // end if else
        prev_eta[i] = {theta[i], beta[i]};
        theta[i] = result_eta[0];
        beta[i] = result_eta[1];
        hip[i] = next_hip[i];
    } // end for
    return {theta, beta};
} // end step

void WalkGait::plan_swing_timing(int i)
{
    // Share of the time each piece of the path gets: its motor travel (the
    // motors turn beta +- theta) mixed with the planned, even share.
    std::array<double, kTiming> share;
    std::array<double, 2> q = {theta[i], beta[i]};
    double travel = 0.0;
    for (int k = 0; k < kTiming; ++k)
    {
        const std::array<double, 2> next = sp[i].eta(leg_model, static_cast<double>(k + 1) / kTiming, q);
        share[k] = std::abs(next[0] - q[0]) + std::abs(next[1] - q[1]); // = the faster motor's travel
        travel += share[k];
        q = next;
    }
    if (!(travel > 1e-6)) travel = 1e-6;
    for (int k = 0; k < kTiming; ++k)
    {
        const double r = (k + 0.5) / kTiming;
        const double inner = std::clamp(std::min(r, 1.0 - r) / 0.1, 0.0, 1.0); // blend in over the first and last 10 %
        const double w = std::clamp(swing_even_speed, 0.0, 1.0) * inner;
        share[k] = (1.0 - w) / kTiming + w * share[k] / travel;
    }
    for (int pass = 0; pass < 3; ++pass) // no speed steps
    {
        std::array<double, kTiming> s = share;
        for (int k = 1; k + 1 < kTiming; ++k) share[k] = 0.25 * s[k - 1] + 0.5 * s[k] + 0.25 * s[k + 1];
    }
    // Time at each path fraction, inverted to the path fraction at even times.
    std::array<double, kTiming + 1> time{};
    for (int k = 0; k < kTiming; ++k) time[k + 1] = time[k] + share[k];
    int k = 0;
    for (int n = 0; n <= kTiming; ++n)
    {
        const double t = time[kTiming] * n / kTiming;
        while (k < kTiming - 1 && time[k + 1] < t) ++k;
        swing_timing[i][n] = std::clamp((k + (t - time[k]) / share[k]) / kTiming, 0.0, 1.0);
    }
} // end plan_swing_timing

double WalkGait::swing_fraction(int i, double time) const
{
    const double t = std::clamp(time, 0.0, 1.0) * kTiming;
    const int n = std::min(static_cast<int>(t), kTiming - 1);
    return swing_timing[i][n] + (swing_timing[i][n + 1] - swing_timing[i][n]) * (t - n);
} // end swing_fraction

double WalkGait::planned_swing_min_theta(int i)
{
    double min_theta = theta[i];
    std::array<double, 2> q = {theta[i], beta[i]};
    constexpr int kSamples = 40;
    for (int k = 1; k <= kSamples; ++k)
    {
        q = sp[i].eta(leg_model, static_cast<double>(k) / kSamples, q);
        min_theta = std::min(min_theta, q[0]);
    }
    return min_theta;
} // end planned_swing_min_theta

void WalkGait::set_velocity(double new_value)
{
    if (std::abs(new_value) > 0.5)
    {
        throw std::runtime_error("Velocity should not exceed 0.5 m/s.");
    } // end if
    velocity = new_value;
    dS = velocity / rate;
    incre_duty = dS / step_length;
    direction = velocity >= 0 ? 1 : -1;
    // change differential dS if the robot is turning
    if (curvature != 0.0)
    {
        diff_dS = dS * (outer_radius - inner_radius) / (outer_radius + inner_radius); // apply new value immediately
    } // end if
} // end set_velocity

void WalkGait::set_stand_height(double new_value)
{
    // The foot arc centre must clear the hip during swing and stay within reach.
    if (new_value > leg_model.foot_radius + max_reach || new_value < leg_model.foot_radius + step_height)
    {
        throw std::runtime_error("Stand height should be between foot_radius+\"step_height\" and foot_radius+max_reach (0.145+step_height ~ 0.38).");
    } // end if
    stand_height = new_value;
    for (int i = 0; i < 4; i++)
    {
        next_hip[i][1] = stand_height + hip_ground(next_hip[i][0]);
    } // end for
} // end set_stand_height

void WalkGait::set_step_length(double new_value)
{
    if (new_value <= 0.0)
    {
        throw std::runtime_error("Step length should be larger than zero.");
    } // end if
    if (new_value > max_step_length(stand_height))
    {
        throw std::runtime_error("Step length exceeds what the foot arc can cover at this stand height (see max_step_length).");
    } // end if
    new_step_length = new_value;
    // change differential step length if the robot is turning
    if (curvature != 0.0)
    {
        new_diff_step_length = new_step_length * (outer_radius - inner_radius) / (outer_radius + inner_radius); // apply new value when front leg swing
    } // end if
} // end set_step_length

void WalkGait::set_step_height(double new_value)
{
    if (new_value <= 0.0)
    {
        throw std::runtime_error("Step height should be larger than zero.");
    } // end if
    step_height = new_value;
} // end set_step_height

void WalkGait::set_swing_height(double new_value)
{
    if (new_value < 0.0)
    {
        throw std::runtime_error("Swing height should not be negative (0 uses step_height).");
    } // end if
    // Same reach limit as step_height (set_stand_height): the foot arc centre
    // must stay below the hip at the apex.
    if (new_value > 0.0 && stand_height < leg_model.foot_radius + new_value)
    {
        throw std::runtime_error("Swing height should be at most stand_height - foot_radius (0.145).");
    } // end if
    swing_height = new_value;
} // end set_swing_height

void WalkGait::set_curvature(double new_value)
{
    curvature = new_value;
    if (curvature == 0.0)
    {
        new_diff_step_length = 0.0;
        diff_dS = 0.0;
    }
    else
    {
        double turn_radius = 1.0 / std::abs(curvature);
        outer_radius = turn_radius + BW / 2.0;
        inner_radius = turn_radius - BW / 2.0;
        /*
        step_length + d : step_length - d  = outer_radius : inner_radius
        (step_length - d) * outer_radius = (step_length + d) * inner_radius
        d * (outer_radius + inner_radius) = step_length * (outer_radius - inner_radius)
        */
        new_diff_step_length = new_step_length * (outer_radius - inner_radius) / (outer_radius + inner_radius); // apply new value when front leg swing
        diff_dS = dS * (outer_radius - inner_radius) / (outer_radius + inner_radius);                           // apply new value immediately
        // determine increase/decrease of differential according to sign of curvature and left/right leg
        if (curvature > 0.0)
        { // turn left
            sign_diff[0] = -1;
            sign_diff[1] = 1;
            sign_diff[2] = 1;
            sign_diff[3] = -1;
        }
        else
        { // turn right
            sign_diff[0] = 1;
            sign_diff[1] = -1;
            sign_diff[2] = -1;
            sign_diff[3] = 1;
        } // end if else
    } // end if else
} // end set_curvature

void WalkGait::set_eta(std::array<std::array<double, 4>, 2> eta_)
{
    this->theta = eta_[0];
    this->beta = eta_[1];
} // end set_eta

void WalkGait::set_duty(std::array<double, 4> duty_)
{
    for (int i = 0; i < 4; i++)
    {
        if (duty_[i] < 0 || duty_[i] > 1)
        {
            throw std::runtime_error("Duty should be in the range [0, 1].");
        } // end if
    } // end for
    this->duty = duty_;
} // end set_duty

std::array<int, 4> WalkGait::get_step_count()
{
    return this->step_count;
} // end get_step_count

std::array<int, 4> WalkGait::get_swing_phase()
{
    return this->swing_phase;
} // end get_step_count

std::array<double, 4> WalkGait::get_duty()
{
    return this->duty;
} // end get_duty

void WalkGait::set_contact(const std::array<bool, 4>& contact_)
{
    contact = contact_;
    contact_events = true;
} // end set_contact

void WalkGait::set_contact(const std::array<bool, 4>& contact_, const std::array<std::array<double, 4>, 2>& measured_eta)
{
    set_contact(contact_);
    measured = measured_eta;
    measured_valid = true;
} // end set_contact

void WalkGait::start_stance_at_contact(int i)
{
    if (measured_valid)
    {
        theta[i] = measured[0][i];
        beta[i] = measured[1][i];
        prev_eta[i] = {theta[i], beta[i]};
    } // end if
    foothold[i] = contact_foothold(i);
} // end start_stance_at_contact

bool WalkGait::short_of_step_up(int i)
{
    if (step_up_margin <= 0.0 || step_up[i] <= step_up_margin) return false;
    double foot_x, foot_z;
    if (measured_feet_valid)
    {
        foot_x = measured_feet[i][0] - world_offset;
        foot_z = measured_feet[i][1];
    }
    else
    {
        const double th = measured_valid ? measured[0][i] : theta[i];
        const double be = measured_valid ? measured[1][i] : beta[i];
        leg_model.contact_map_3d(th, be, 0.0);
        foot_x = hip[i][0] + leg_model.contact_p[0];
        foot_z = hip[i][1] + leg_model.contact_p[1];
    }
    return foot_z < foothold[i][1] - step_up_margin && foot_x < foothold[i][0] - step_up_margin;
} // end short_of_step_up

void WalkGait::set_measured_feet(const std::array<std::array<double, 2>, 4>& feet)
{
    measured_feet = feet;
    measured_feet_valid = true;
} // end set_measured_feet

std::array<int, 4> WalkGait::get_stance() const
{
    std::array<int, 4> stance;
    for (int i = 0; i < 4; i++) stance[i] = (swing_phase[i] == 0 && !searching[i]) ? 1 : 0;
    return stance;
} // end get_stance

std::array<double, 2> WalkGait::contact_foothold(int i)
{
    // theta/beta are the pose of the last step; hip[i] is where the hip was then.
    // x where the foot is; height from the terrain model (flat: 0), as for a
    // planned foothold. A measured height would feed the next swing's step-up
    // term (foothold - lift-off ground) with the leg's tracking error.
    leg_model.contact_map_3d(theta[i], beta[i], 0.0);
    const double x = hip[i][0] + leg_model.contact_p[0];
    return {x, ground(x)};
} // end contact_foothold

bool WalkGait::if_touchdown()
{
    return this->touchdown;
} // end if_touchdown
void WalkGait::set_terrain(HeightFn ground_, HeightFn hip_ground_, std::vector<Riser> risers_, double edge_margin_)
{
    ground_fn = std::move(ground_);
    hip_ground_fn = std::move(hip_ground_);
    risers = std::move(risers_);
    edge_margin = edge_margin_;
} // end set_terrain

void WalkGait::set_world_offset(double offset)
{
    world_offset = offset;
} // end set_world_offset

double WalkGait::body_x() const
{
    double x = 0.0;
    for (const auto &h : next_hip) x += h[0] / 4.0;
    return x;
} // end body_x

std::array<std::array<double, 2>, 4> WalkGait::get_footholds() const
{
    std::array<std::array<double, 2>, 4> out;
    for (int i = 0; i < 4; i++) out[i] = {foothold[i][0] + world_offset, foothold[i][1]};
    return out;
} // end get_footholds

double WalkGait::edge_safe_foothold(double x, double stance_roll) const
{
    const double R = leg_model.foot_radius;
    for (const auto &riser : risers)
    {
        const double xr = riser.x - world_offset; // riser in the gait frame
        // How far ahead of its contact point the wheel reaches at the riser's
        // height: a contact closer than that (plus the stance roll) runs the
        // wheel into the riser face.
        const double h = std::min(std::abs(riser.height), R);
        const double reach = std::sqrt(std::max(0.0, R * R - (R - h) * (R - h)));
        const double lo = xr - reach - stance_roll; // last safe touchdown before the riser
        const double hi = xr + edge_margin;         // first safe touchdown on the tread above
        if (x > lo && x < hi)
        {
            x = (x - lo < hi - x) ? lo : hi;
        } // end if
    } // end for
    return x;
} // end edge_safe_foothold
