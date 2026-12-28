#pragma once

namespace corgi {

/// Leg rotation as the leg kinematics and the momentum observer use it:
/// +beta puts the foot behind the hip, the same on all four legs.
///
/// motor/state already has this sign on every leg (CONVENTIONS.md section 3).
/// Recordings from before that convention have beta of the right legs
/// (B/RF = 1, C/RH = 2) mirrored: kinematics.right_beta_flipped: true.
struct JointBeta {
    float beta;         ///< leg rotation in the body frame [rad]
    float beta_d;       ///< its rate [rad/s]
    float contact_beta; ///< leg rotation against the vertical, for the rim lookup [rad]
};

inline bool beta_is_mirrored(int leg_idx, bool right_beta_flipped) {
    return right_beta_flipped && (leg_idx == 1 || leg_idx == 2);
}

inline JointBeta joint_beta(int leg_idx, float raw_beta, float raw_beta_d, float pitch,
                            bool right_beta_flipped) {
    if (beta_is_mirrored(leg_idx, right_beta_flipped))
        return {-raw_beta, -raw_beta_d, -raw_beta - pitch};  // as before the convention
    return {raw_beta, raw_beta_d, raw_beta + pitch};
}

}  // namespace corgi
