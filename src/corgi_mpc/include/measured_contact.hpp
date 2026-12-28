#ifndef MEASURED_CONTACT_HPP
#define MEASURED_CONTACT_HPP

#include <array>

// Combines the gait's contact schedule with measured contact (contact_source
// other than timing). Per leg and control step:
//   stance: hold the leg with the stance gains
//   loaded: the MPC may put force on the leg
//
// A leg the gait puts down is loaded once contact is measured, or after kWait
// steps without it. From then on it stays loaded until its scheduled lift-off:
// contact is measured by its force, so unloading a leg on every missing
// reading would keep the reading away (seen in Isaac Sim: the legs flickered
// in and out of the MPC and the body rolled 6 deg).
//
// A swinging leg becomes a loaded stance leg when it touches down early.
// Contact counts once the foot has been off the ground for kAir steps, because
// a foot often touches again right after lift-off, and it has to last kConfirm
// steps.
class MeasuredContact {
    public:
        struct Leg {
            bool stance;
            bool loaded;
        };

        Leg step(int leg, bool planned_stance, bool measured) {
            State &s = state_[leg];
            if (planned_stance) {
                if (!s.planned) { s.planned = true; s.waited = 0; }
                if (!s.down) s.down = measured || ++s.waited > kWait;
                return {true, s.down};
            }
            if (s.planned) s = State{false, false};  // lift-off
            if (!s.down) {
                if (!measured) { ++s.off; s.on = 0; }
                else if (s.off >= kAir) { ++s.on; }
                s.down = s.on >= kConfirm;
            }
            return {s.down, s.down};
        }

        static constexpr int kAir = 15;     // control steps (150 ms at 100 Hz)
        static constexpr int kConfirm = 2;  // control steps (20 ms)
        static constexpr int kWait = 15;    // control steps (150 ms)

    private:
        struct State {
            bool planned = true;  // the gait's last stance flag
            bool down = true;     // on the ground since the last touchdown; standing at the start
            int waited = 0;       // steps in a planned stance without contact
            int off = 0;          // steps without contact in this swing
            int on = 0;           // contact steps in a row after that
        };
        std::array<State, 4> state_{};
};

#endif // MEASURED_CONTACT_HPP
