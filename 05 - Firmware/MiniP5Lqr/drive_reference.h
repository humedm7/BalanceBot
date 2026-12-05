#pragma once

#include "control.h"

namespace balancebot {

struct DriveReference {
    static constexpr int64_t kCommandTimeoutUs = 300000;
    static constexpr float kLinearSpeed = .10f;
    static constexpr float kLinearAcceleration = .20f;
    static constexpr float kLinearJerk = .75f;
    static constexpr float kTimeoutDeceleration = .25f;
    static constexpr float kTurnShaftSpeed = 1.5f;
    static constexpr float kTurnShaftAcceleration = 6.f;

    float position = 0, velocity = 0, acceleration = 0, turnSpeed = 0;
    float requestedForward = 0, requestedTurn = 0;
    int64_t expires = 0;

    void set(float forward, float turn, int64_t now) {
        requestedForward = forward;
        requestedTurn = turn;
        expires = now + kCommandTimeoutUs;
    }

    void update(int64_t now, float measuredPosition, float pitchError) {
        const bool fresh = now < expires;
        const float forward = fresh ? requestedForward * kLinearSpeed : 0;
        // Positive joystick turn must rotate the chassis to the right.
        const float turn = fresh ? -requestedTurn * kTurnShaftSpeed : 0;
        if (fresh) {
            const float error = forward - velocity;
            const float braking = sqrtf(2.f * kLinearJerk * fabsf(error));
            const float goal = copysignf(fminf(kLinearAcceleration, braking), error);
            const float slew = kLinearJerk * kPeriod;
            acceleration += clamp(goal - acceleration, -slew, slew);
            const float step = acceleration * kPeriod;
            if (error * step >= 0 && fabsf(step) >= fabsf(error)) {
                velocity = forward;
                acceleration = error / kPeriod;
            } else {
                velocity += step;
            }
        } else {
            // Keep the original stop ramp when there is no fresh command.
            const float limit = kTimeoutDeceleration * kPeriod;
            velocity += clamp(-velocity, -limit, limit);
            acceleration = 0;
        }
        turnSpeed += clamp(turn - turnSpeed, -kTurnShaftAcceleration * kPeriod, kTurnShaftAcceleration * kPeriod);
        if (velocity) {
            position = clamp(position + velocity * kPeriod, measuredPosition - .10f, measuredPosition + .10f);
        }
        if (fabsf(pitchError) > 12.f * kRad) turnSpeed = 0;
    }

    float differential(float commonSpeed) const {
        const float headroom = kMaxSpeed - fabsf(commonSpeed);
        return clamp(turnSpeed, -headroom, headroom);
    }
};
}
