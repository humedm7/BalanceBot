#pragma once

#include "control.h"

namespace balancebot {

struct DriveReference {
    static constexpr int64_t kCommandTimeoutUs = 300000;
    static constexpr float kLinearSpeed = .10f;
    static constexpr float kLinearAcceleration = .25f;
    static constexpr float kTurnShaftSpeed = 1.5f;
    static constexpr float kTurnShaftAcceleration = 6.f;

    float position = 0, velocity = 0, turnSpeed = 0;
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
        const float turn = fresh ? requestedTurn * kTurnShaftSpeed : 0;
        velocity += clamp(forward - velocity, -kLinearAcceleration * kPeriod, kLinearAcceleration * kPeriod);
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
