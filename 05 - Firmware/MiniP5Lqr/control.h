#pragma once

#include <cmath>
#include <cstdint>
#include <cstdlib>
#include "profiles.h"

namespace balancebot {
constexpr float kRad = 0.01745329252f;
constexpr float kRadius = kWheelRadius;
constexpr float kStep = 6.28318530718f / kStepsPerRev;
constexpr float kPeriod = kControlPeriodUs * 1.e-6f;
constexpr float kMaxSpeed = kMotorSpeedLimit;
constexpr float kGravity = 9.80665f;
constexpr float kQuietPitchError = .48f * kRad;
constexpr float kQuietPitchRate = 8.f * kRad;

inline float clamp(float x, float low, float high) {
    return fmaxf(low, fminf(x, high));
}

struct Vec {
    float x, y, z;
    Vec operator+(Vec b) const { return {x + b.x, y + b.y, z + b.z}; }
    Vec operator-(Vec b) const { return {x - b.x, y - b.y, z - b.z}; }
    Vec operator*(float s) const { return {x * s, y * s, z * s}; }
    float dot(Vec b) const { return x*b.x + y*b.y + z*b.z; }
    Vec cross(Vec b) const { return {y*b.z - z*b.y, z*b.x - x*b.z, x*b.y - y*b.x}; }
    float norm() const { return sqrtf(dot(*this)); }
    Vec unit() const { return *this * (1.f / norm()); }
};

struct Estimator {
    float theta = 0, q = 0, gyro = 0, lag = 0, accel = 0, shaft = 0;
    bool initialized = false;

    void sample(const Profile &p, float dt, float axial, float vertical,
                float norm, float rate, float accelTau = 1.5f, float rateHz = 13.f,
                bool accelUsable = true) {
        if (!initialized) {
            if (!accelUsable) return;
            theta = atan2f(-axial, vertical);
            q = gyro = rate;
            lag = p.trimLag;
            initialized = true;
            return;
        }
        const float prediction = theta + .5f * dt * (gyro + rate);
        const float qDot = clamp((rate - gyro) / dt, -100.f, 100.f);
        const float corrected = axial - (.75f * accel + .55f * p.imuZ * qDot) / kGravity;
        const float angle = atan2f(-corrected, vertical);
        const float innovation = remainderf(angle - prediction, 6.28318530718f);
        const float trust = accelUsable ? clamp((.16f - fabsf(norm - 1.f)) / .12f, 0.f, 1.f) : 0.f;
        theta = prediction + trust * (-expm1f(-dt / accelTau)) * clamp(innovation, -.1f, .1f);
        q += (-expm1f(-6.28318530718f * rateHz * dt)) * (rate - q);
        const float s = p.cx * cosf(theta) + p.cz * sinf(theta);
        const float h = p.cz * cosf(theta) - p.cx * sinf(theta);
        const float torque = p.bodyMass * kGravity * s - p.inertia * qDot - p.bodyMass * h * accel;
        lag += (-expm1f(-dt / .05f)) * (clamp(torque / 44.25f, -.017f, .017f) - lag);
        gyro = rate;
    }

    void observeCommand(float speed, float commandAccel) {
        shaft += (-expm1f(-kPeriod / .012f)) * (speed - shaft);
        accel += (-expm1f(-kPeriod / .025f)) * (commandAccel * kRadius - accel);
    }
};

struct Drive {
    float speed = 0, accel = 0, phase = 0;

    float update(const Profile &p, float x, float v, float error, float rate, float lag,
                 bool usePd = false, float referenceVelocity = 0) {
        const float state[] = {x, v, error, rate, speed - referenceVelocity / kRadius, lag - p.trimLag, accel};
        float target = kPdKp * error + kPdKd * rate;
        if (!usePd) {
            target = accel;
            for (int i = 0; i < 7; ++i) target -= p.gain[i] * state[i];
        }
        const bool nearPosition = usePd || (fabsf(x) < .012f && fabsf(v) < .04f && fabsf(referenceVelocity) < .001f);
        if (nearPosition && fabsf(error) < kQuietPitchError
                && fabsf(rate) < kQuietPitchRate && fabsf(speed) < .47f) {
            target = -speed / kPeriod;
        }
        const float index = fabsf(speed) * 4.f;
        const int lower = static_cast<int>(index);
        const float limit = p.accelBound[lower] +
            (p.accelBound[lower + 1] - p.accelBound[lower]) * (index - lower);
        target = clamp(target, -limit, limit);
        const float requested = accel + clamp(target - accel, -kJerkPerFrame, kJerkPerFrame);
        const float next = clamp(speed + requested * kPeriod, -kMaxSpeed, kMaxSpeed);
        accel = (next - speed) / kPeriod;
        speed = next;
        return target;
    }

    int plan(float rate, uint16_t (&edges)[17]) {
        const float travel = rate * kPeriod;
        const float total = phase + travel;
        const int count = static_cast<int>(total);
        const int sign = count < 0 ? -1 : 1;
        for (int i = 0; i < std::abs(count); ++i) {
            const float fraction = (sign * (i + 1) - phase) / travel;
            edges[i] = static_cast<uint16_t>(40.f + 3700.f * clamp(fraction, 0.f, 1.f));
        }
        phase = total - count;
        return count;
    }
};
}
