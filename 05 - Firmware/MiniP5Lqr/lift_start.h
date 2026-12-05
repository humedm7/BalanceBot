#pragma once
#include <cmath>
#include <cstdint>
#include "control.h"

namespace balancebot {

// All times are microseconds on the board's monotonic clock.
struct LiftStart {
    static constexpr int64_t kFlatHoldUs = 1000000;
    static constexpr int64_t kUprightHoldUs = 75000;
    static constexpr float kArmPitchWindow = 2.f * kRad;
    static constexpr float kArmSpinLimit = 25.f * kRad;

    enum Stage { waitFlat, readyToLift, lifting };
    Stage stage = waitFlat;
    int64_t flatSince = -1;
    int64_t uprightSince = -1;

    static bool flatPose(float rawPitch, float commissionedFlatPitch, float gravity, float spin, float sideways) {
        return fabsf(gravity - 1.f) < .08f && fabsf(sideways) < .15f &&
               spin < 6.f * kRad && fabsf(fabsf(rawPitch) - fabsf(commissionedFlatPitch)) <= 12.f * kRad;
    }

    static bool uprightPose(float pitchError, float rawAgreement, float gravity, float spin, float sideways) {
        return fabsf(gravity - 1.f) < .08f && fabsf(sideways) < .15f &&
               fabsf(pitchError) <= kArmPitchWindow && fabsf(rawAgreement) <= 3.f * kRad &&
               spin <= kArmSpinLimit;
    }

    bool update(int64_t now, bool allowed, bool usable, bool flat, bool upright) {
        if (!allowed) {
            *this = {};
            return false;
        }
        // A missed or clipped sample breaks a hold without discarding a completed flat hold.
        if (!usable) {
            flatSince = uprightSince = -1;
            return false;
        }
        if (flat) {
            if (stage == lifting) *this = {};
            if (flatSince < 0) flatSince = now;
            if (now - flatSince >= kFlatHoldUs) stage = readyToLift;
            return false;
        }
        flatSince = -1;
        if (stage == waitFlat) return false;
        stage = lifting;
        if (!upright) uprightSince = -1;
        else if (uprightSince < 0) uprightSince = now;
        return uprightSince >= 0 && now - uprightSince >= kUprightHoldUs;
    }
};
}
