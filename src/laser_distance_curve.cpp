#include "laser_distance_curve.h"

#include <algorithm>
#include <cmath>

namespace laser_distance_curve {

Controller::Controller(float power, float targetMm)
    : maxPower(std::fabs(power)), target(targetMm) {}

Command Controller::update(std::int32_t distanceMm, double wheelMm, std::uint32_t nowMs) {
    constexpr float kP = 0.006f;      // 功率/mm
    constexpr float kD = 0.0006f;     // 功率/(mm/s)，定位轮前进时激光距离减小
    constexpr float kS = 0.17f;       // 静止时的基础补偿
    constexpr float kFadeSpeed = 200.0f;
    constexpr float kStoppedSpeed = 10.0f;
    constexpr float kArrivalMm = 5.0f;
    constexpr float kRestartMm = 9.0f;
    constexpr float kSettleSpeed = 30.0f;
    constexpr std::uint32_t kSettleMs = 60;
    constexpr std::uint32_t kBoostStepMs = 50;
    constexpr std::uint32_t kBoostTimeoutMs = 300;
    constexpr float kBoostStep = 0.03f;
    constexpr float kMaxBoost = 0.12f;
    constexpr std::int32_t kNoObjectMm = 9999;

    if (!std::isfinite(maxPower) || maxPower <= 0 || !std::isfinite(target) ||
        target <= 0 || target >= kNoObjectMm)
        return {0, CommandState::INVALID_ARGUMENT};
    if (distanceMm <= 0 || distanceMm >= kNoObjectMm || !std::isfinite(wheelMm))
        return {0, CommandState::INVALID_READING};

    // 首拍先刹车采样，避免上一动作留下的速度被当作静止。用实际采样间隔测速。
    if (!lastTime) {
        lastTime = nowMs;
        lastPosition = wheelMm;
        return {0, CommandState::BRAKE};
    }
    const auto dt = nowMs - *lastTime;
    if (!dt) return {0, CommandState::BRAKE};
    const float measured = static_cast<float>((wheelMm - lastPosition) * 1000.0 / dt);
    if (!std::isfinite(measured)) return {0, CommandState::INVALID_READING};
    lastTime = nowMs;
    lastPosition = wheelMm;
    speed = haveSpeed ? 0.5f * speed + 0.5f * measured : measured;
    haveSpeed = true;

    const float error = distanceMm - target;
    const float magnitude = std::fabs(error);
    const float absSpeed = std::fabs(speed);
    // 内窗触发刹车，外窗重新驱动。高速穿过目标时不能提前交给下一段。
    braking = magnitude <= kArrivalMm || (braking && magnitude < kRestartMm);
    if (braking) {
        stoppedSince.reset();
        if (absSpeed > kSettleSpeed) stableSince.reset();
        else if (!stableSince) stableSince = nowMs;
        else if (nowMs - *stableSince >= kSettleMs) return {0, CommandState::ARRIVED};
        return {0, CommandState::BRAKE};
    }
    stableSince.reset();

    float output = kP * error - kD * speed;
    // 只有 PD 要往目标方向驱动时才补偿。反向制动时不能被 kS 抵消。
    const bool driving = output * error > 0;
    float boost = 0;
    if (driving && absSpeed < kStoppedSpeed) {
        if (!stoppedSince) stoppedSince = nowMs;
        const auto elapsed = nowMs - *stoppedSince;
        // 持续不动只短时加力，超时后撤销增强，避免一直顶住障碍物。
        if (elapsed < kBoostTimeoutMs)
            boost = std::min(kMaxBoost, kBoostStep * (elapsed / kBoostStepMs));
    } else {
        stoppedSince.reset();
    }
    if (driving && absSpeed < kFadeSpeed)
        output += std::copysign((kS + boost) * (1 - absSpeed / kFadeSpeed), error);

    const float limit = std::min(1.0f, maxPower);
    return {std::clamp(output, -limit, limit), CommandState::DRIVE};
}

}  // namespace laser_distance_curve
