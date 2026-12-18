#pragma once

#include <cstdint>
#include <optional>

namespace laser_distance_curve {

enum class CommandState {
    DRIVE,
    BRAKE,  // 暂停驱动，下一拍仍需更新
    ARRIVED,
    INVALID_READING,
    INVALID_ARGUMENT,
};

struct Command {
    float power;
    CommandState state;
};

// 每段直行单独创建；不复位定位轮，不跨段保留速度或起步补偿。
class Controller {
public:
    Controller(float power, float targetMm);
    // wheelMm 为纵向定位轮累计位置，前进为正。每拍只更新一次，不等待。
    Command update(std::int32_t distanceMm, double wheelMm, std::uint32_t nowMs);

private:
    float maxPower;
    float target;
    double lastPosition = 0;
    std::optional<std::uint32_t> lastTime;
    float speed = 0;
    bool haveSpeed = false;
    bool braking = false;
    std::optional<std::uint32_t> stableSince;
    std::optional<std::uint32_t> stoppedSince;
};

}  // namespace laser_distance_curve
