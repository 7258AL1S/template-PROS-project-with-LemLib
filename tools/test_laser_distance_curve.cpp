#include "laser_distance_curve.h"

#include <cassert>
#include <cmath>
#include <limits>
#include <initializer_list>

using laser_distance_curve::Controller;
using laser_distance_curve::CommandState;

namespace {

// 用简单的一阶底盘模型回放技能赛往返。只检查闭环收敛，不代表实车参数。
void checkApproach(int start, int target, float speedAtFullPower) {
    Controller control(0.8f, target);
    float position = 0, speed = 0;
    for (unsigned t = 0; t < 1100; t += 10) {
        auto cmd = control.update(std::lround(start - position), position, t);
        assert(std::fabs(cmd.power) <= 0.8f);
        if (cmd.state == CommandState::ARRIVED) {
            assert(std::fabs(start - position - target) < 9 && std::fabs(speed) <= 30);
            return;
        }
        assert(cmd.state == CommandState::DRIVE || cmd.state == CommandState::BRAKE);
        if (std::fabs(speed) < 8 && std::fabs(cmd.power) < 0.13f) speed = 0;
        else speed += (cmd.power * speedAtFullPower - speed) * 10 /
                      (cmd.state == CommandState::BRAKE ? 67 : 130);
        position += speed * 0.01f;
    }
    assert(false && "approach timed out");
}

}  // namespace

int main() {
    // 第一拍采样，下一拍按实测速度给力，不能把带速入场当静止起步。
    Controller forward(0.8f, 172), reverse(0.8f, 172);
    assert(forward.update(192, 0, 0).state == CommandState::BRAKE);
    reverse.update(152, 0, 0);
    const float launch = forward.update(192, 0, 10).power;
    assert(launch >= 0.17f && reverse.update(152, 0, 10).power == -launch);
    assert(forward.update(192, 0, 110).power > launch);
    assert(forward.update(192, 0, 350).power == launch);
    Controller rolling(0.8f, 172);
    rolling.update(200, 0, 0);
    assert(rolling.update(192, 8, 10).power < 0);
    Controller limited(0.1f, 172);
    limited.update(180, 0, 0);
    assert(limited.update(180, 0, 10).power == 0.1f);

    // 进入窗口后仍监测漂移，滑出外窗必须倒车，稳定计时重新开始。
    Controller drift(0.8f, 172);
    drift.update(182, 0, 0);
    assert(drift.update(172, 10, 10).state == CommandState::BRAKE);
    assert(drift.update(165, 17, 70).state == CommandState::BRAKE);
    assert(drift.update(162, 20, 80).power < 0);
    Controller settle(0.8f, 172);
    settle.update(172, 0, 0);
    for (unsigned t = 10; t < 70; t += 10)
        assert(settle.update(172, 0, t).state == CommandState::BRAKE);
    assert(settle.update(172, 0, 70).state == CommandState::ARRIVED);
    Controller moving(0.8f, 172);
    for (unsigned t = 0; t <= 100; t += 10)
        assert(moving.update(172, t / 10, t).state == CommandState::BRAKE);

    for (int bad : {0, -1, 9999, std::numeric_limits<int>::max()})
        assert(forward.update(bad, 0, 400).state == CommandState::INVALID_READING);
    assert(forward.update(180, INFINITY, 400).state == CommandState::INVALID_READING);
    assert(Controller(NAN, 172).update(180, 0, 0).state == CommandState::INVALID_ARGUMENT);
    assert(Controller(1, 0).update(180, 0, 0).state == CommandState::INVALID_ARGUMENT);
    for (float speed : {850.f, 1200.f, 1800.f}) {
        checkApproach(364, 172, speed);
        checkApproach(172, 364, speed);
        checkApproach(182, 172, speed);
        checkApproach(152, 172, speed);
    }
    return 0;
}
