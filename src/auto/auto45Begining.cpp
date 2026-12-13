#include "auto.h"

// 仅 autonomous 使用，不得在 opcontrol 循环内调用。
void auto45Begining(int StopFlag) {
    startAutoBackgroundTasks();

    // 第一阶段路线待补充。
    if (StopFlag == 1) {
        autoActive = false;
        pros::delay(100);
        return;
    }

    // 第二阶段路线待补充。
    if (StopFlag == 2) {
        autoActive = false;
        pros::delay(100);
        return;
    }

    // 后续路线待补充。
    autoActive = false;
    pros::delay(100);
}
