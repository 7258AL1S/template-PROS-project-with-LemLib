#ifdef __cplusplus
#include "main.h"
#include "motorcontrol.h"
#include "sensor.h"
#include "api.h"
#include "lemlib/lemlib.hpp"
/**
 * You can add C++-only headers here
 */
//#include <iostream>
#endif


#include "auto_common.h"
/**
 * @brief 开局右转
 * @param StopFlag 1->1pin  2->2pin  3->30分  4->AWP  5->30分后衔接AutoSkill
 */
void auto1(int StopFlag);
/**
 * @brief 开局左转
 * @param StopFlag 1->1pin  2->2pin  3->3pin
 */
void auto2(int StopFlag);

// 仅 autonomous 使用：StopFlag 为 1 或 2 时在对应阶段结束后停止。
void autoFarAWP(int StopFlag);
void auto45Begining(int StopFlag);

/**
 * @brief Skill 自动程序入口
 * @param StopFlag 预留给与其他自动程序一致的分段停止参数
 */
void auto_skill(int StopFlag);
