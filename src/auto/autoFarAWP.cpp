#include "auto.h"
#include "lemlib/config.hpp"
#include "motorcontrol.h"

// 仅 autonomous 使用，不得在 opcontrol 循环内调用。
void autoFarAWP(int StopFlag) {


    lemlib::MoveToPoseParams Poseparams;
    lemlib::MoveToPoseSettings Posesettings;
    lemlib::MoveToPointParams params;
    //params.maxAngularSpeed = 0;
    lemlib::MoveToPointSettings settings;
    lemlib::TurnToParams turnParams;
    lemlib::TurnToSettings turnSettings;

    startAutoBackgroundTasks();
    GoForWardCurve(0.4, -34.5, 3000, 5.0f);
    GoForWardCurve(0.6, 1.5, 1200, 1.0f);
    turnSettings.angularPID = lemlib::PID(5.0, 0.0, 0.2);
    lemlib::turnTo(-90_stDeg, 1200_msec, turnParams, turnSettings);
    GoForWardCurve(0.5, -5, 600, 1.0f);
    left_motors.move(-0.2);
	right_motors.move(-0.2);
    pros::delay(200);
    TugglePick.move(127);
    pros::delay(420);
    TugglePick.move(0);



    GoForWardCurve(1.0,8.5,1000,2.0f);        // 新版：Power, Target, FullTime, DecelDist

    liftCmd = {50, 325, 500};
    liftGo = true;
    //TurnCurve(1.0, 90.0, 800, 15.0);  
    turnSettings.angularPID = lemlib::PID(5.0, 0.0, 0.3);
    lemlib::turnTo(0_stDeg, 1200_msec, turnParams, turnSettings);
    
    GoForWardCurve(1.0,6,1000,2.0f); 
    left_motors.move(0.26);
	right_motors.move(0.26);
    pros::delay(200);
    LiftUpDegree(-30, 352, 550);
    pros::delay(100);
    ClawOpen();
    LiftUpDegree(40, 350, 150);
    pros::delay(100);
    lift1.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
	lift2.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
	lift1.brake();
	lift2.brake();
    ClawOpen();
    /////
    left_motors.move(0);
	right_motors.move(0);
    

    GoForWardCurve(0.8, -16, 2000, 5.0f);
    liftCmd = {90, 359, 600};
    liftGo = true;
    if (StopFlag == 1) {
        autoActive = false;
        pros::delay(100);
        return;
    }
    turnSettings.angularPID = lemlib::PID(5.0, 0.0, 0.3);
    lemlib::turnTo(90_stDeg, 1300_msec, turnParams, turnSettings);
    pros::delay(100);
    ClawIntake();
    GoForWardCurve(0.5,7.5,1000,2.0f); 
    ClawClose();
    pros::delay(300);
    ClawStopIntake();
    liftCmd = {65, 314, 700};
    liftGo = true;
    GoForWardCurve(0.8,-4.1,1000,2.0f); 
    turnSettings.angularPID = lemlib::PID(3.3, 0.0, 0.3);
    lemlib::turnTo(0_stDeg, 1000_msec, turnParams, turnSettings);

    GoForWardCurve(1.0,18,1100,9.0f); 
    left_motors.move(0.2);
	right_motors.move(0.2);
    pros::delay(100);
    LiftUpDegree(-35, 352, 580);
    ClawOpen();
    pros::delay(200);
    GoForWardCurve(1.0,-15,1100,9.0f); 
    liftCmd = {91, 359, 400};
    liftGo = true;
    lemlib::turnTo(-112_stDeg, 1000_msec, turnParams, turnSettings);

    if (StopFlag == 2) {
        autoActive = false;
        pros::delay(100);
        return;
    }

    // 后续路线待补充。
    autoActive = false;
    pros::delay(100);
    return;
}
