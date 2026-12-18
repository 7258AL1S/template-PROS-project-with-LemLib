#include "auto.h"
#include "lemlib/motions/turnTo.hpp"
#include "motorcontrol.h"

// 仅 autonomous 使用，不得在 opcontrol 循环内调用。
void auto45Begining(int StopFlag) {
    startAutoBackgroundTasks();
    
    lemlib::MoveToPoseParams Poseparams;
    lemlib::MoveToPoseSettings Posesettings;
    lemlib::MoveToPointParams params;
    //params.maxAngularSpeed = 0;
    lemlib::MoveToPointSettings settings;
    lemlib::TurnToParams turnParams;
    lemlib::TurnToSettings turnSettings;
    
    lemlib::TurnToSettings turnSettings45;
    lemlib::TurnToSettings turnSettings90;
    lemlib::TurnToSettings turnSettings135;
    turnSettings45.angularPID = lemlib::PID(4.3, 0.0, 0.4);
    turnSettings90.angularPID = lemlib::PID(5.5, 0.0, 0.3);
    turnSettings135.angularPID = lemlib::PID(6.0, 0.0, 0.4);

    liftCmd = {60, 330, 500};
    liftGo = true;
    GoForWardCurve(1.0,4.5,800,2.0f);
    left_motors.move(0.26);
	right_motors.move(0.26);
    pros::delay(100);
    LiftUpDegree(50, 357, 450);
    LiftUpDegree(26, 354, 150);
    lift1.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
	lift2.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
	lift1.brake();
	lift2.brake();
    pros::delay(170);
    ClawOpen();
    pros::delay(170);
    
    lift1.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
	lift2.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    GoForWardCurve(1.0,-3.53,800,1.0f);
    liftCmd = {90, 359.9, 500};
    liftGo = true;
    ClawIntake();
    lemlib::turnTo(-86_stDeg, 1000_msec, turnParams, turnSettings90);
    GoForWardCurve(0.8,5.0,800,1.0f);
    ClawClose();
    pros::delay(100);
    ClawStopIntake();
    GoForWardCurve(0.8,4.32,900,1.0f);
    lemlib::turnTo(45_stDeg, 1000_msec, turnParams, turnSettings135);
    liftCmd = {70, 329, 500};
    liftGo = true;

    GoForWardCurveIMU(0.9,12,1000,8.0f); 
    left_motors.move(0.2);
    right_motors.move(0.2);
    pros::delay(50);
    LiftUpDegree(50, 354, 580);
    ClawOpen();
    pros::delay(100);
    /////
    left_motors.move(0);
    right_motors.move(0);


    GoForWardCurve(1.0,-9.34,1200,3.0f); ///////
    liftCmd = {70, 359, 650};
    liftGo = true;

    lemlib::turnTo(0_stDeg, 800_msec, turnParams, turnSettings45);
    ClawOpen();
    ClawIntake();
    GoForWardCurve(1.0,20.8,1600,8.5f);
    pros::delay(50);
    ClawClose();
    pros::delay(150);   
    ClawStopIntake();
    liftCmd = {50, 350, 650};
    liftGo = true;
    lemlib::turnTo(-101_stDeg, 950_msec, turnParams, turnSettings90);
    GoArcCurve(1.0,-47_in,2600_msec,-38_in,2_in);
    liftCmd = {90, 359.9, 300};
    liftGo = true;
    left_motors.move(-0.35);
	right_motors.move(-0.35);
    pros::delay(530);
    TugglePick.move(127);
    pros::delay(430);
    TugglePick.move(0);

    GoForWardCurve(1.0,8.0,1000,2.0f);        // 新版：Power, Target, FullTime, DecelDist

    liftCmd = {70, 290, 780};
    liftGo = true;
    //TurnCurve(1.0, 90.0, 800, 15.0);  

    lemlib::turnTo(45_stDeg, 1000_msec, turnParams, turnSettings90);
    
    GoForWardCurve(1.0,6,1000,2.0f); 
    left_motors.move(0.26);
	right_motors.move(0.26);
    pros::delay(100);
    LiftUpDegree(40, 352, 550);
    pros::delay(100);
    ClawOpen();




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
