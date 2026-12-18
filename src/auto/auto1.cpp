#include "auto.h"
#include "lemlib/config.hpp"
#include "motorcontrol.h"


void auto1(int StopFlag) {

    startAutoBackgroundTasks();

    Claw_Rot.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    Claw_Rot.brake();
    Claw_return.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    Claw_return.brake();

    TugglePick.move(127);
    pros::delay(400);
    TugglePick.move(0);
    

   // left_motors.setBrakeMode(lemlib::BrakeMode::COAST);
   // right_motors.setBrakeMode(lemlib::BrakeMode::COAST);
   // pros::delay(100000);
    // === 运动参数 ===
    LiftPID pid = {0.03f, 0.0f, 0.0f};
    LiftPID pidShort = {0.25f, 0.0f, 2.1f};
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
    turnSettings45.angularPID = lemlib::PID(4.8, 0.0, 0.35);
    turnSettings90.angularPID = lemlib::PID(5.0, 0.0, 0.45);
    turnSettings135.angularPID = lemlib::PID(5.7, 0.0, 0.5);

   
////////技能赛的数值是6.5，场地赛的应该6.3。因为场地赛6.5第一步走多了。
    // GoForWard(1.0,-10.3,1000,pid);            // 旧版
    GoForWardCurve(1.0,7.3,1200,2.0f);        // 新版：Power, Target, FullTime, DecelDist



    liftCmd = {50, 325, 500};
    liftGo = true;
    //TurnCurve(1.0, 90.0, 800, 15.0);  
    turnSettings.angularPID = lemlib::PID(1.63, 0.0, 0.13);
    lemlib::turnTo(-90_stDeg, 900_msec, turnParams, turnSettings90);
    GoForWardCurve(1.0,4.5,1000,1.0f); 
    left_motors.move(0.3);
	right_motors.move(0.3);
    LiftUpDegree(-29, 350, 550);
    
    pros::delay(10);
    lift1.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
	lift2.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
	lift1.brake();
	lift2.brake();
    ClawOpen();
    //LiftUpDegree(30, 346, 250);
    pros::delay(100);
    /////

    GoForWardCurve(1.0,-9.47,1000,2.0f);
 

    if(StopFlag == 1){
        // 通知后台任务（autoSubsystems/debugTask）退出，避免进入手动阶段后仍在轮询/刷屏
        autoActive = false;
        pros::delay(100);
        return;
    }

    turnSettings.angularPID = lemlib::PID(2.5, 0.0, 0.1);
    lemlib::turnTo(-45_stDeg, 900_msec, turnParams, turnSettings45);
    liftCmd = {-60, 359, 500};
    liftGo = true;



    ClawOpen();
    ClawIntake();
    GoForWardCurveIMU(1.0,21.1,1600,3.0f);
    pros::delay(50);
    ClawClose();
    pros::delay(150);   
    ClawStopIntake();
    liftCmd = {55, 344, 320};
    liftGo = true;
    GoForWardCurve(1.0,2.7,700,1.0f);

    turnSettings.angularPID = lemlib::PID(1.5, 0.0, 0.12);
    lemlib::turnTo(-180_stDeg, 1100_msec, turnParams, turnSettings135);
    
    liftCmd = {55, 330, 450};
    liftGo = true;
    GoForWardCurveIMU(0.9,10.3,1000,1.0f); 
    left_motors.move(0.25);
	right_motors.move(0.25);
    LiftUpDegree(40, 352, 450);

    

    lift1.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
	lift2.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
	lift1.brake();
	lift2.brake();
    ClawOpen();
    pros::delay(100);

    /////
    left_motors.move(0);
	right_motors.move(0);
//原来7.9
    GoForWardCurve(1.0,-10.0,1200,2.0f); ///////
    liftCmd = {-70, 359, 650};
    liftGo = true;

    if(StopFlag == 2){
        ClawClose();
        // 通知后台任务（autoSubsystems/debugTask）退出，避免进入手动阶段后仍在轮询/刷屏
        autoActive = false;
        pros::delay(100);
        return;
    }
    left_motors.brake();
	right_motors.brake();
    pros::delay(100);
    turnSettings.angularPID = lemlib::PID(2.5, 0.0, 0.1);
    lemlib::turnTo(-135_stDeg, 1000_msec, turnParams, turnSettings45);
    ClawOpen();
    ClawIntake();
    GoForWardCurve(1.0,20.6,1600,3.0f);
    pros::delay(50);
    ClawClose();
    pros::delay(150);   
    ClawStopIntake();
    liftCmd = {70, 305, 1000};
    liftGo = true;
    if(StopFlag == 3 || StopFlag == 5){//30分；5用于继续衔接AutoSkill
        GoForWardCurve(1.0,2.6,780,1.0f);
        //liftCmd = {60, 300, 400};
        //liftGo = true;
        turnSettings.angularPID = lemlib::PID(1.7, 0.0, 0.12);
        
        lemlib::turnTo(90_stDeg, 900_msec, turnParams, turnSettings135);
        pros::delay(100);
        liftCmd = {100, 300, 400};
        liftGo = true;
        GoForWardCurveIMU(0.9,7.5,1000,1.0f); 
        left_motors.move(0.2);
        right_motors.move(0.2);
        LiftUpDegree(50, 345, 500);

        
        ClawOpen();
        pros::delay(100);

        /////
        left_motors.move(0);
        right_motors.move(0);
        if (StopFlag == 3) {
            GoForWardCurve(1.0,-7.3,1000,3.9f);
            ClawClose();
        }
  
    

        
    } else if(StopFlag == 4){//AWP
        pros::delay(100);
        GoForWardCurve(1.0,-16.5,1600,2.5f);
        turnSettings.angularPID = lemlib::PID(1.7, 0.0, 0.1);
        lemlib::turnTo(116.57_stDeg, 1100_msec, turnParams, turnSettings90);
        liftCmd = {65, 317, 600};
        liftGo = true;
        GoForWardCurveIMU(1.0,28,2100,3.0f);
        //GoForWardCurve(1.0,35,2500,8.0f);
        left_motors.move(0.3);
        right_motors.move(0.3);
        pros::delay(310);
        LiftUpDegree(50, 345, 750);

        lift1.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
        lift2.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
        lift1.brake();
        lift2.brake();
        ClawOpen();
        pros::delay(100);
        left_motors.move(0);
        right_motors.move(0);
        GoForWardCurve(1.0,-3,1000,1.5f); 
        ClawClose();

    } else if (StopFlag == 6) {//最吃队友的awp
        //转到0度，放得分物
        GoForWardCurve(1.0,4.6,780,1.0f);
        //liftCmd = {60, 300, 400};
        //liftGo = true;
        turnSettings.angularPID = lemlib::PID(1.63, 0.0, 0.12);
        
        lemlib::turnTo(0_stDeg, 1000_msec, turnParams, turnSettings135);
        pros::delay(1000);
        liftCmd = {100, 305, 400};
        liftGo = true;
        GoForWardCurveIMU(0.9,11.4,1000,8.0f); 
        left_motors.move(0.2);
        right_motors.move(0.2);
        LiftUpDegree(40, 352, 1000);

        
        ClawOpen();
        pros::delay(100);

        /////
        left_motors.move(0);
        right_motors.move(0);
        return;
    }   
    if (StopFlag == 5) {
        // AutoSkill 将继续使用当前后台任务，并在完整路线结束后统一关闭。
        return;
    }

    // 通知后台任务（autoSubsystems/debugTask）退出，避免进入手动阶段后仍在轮询/刷屏
    autoActive = false;
    pros::delay(100);
    return;

/*
    ClawUP = true;
    clawGo = true;
    GoForWard(1.0,10.5,2000,pid);
    LiftUpDegree(-30, 359, 500);
    ClawOpen();
    pros::delay(60);
    GoForWard(1.0,-4.2,1200,pidShort);
    turnSettings.angularPID = lemlib::PID(1.13, 0.0, 0.06);
    lemlib::turnTo(135_stDeg, 800_msec, turnParams, turnSettings);
    liftCmd = {-80, 359, 600};
    liftGo = true;
    GoForWard(1.0,5.1,1200,pidShort);//
    ClawClose();
    liftCmd = {60, 320, 600};
    liftGo = true;
    GoForWard(1.0,9.7,1500,pid);
    turnSettings.angularPID = lemlib::PID(0.99, 0.0, 0.06);
    lemlib::turnTo(0_stDeg, 800_msec, turnParams, turnSettings);
    liftCmd = {60, 320, 250};
    liftGo = true;
    GoForWard(1.0,14,1000,pid);
    LiftUpDegree(-25, 359, 480);
    ClawOpen();
    pros::delay(60);
    GoForWard(1.0,-13.5,2000,pid);
    turnSettings.angularPID = lemlib::PID(1.52, 0.0, 0.04);
    lemlib::turnTo(45_stDeg, 800_msec, turnParams, turnSettings);
    liftCmd = {-50, 359, 600};
    liftGo = true;
    GoForWard(1.0,22.4,2200,pid);
    ClawClose();
    pros::delay(40);
    liftCmd = {60, 300, 800};
    liftGo = true;
    GoForWard(1.0,-22.3,2200,pid);

    //(Cpy)
    liftCmd = {80, 310, 600};
    liftGo = true;
    turnSettings.angularPID = lemlib::PID(1.5, 0.0, 0.04);
    lemlib::turnTo(0_stDeg, 900_msec, turnParams, turnSettings);
    liftCmd = {70, 310, 340};
    liftGo = true;
    GoForWard(1.0,12.7,2000,pid);
    LiftUpDegree(-50, 330, 540);
    ClawOpen();
    pros::delay(60);
    //
    GoForWard(1.0,-32.5,120,pid);
    xMacroGo = true;  // 触发 X 键宏（归位+降底）
    turnSettings.angularPID = lemlib::PID(1.52, 0.0, 0.04);
    lemlib::turnTo(45_stDeg, 800_msec, turnParams, turnSettings);
    GoForWard(1.0,-30,800,pid);
    // 等后台 task 完成所有阻塞操作后再通知退出
    while (autoBusy) { pros::delay(10); }
    autoActive = false;
    pros::delay(100);
    return;
    

    





    

    params.reversed = true;
    lemlib::moveToPoint({-12.7_in, -3_in}, 850_msec, params, settings);
    liftCmd = {-33, 360, 500};
    liftGo = true;
    turnSettings.angularPID = lemlib::PID(1.16, 0.0, 0.04);
    lemlib::turnTo(135_stDeg, 900_msec, turnParams, turnSettings);

  
    params.reversed = false;
    //lemlib::moveToPose({-25.7_in, 13_in, 135_stDeg}, 2000_msec, Poseparams, Posesettings);
    lemlib::moveToPoint({-29.1_in, 13.4_in}, 1100_msec, params, settings);
    //-27.3,14.3
    ClawClose();
    pros::delay(50);
    liftCmd = {75, 305, 900};
    liftGo = true;
    params.reversed = true;
    lemlib::moveToPoint({-24.5_in, 8.8_in}, 1000_msec, params, settings);
    turnSettings.angularPID = lemlib::PID(1.05, 0.0, 0.068);
    lemlib::turnTo(45_stDeg, 800_msec, turnParams, turnSettings);
    params.reversed = false;
    lemlib::moveToPoint({-19.5_in, 13.8_in}, 700_msec, params, settings);
    LiftUpDegree(-37, 360, 400);
    ClawOpen();
    pros::delay(50);
    params.reversed = true;
    lemlib::moveToPoint({-24.5_in, 8.8_in}, 800_msec, params, settings);
    lemlib::turnTo(135_stDeg, 800_msec, turnParams, turnSettings);
    liftCmd = {-40, 360, 600};
    liftGo = true;
    
    params.reversed = false;
    lemlib::moveToPoint({-34.1_in, 18.4_in}, 800_msec, params, settings);

    turnSettings.angularPID = lemlib::PID(1.05, 0.0, 0.06);
    lemlib::turnTo(45_stDeg, 800_msec, turnParams, turnSettings);
    */
}
