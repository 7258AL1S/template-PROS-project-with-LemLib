#include "main.h"
#include "motorcontrol.h"
#include "sensor.h"
#include "api.h"
#include "lemlib/lemlib.hpp"
#include "auto.h"

/**
 * @brief LLEMU 中央按钮的回调函数
 *
 * 当此回调被触发时，将第 2 行 LCD 文本在 "I was pressed!" 和空白之间切换。
 */
void on_center_button() {
	static bool pressed = false;
	pressed = !pressed;
	if (pressed) {
		pros::lcd::set_text(2, "I was pressed!");
	} else {
		pros::lcd::clear_line(2);
	}
}

int auton = 1; // 选择自动程序（1=Auto1 Right，2=Auto2 Left）
void selectAuton();


/**
 * 运行初始化代码，在程序启动后立即执行。
 *
 * 初始化期间所有其他竞赛模式被阻塞；建议执行时间控制在数秒内。
 */
void initialize() {
	pros::lcd::initialize();
	pros::lcd::set_text(1, "AL-1S");

	pros::lcd::register_btn1_cb(on_center_button);
	left_motors.setBrakeMode(lemlib::BrakeMode::COAST);
	right_motors.setBrakeMode(lemlib::BrakeMode::COAST);
	SetFrontLaserDistanceReader([]() { return frontLaser.get_distance(); });
	Piston_pitch45.set_value(false);  // 缩回：夹子竖直
	selectAuton();
	lemLibInit(); // 初始化 LemLib（IMU 校准 + 里程计启动）
}

/**
 * 在机器人被禁用时运行（竞赛模式中 autonomous 或 opcontrol 之后）。
 * 当机器人被重新启用时，此 task 将退出。
 */
void disabled() {}

// 自动名称表，索引 0 对应 auton=1
constexpr int kAutonCount = 10;
const char* const kAutonNames[kAutonCount] = {
    "Auto1 近场30分",
    "Auto2 远场30分",
	"Auto3 近场20分",
    "Auto4 远场20分推",
	"Auto5 近场10分",
    "Auto6 远场10分",
	"Auto7 近场AWP",
    "Auto8 +技吧物业",
    "Auto9 近场吃队友AW",
	"Auto10 45度开AW"


};

// 手柄选择自动程序：左/右切换，A 确认
void selectAuton() {
    pros::Controller master(pros::E_CONTROLLER_MASTER);

    int selected = (auton >= 1 && auton <= kAutonCount) ? (auton - 1) : 0;
    bool lastLeft  = false;
    bool lastRight = false;
    bool lastA     = false;
    int displayed  = -1;

    while (true) {
        int left  = master.get_digital(DIGITAL_LEFT);
        int right = master.get_digital(DIGITAL_RIGHT);
        int a     = master.get_digital(DIGITAL_A);

        if (!lastLeft && left) {
            selected = (selected + kAutonCount - 1) % kAutonCount;
        }
        if (!lastRight && right) {
            selected = (selected + 1) % kAutonCount;
        }
        if (!lastA && a) {
            auton = selected + 1;
            // A 确认后，在名称后显示 OK，2 秒后清空手柄文字
            master.clear_line(0);
            pros::delay(100);
            master.print(0, 0, "%s OK", kAutonNames[selected]);
            pros::delay(2000);
            master.clear();
            break;
        }

        lastLeft  = left;
        lastRight = right;
        lastA     = a;

        if (displayed != selected) {
            // 控制器屏幕更新较慢，清屏后需要留出发送时间再写入新名称。
            master.clear_line(0);
            pros::delay(100);
            master.set_text(0, 0, kAutonNames[selected]);

            // 提示文字只在首次显示时写入，避免每次切换都占用控制器通信。
            if (displayed == -1) {
                pros::delay(100);
                master.set_text(1, 0, "<L/R> switch");
                pros::delay(100);
                master.set_text(2, 0, "A = Confirm");
            }
            displayed = selected;
        }

        pros::delay(20);
    }
}

/**
 * 在 initialize() 之后、autonomous 之前运行（仅竞赛模式）。
 * 用于竞赛特定初始化，如 LCD 自动选择器。
 *
 * 机器人被启用并进入 autonomous 或 opcontrol 时，此 task 退出。
 */
void competition_initialize() {
}



/**
 * 运行用户自动代码。此函数在独立 task 中以默认优先级和栈大小启动，
 * 每当机器人通过 FMS 或 VEX 竞赛开关在自动模式下被启用时调用。
 * 也可在 initialize 或 opcontrol 中调用以进行非竞赛测试。
 *
 * 如果机器人被禁用或通信中断，autonomous task 将被停止。
 * 重新启用将重启 task，而非从中断处恢复。
 */
void autonomous() {
	// 自动阶段统一使用 BRAKE；手动阶段入口会恢复 COAST。
	left_motors.setBrakeMode(lemlib::BrakeMode::BRAKE);
	right_motors.setBrakeMode(lemlib::BrakeMode::BRAKE);
	switch (auton) {
		case 1:
			auto1(3);
			break;
		case 2:
			auto2(3);
			break;
		case 3:
			auto1(2);
			break;
		case 4:
			autoFarAWP(2);
			break;
		case 5:
			auto1(1);
			break;
		case 6:
			auto2(1);
			break;
		case 7:
			auto1(4);
			break;
		case 8:
			auto_skill(3);
			break;
		case 9:
			auto1(6);
			break;
		case 10:
			auto45Begining(1);
			break;
		default:
			break;
	}
}

/**
 * 运行操作手控代码。此函数在独立 task 中以默认优先级和栈大小启动，
 * 每当机器人通过 FMS 或 VEX 竞赛开关在手动模式下被启用时调用。
 *
 * 如未连接竞赛控制，此函数将在 initialize() 之后立即运行。
 *
 * 如果机器人被禁用或通信中断，opcontrol task 将被停止。
 * 重新启用将重启 task，而非从中断处恢复。
 */
void opcontrol() {
	ResetClawDownControl();
	pros::Controller master(pros::E_CONTROLLER_MASTER);
	TugglePistonControl(false, false, master.get_digital(DIGITAL_DOWN), true);
	left_motors.setBrakeMode(lemlib::BrakeMode::COAST);
	right_motors.setBrakeMode(lemlib::BrakeMode::COAST);
//	left_motors.move(0);
//	right_motors.move(0);
	// 重置升降和夹爪水机状态，清除 autonomous 残留
	lift1.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
	lift2.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
	Claw.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
	Claw_Rot.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
	Claw_return.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
	//lift1.move(0);
	//lift2.move(0);
//	Claw.move(0);
//	Claw_Rot.move(0);
//	Claw_return.move(0);


	while (true) {
		int dir   = master.get_analog(ANALOG_LEFT_Y);
		int turn  = master.get_analog(ANALOG_LEFT_X);
		int chR_Y = master.get_analog(ANALOG_RIGHT_Y);
		int BtnL1 = master.get_digital(DIGITAL_L1);
		int BtnL2 = master.get_digital(DIGITAL_L2);
		int BtnR1 = master.get_digital(DIGITAL_R1);
		int BtnR2 = master.get_digital(DIGITAL_R2);
		int BtnA = master.get_digital(DIGITAL_A);
		int BtnX = master.get_digital(DIGITAL_X);
		int BtnB  = master.get_digital(DIGITAL_B);
		int BtnY  = master.get_digital(DIGITAL_Y);
		int BtnUp = master.get_digital(DIGITAL_UP);
		int BtnDown = master.get_digital(DIGITAL_DOWN);
		int BtnRight = master.get_digital(DIGITAL_RIGHT);

		if (!ChassisLock(BtnRight)) {//底盘锁
			drive(dir, turn);
		}


		TugglePistonControl(BtnB, BtnY, BtnDown);  // Down 切换常伸出，否则 A/Y 按住控制
		PickControl(BtnX);    // X 键按住驱动拨片电机
/*		
		// 半自动宏
		static bool clawAt90 = false;
		static bool aWasActive = false;
		bool aActive = a_macro(BtnA, clawAt90);
		if (aWasActive && !aActive) { clawAt90 = true; }
		aWasActive = aActive;

		static bool xWasActive = false;
		bool xActive = x_macro(BtnX);
		if (xWasActive && !xActive) { clawAt90 = false; }
		xWasActive = xActive;
*/
		bool anyMacro = 0;
		bool clawAt45 = ClawPitch45(BtnA);

		// 升降（tuggle 激活时抑制升降输入，宏激活时由宏内部控制）
		if (!anyMacro) {
			//Lift_simple(tuggleActive ? 0 : chR_Y, clawAt45);
			Lift_simple(chR_Y, clawAt45);
		}

		//爪子Intake
		ClawControl(BtnR1, BtnR2, BtnL1);

		ClawDownControl(BtnL2, 0, 0);
		//if(BtnL2) ClawDownOpen();
		//else ClawDownClose();
		/*
		// 俯仰轴旋转（宏激活时跳过）
		if (!anyMacro) {
			static bool bPrev = false;
			bool bRising = (!bPrev && BtnB);
			bPrev = BtnB;
			if (bRising) clawAt90 = !clawAt90;
			turn_claw(clawAt90);
		}

		// 滚转轴（L2，不受宏影响）
		Claw_Return180_time(BtnL2);

*/
		pros::delay(20);
	}
}
