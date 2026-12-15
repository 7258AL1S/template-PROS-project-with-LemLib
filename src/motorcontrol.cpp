#include "main.h"
#include "laser_distance_curve.h"
#include "motorcontrol.h"
#include "sensor.h"
#include <algorithm>
#include <cmath>
#include "lemlib/config.hpp"
#include "lemlib/util.hpp"
#include "lemlib/tracking/TrackingWheelOdom.hpp"
#include "hardware/IMU/V5InertialSensor.hpp"
#include "hardware/Encoder/V5RotationSensor.hpp"




// ============================================================
// 六段 PID 参数（上升 3 段 + 下降 3 段）
// ============================================================
static const LiftPID LIFT_UP_1   = {4.0f, 0.0f, 10.0f};  // 上升·底段：起步大力但抑制震动
static const LiftPID LIFT_UP_2   = {2.5f, 0.0f, 12.0f};  // 上升·中段：匀速低震荡
static const LiftPID LIFT_UP_3   = {1.5f, 0.0f, 10.0f};  // 上升·顶段：低P低D防止顶端震荡
static const LiftPID LIFT_DOWN_1 = {2.0f, 0.0f, 22.0f};  // 下降·顶段：重力辅助，P小
static const LiftPID LIFT_DOWN_2 = {2.0f, 0.0f, 24.0f};  // 下降·中段
static const LiftPID LIFT_DOWN_3 = {1.5f, 0.0f, 26.0f};  // 下降·底段：接近底部缓停

// ============================================================
// Lift() — 升降机构控制（六段式 PID）
// ============================================================
float Lift_pid(int joystickValue) {
	static float lift_target  = 0;        // 目标角度
	static bool  target_init  = false;    // 首次初始化标志
	static float last_err[6]  = {0};      // 六段各自的 lastError
	static float acc_err[6]   = {0};      // 六段各自的积分

	// PROS Rotation 传感器返回厘度（centidegrees），除以 100 得到度
	float currentAngle = liftRotation.get_angle() / 100.0f;

	// === 首次上电：锁定当前位置为 target，避免猛冲 ===
	if (!target_init) {
		lift_target = currentAngle;
		// 当前位置在不可达区间 (0, 267) 时，夹到最近边界
		if (lift_target > 0.0f && lift_target < 267.0f) {
			lift_target = (lift_target < 133.5f) ? 0.0f : 267.0f;
		}
		target_init = true;
	}

	// === 摇杆调整 target ===
	// 正摇杆 → 上升（编码器减小）  → target 减小
	// 负摇杆 → 下降（编码器增大）  → target 增大
	const float increment = 0.003f; // 基础增量（0.03→0.003，10 倍精度提升）

	// 粘性边界：到顶或到底时推杆无效
	const bool atTop    = (lift_target == 267.0f);
	const bool atBottom = (lift_target == 0.0f);
	if (!(atTop && joystickValue > 10) && !(atBottom && joystickValue < -10)) {
		lift_target -= increment * joystickValue;
	}

	// target 归一化到 [0, 360)
	lift_target = std::fmod(lift_target, 360.0f);
	if (lift_target < 0.0f) lift_target += 360.0f;

	// 机械限位：可达范围 0° 和 [267°, 359°]
	if (lift_target > 0.0f && lift_target < 267.0f) {
		lift_target = (lift_target < 133.5f) ? 0.0f : 267.0f;
	} else if (lift_target >= 359.0f) {
		lift_target = 359.0f;
	}

	// === 计算误差 + 角度环绕修正（取最短路径） ===
	float err = lift_target - currentAngle;
	if (err > 180.0f)  err -= 360.0f;
	if (err < -180.0f) err += 360.0f;

	// === 当前段号 ===
	// 总行程 93°（底 0° ← 359°...267° 顶），每段 31°
	// distFromBottom = 0(底) ~ 93(顶)
	float distFromBottom = (currentAngle >= 267.0f) ? (360.0f - currentAngle) : 0.0f;
	int seg = static_cast<int>(distFromBottom / 31.0f);
	if (seg < 0) seg = 0;
	if (seg > 2) seg = 2;

	// === PID 计算 ===
	float out;
	if (err < 0.0f) {
		// ====== 上升：段 0(底)→段 1(中)→段 2(顶)，PID 索引 0,1,2 ======
		const int idx = seg;
		acc_err[3] = acc_err[4] = acc_err[5] = 0.0f; // 清零下降积分

		if (std::fabs(err) < 30.0f) acc_err[idx] += err;
		else                        acc_err[idx] = 0.0f;

		const LiftPID* upPids[3] = {&LIFT_UP_1, &LIFT_UP_2, &LIFT_UP_3};
		out = upPids[idx]->output(err, last_err[idx], acc_err[idx]);
		last_err[idx] = err;
	} else {
		// ====== 下降：段 2(顶)→段 1(中)→段 0(底)，PID 索引 5,4,3 ======
		const int idx = 3 + seg; // seg 0(底)→3, 1(中)→4, 2(顶)→5
		acc_err[0] = acc_err[1] = acc_err[2] = 0.0f; // 清零上升积分

		if (std::fabs(err) < 30.0f) acc_err[idx] += err;
		else                        acc_err[idx] = 0.0f;

		// 下降方向 PID：seg 0→底(DOWN_3), 1→中(DOWN_2), 2→顶(DOWN_1)
		const LiftPID* downPids[3] = {&LIFT_DOWN_3, &LIFT_DOWN_2, &LIFT_DOWN_1};
		out = downPids[seg]->output(err, last_err[idx], acc_err[idx]);
		last_err[idx] = err;

		// 接近底部平滑减速
		if (distFromBottom < 15.0f) {
			const float ratio = distFromBottom / 15.0f;
			const float scale = 0.4f + 0.6f * ratio;
			out *= scale * 1.4f;
		}
	}

	// === 输出限幅 ===
	const float maxOut = 100.0f;
	if (out >  maxOut) out =  maxOut;
	if (out < -maxOut) out = -maxOut;

	// === 死区 + 驱动电机 ===
	if (std::fabs(err) < 1.4f && std::fabs(out) < 17.0f) {
		// 已到位 → HOLD 锁死
		lift1.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
		lift2.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
		lift1.move(0);
		lift2.move(0);
	} else {
		// VEXcode: 0.128 * out (伏特) → PROS: out * 128 (毫伏)
		lift1.move_voltage(static_cast<int32_t>(out * 128));
		lift2.move_voltage(static_cast<int32_t>(out * 128));
	}

	// 调试输出
	pros::lcd::print(2, "out: %.2f", out);

	return lift_target;
}




//无PID控制的简化LiftControl
void Lift_simple(int joystickValue, bool clawAt45) {
	// 读取当前升降角度（PROS Rotation 返回厘度，÷100 转度）
	float currentAngle = liftRotation.get_angle() / 100.0f;
	const bool atBottom = (currentAngle >= 343.0f || currentAngle <= 8.0f);
	const bool liftUpRequested = (joystickValue > 25);
	const bool canAdsorb = !clawAt45 && atBottom;
	static bool adsorptionCancelled = false;

	// 上推后保持取消，直到升降离开底部区间；再次降到底时才重新吸附。
	if (!canAdsorb) adsorptionCancelled = false;
	else if (liftUpRequested) adsorptionCancelled = true;
	const bool adsorptionActive = canAdsorb && !adsorptionCancelled;

	// 仅下降时接近底部 ±8°（含 359→0 环绕）：减速防撞底
	if (joystickValue < 0 && atBottom) {
		joystickValue = static_cast<int>(joystickValue * 0.3f);
	}

	// ============================================================
	// 软刹车：松开摇杆后 150ms 内功率线性缓降到 0，再 HOLD 锁死
	// ============================================================
	static float     rampTargetPower = 0;       // 缓降起点功率
	static uint32_t  rampStartTime   = 0;       // 缓降开始时间戳
	static bool      ramping          = false;   // 是否正在缓降
	constexpr uint32_t kRampMs = 300;            // 缓降时长（毫秒）
	constexpr int kAdsorptionPower = 16;          // 自动吸附功率：可调区间0-93
	constexpr int32_t kAdsorptionVoltageMv = -kAdsorptionPower * 128;

	if (adsorptionActive) {
		// 使用恒定电压顶住底部，避免速度控制在堵转状态下反复报警。
		lift1.move_voltage(kAdsorptionVoltageMv);
		lift2.move_voltage(kAdsorptionVoltageMv);
		rampTargetPower = 0;
		ramping = false;
	} else if (joystickValue > 25 || joystickValue < -25) {
		// ———— 摇杆活动区：正常驱动 ————
		float power = joystickValue * 0.8f;
		lift1.move(power);
		lift2.move(power);

		rampTargetPower = power;  // 记录当前功率，作为下次缓降起点
		ramping = false;
	} else {
		// ———— 摇杆死区：启动/继续缓降 ————
		if (!ramping) {
			ramping = true;
			rampStartTime = pros::millis();
		}

		uint32_t elapsed = pros::millis() - rampStartTime;
		if (elapsed < kRampMs) {
			// 线性缓降：rampTargetPower → 0
			/*
			float t = static_cast<float>(elapsed) / kRampMs;
			float power = rampTargetPower * (1.0f - t);
			lift1.move(power);
			lift2.move(power);
			*/
			lift1.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
			lift2.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
			lift1.brake();
			lift2.brake();
		} else {
			// 缓降完成 → HOLD 锁死
			lift1.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
			lift2.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
			lift1.brake();
			lift2.brake();
		}
	}
}


void Lift(float Power){
	static uint32_t zeroStartTime = 0;
	static bool     wasPowered    = false;

	if(Power == 0){
		if (wasPowered) {
			zeroStartTime = pros::millis();
			wasPowered = false;
		}

		uint32_t elapsed = pros::millis() - zeroStartTime;
		if (elapsed < 0) {
			// 前 150ms：BRAKE 模式（电阻制动，快速减速）
			lift1.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
			lift2.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
			lift1.brake();
			lift2.brake();
		} else {
			// 150ms 后：HOLD 模式（主动锁死位置）
			lift1.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
			lift2.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
			lift1.brake();
			lift2.brake();
		}
	}
	else{
		wasPowered = true;
		lift1.move(Power);
		lift2.move(Power);
	}
}


//Lift Autonomous

// ⚠️ 含阻塞循环，仅在 autonomous() 中使用；opcontrol() 请用 Lift_pid()
// 闭环升降定位：Power 提供最大输出幅度，方向由实时角度误差决定；Fulltime 仅作超时保护
void LiftUpDegree(float Power, float Target, float Fulltime) {
	// 机械零位偏移：传感器物理零位与逻辑零位差 20°，目标和当前位置必须使用同一坐标系。
	constexpr float kOffset = 20.0f;
	constexpr float kToleranceDeg = 1.0f;
	constexpr float kDecelStartDeg = 25.0f;
	constexpr float kMinPower = 8.0f;
	constexpr uint32_t kControlPeriodMs = 10;
	constexpr uint32_t kSettleCycles = 3;
	constexpr uint32_t kStopBrakeMs = 150;

	auto normalizeAngle = [](float angle) {
		angle = std::fmod(angle, 360.0f);
		if (angle < 0.0f) angle += 360.0f;
		return angle;
	};

	const float maxPower = std::fmin(std::fabs(Power), 127.0f);
	const uint32_t timeoutMs = Fulltime > 0.0f ? static_cast<uint32_t>(Fulltime) : 0;

	// 目标归一化到 [0, 360)，避免 Target + kOffset 变成 378° 等不可达值。
	const float target = normalizeAngle(Target + kOffset);

	// 停止后先电阻制动 150ms 消除惯性，再 HOLD 锁住当前位置。
	auto brakeThenHold = []() {
		lift1.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
		lift2.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
		lift1.brake();
		lift2.brake();
		pros::delay(kStopBrakeMs);
		lift1.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
		lift2.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
		lift1.brake();
		lift2.brake();
	};

	if (maxPower < 1.0f || timeoutMs == 0) {
		brakeThenHold();
		return;
	}

	// 运动阶段先使用 BRAKE；正电机功率会让当前编码器角度减小，负功率会让其增大。
	lift1.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
	lift2.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);

	const uint32_t start = pros::millis();
	uint32_t settleCycles = 0;
	while (pros::millis() - start < timeoutMs) {
		const float cur = normalizeAngle(liftRotation.get_angle() / 100.0f + kOffset);

		// 计算最短有符号误差：正值表示编码器角度应增加，负值表示应减小。
		float error = target - cur;
		if (error > 180.0f) error -= 360.0f;
		if (error < -180.0f) error += 360.0f;

		if (std::fabs(error) <= kToleranceDeg) {
			// 连续几个周期都在死区内才确认到位，减少传感器抖动导致的提前退出。
			++settleCycles;
			lift1.brake();
			lift2.brake();
			if (settleCycles >= kSettleCycles) break;
			pros::delay(kControlPeriodMs);
			continue;
		}

		settleCycles = 0;
		const float absError = std::fabs(error);
		const float minPower = std::fmin(kMinPower, maxPower);
		const float outputPower = absError >= kDecelStartDeg
			? maxPower
			: minPower + (maxPower - minPower) * (absError / kDecelStartDeg);

		// 当前误差为正时需要增加编码器角度，而本机构用负电机功率实现该方向。
		const float commandPower = error > 0.0f ? -outputPower : outputPower;
		const int32_t commandVoltage = static_cast<int32_t>(commandPower * 128.0f);
		lift1.move_voltage(commandVoltage);
		lift2.move_voltage(commandVoltage);
		pros::delay(kControlPeriodMs);
	}

	brakeThenHold();
}


// 非阻塞 PID 升降定位，需每帧调用
void lift_go(float targetDeg) {
	static float last_err  = 0;
	static float acc_err   = 0;
	static float prev_deg  = -999;  // 上一次目标，初始哨兵值用于首次检测

	// 当前角度（度），PROS Rotation 传感器返回厘度，÷100 转度
	float cur = liftRotation.get_angle() / 100.0f;

	// 目标归一化到 [0, 360)
	float deg = std::fmod(targetDeg, 360.0f);
	if (deg < 0.0f) deg += 360.0f;

	// 机械限位：可达范围 0° 和 [267°, 359°]
	if (deg > 0.0f && deg < 267.0f) {
		deg = (deg < 133.5f) ? 0.0f : 267.0f;
	} else if (deg >= 359.0f) {
		deg = 359.0f;
	}

	// 目标切换时重置 PID 状态，避免微分冲击
	if (std::fabs(deg - prev_deg) > 5.0f) {
		last_err = 0;
		acc_err  = 0;
	}
	prev_deg = deg;

	// 误差（deg - cur：正=升, 负=降）
	float err = -(deg - cur);

	// 传感器跨 0↔359 跳变时 reset last_err，防止 D 项巨大冲击
	if (std::fabs(err - last_err) > 180.0f) {
		last_err = err;
	}

	// PID 参数
	constexpr float kP = 2.5f;
	constexpr float kI = 0.0f;
	constexpr float kD = 10.0f;

	// 积分抗饱和：误差小时累积，大时清零
	if (std::fabs(err) < 25.0f) acc_err += err;
	else                        acc_err  = 0.0f;

	float out = kP * err + kI * acc_err + kD * (err - last_err);
	last_err = err;

	// 输出限幅
	const float maxOut = 100.0f;
	if (out >  maxOut) out =  maxOut;
	if (out < -maxOut) out = -maxOut;

	// 最低输出功率（远离目标 > 3° 时防太慢，逼近阶段交给 PID 自然衰减）
	const float minOut = 15.0f;
	if (std::fabs(err) > 3.0f) {
		if      (out > 0 && out <  minOut) out =  minOut;
		else if (out < 0 && out > -minOut) out = -minOut;
	}

	// 到位死区：HOLD 锁死
	if (std::fabs(err) < 0.4f && std::fabs(out) < 17.0f) {
		lift1.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
		lift2.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
		lift1.brake();
		lift2.brake();
	} else {
		lift1.move_voltage(static_cast<int32_t>(out * 128));
		lift2.move_voltage(static_cast<int32_t>(out * 128));
	}
}


// ============================================================
// a_macro() — A 键一键宏（非阻塞状态机）
// 流程：lift_go(330°) → 到位 → turn_claw(true)
// ============================================================
bool a_macro(int btn, bool& clawAt90) {
	static bool     active   = false;
	static int      phase    = 0;
	static uint32_t t_start  = 0;
	static bool     prev_btn = false;

	// 上升沿触发
	if (!prev_btn && btn && !active) {
		active  = true;
		phase   = 0;
		t_start = pros::millis();
	}
	prev_btn = btn;

	if (!active) return false;

	uint32_t elapsed = pros::millis() - t_start;
	float    angle   = liftRotation.get_angle() / 100.0f;
	uint32_t now     = pros::millis();

	switch (phase) {
	case 0:  // 先升到 330°
		lift_go(330);
		{
			float err = std::fabs(angle - 330.0f);
			if (err > 180.0f) err = 360.0f - err;
			if ((err < 5.0f && elapsed > 300) || elapsed > 2500) {
				phase = 1; t_start = now;
			}
		}
		break;
	case 1:  // 升降到位后，夹子转出到 90°
		lift_go(330);
		
		break;
	}

	return true;
}


// ============================================================
// x_macro() — X 键一键宏（非阻塞状态机）
// 流程：turn_claw(true) → ClawOpen() → lift_go(0°) → 小功率压底
// ============================================================
bool x_macro(int btn) {
	static bool     active   = false;
	static int      phase    = 0;
	static uint32_t t_start  = 0;
	static uint32_t t_chk    = 0;
	static float    chk_pos  = 0;
	static bool     prev_btn = false;

	// 上升沿触发
	if (!prev_btn && btn && !active) {
		active  = true;
		phase   = 0;
		t_start = pros::millis();
	}
	prev_btn = btn;

	if (!active) return false;

	uint32_t elapsed = pros::millis() - t_start;
	float    angle   = liftRotation.get_angle() / 100.0f;
	uint32_t now     = pros::millis();

	switch (phase) {

	case 0:  // lift_go(0) 降到底
		lift_go(359);
		{
			float err = std::fabs(angle - 359.0f);
			if (err > 180.0f) err = 360.0f - err;
			if ((err < 2.0f && elapsed > 300) || elapsed > 2000) {
				phase   = 3;
				t_start = now;
				t_chk   = now;
				chk_pos = angle;
			}
		}
		break;
	case 1:  // 小功率压底 + 堵转检测
		turn_claw(false);
		if (now - t_chk >= 200) {
			float delta = std::fabs(angle - chk_pos);
			if (delta > 180.0f) delta = 360.0f - delta;
			if (delta < 3.0f || elapsed > 1000) {
				lift1.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
				lift2.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
				lift1.brake();
				lift2.brake();
				active = false;
				return false;
			}
			t_chk   = now;
			chk_pos = angle;
		}
		Lift(-15);  // 小功率继续往下压
		break;
	}

	return true;
}































/*


//爪子（按下↔再按下切换 + 双向堵转检测）
// 状态机：每次 L1 按下（上升沿）在夹紧/松开之间切换
void Claw_control(int BtnPressed) {
	static bool     latched      = false;   // 闩锁状态：false=松开, true=夹紧
	static int      prevBtn      = 0;       // 上一次按钮状态（边缘检测）
	static bool     clampStalled = false;   // 夹紧方向堵转
	static bool     openStalled  = false;   // 松开方向堵转
	static uint32_t stallTimer   = 0;       // 堵转计时起点
	static double   lastPos      = 0;       // 上次编码器位置
	static uint32_t lastTime     = 0;       // 上次调用时间
	static bool     firstCall    = true;    // 首次调用初始化

	Claw_Rot.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);// 旋转电机保持当前位置不动
	Claw_Rot.brake();


	const uint32_t now = pros::millis();// 当前时间戳（毫秒）
	if (firstCall) {
		lastPos   = Claw.get_position();
		lastTime  = now;
		prevBtn   = BtnPressed;
		firstCall = false;
	}

	// === 上升沿检测：按钮从未按下→按下，切换闩锁 ===
	if (prevBtn == 0 && BtnPressed == 1) {
		latched = !latched;
	}
	prevBtn = BtnPressed;

	constexpr int     kPower       = 100;    // 基础功率
	constexpr double  kStallThresh = 0.4;   // 堵转速度阈值（deg/ms）
	constexpr uint32_t kStallTime  = 350;   // 持续堵转触发时间（ms）

	const double   currentPos = Claw.get_position();// 当前编码器位置（度）
	const uint32_t dt         = now - lastTime;
	const double   velocity   = (dt > 0) ? std::fabs(currentPos - lastPos) / dt : 0.0;// 计算速度（deg/ms）
	lastPos  = currentPos;
	lastTime = now;

	if (latched) {
		// ====== 夹紧方向 ======
		openStalled = false;

		if (clampStalled) {
			//Claw.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
			//Claw.brake();
			Claw.move(0.5 * kPower);
		} else {
			Claw.move(kPower);

			if (velocity < kStallThresh) {
				if (stallTimer == 0) stallTimer = now;
				else if (now - stallTimer > kStallTime) { clampStalled = true; stallTimer = 0; }
			} else {
				stallTimer = 0;
			}
		}
	} else {
		// ====== 松开方向 ======
		clampStalled = false;

		if (openStalled) {
			Claw.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
			Claw.brake();
		} else {
			Claw.move(-kPower);

			if (velocity < kStallThresh) {
				if (stallTimer == 0) stallTimer = now;
				else if (now - stallTimer > kStallTime) { openStalled = true; stallTimer = 0; }
			} else {
				stallTimer = 0;
			}
		}
	}
}

	constexpr uint32_t kPulseMs = 250;  // 全功率时长
	constexpr int      kFull    = 100;  // 全功率
	constexpr int      kHold    = 20;   // 保持功率

// ============================================================
// 爪子定时控制（单键 L1 切换夹紧/松开）
// 夹紧：全功率 200ms → 低功率保持
// 松开：全功率 200ms → HOLD 刹车
// ============================================================
constexpr uint32_t kPulseMs = 270;  // 全功率时长
constexpr int      kFull    = 100;  // 全功率
constexpr int      kHold    = 20;   // 保持功率
void Claw_control_time(int BtnPressed) {
	static uint32_t pulseStart = 0;     // 脉冲起始时间
	static bool     lastBtn     = false; // 上次按钮状态
	static bool     closed      = false; // 当前：夹紧/松开
	static bool     holdd      = false;

	// 上升沿：切换夹紧/松开
	if (!lastBtn && BtnPressed) {
		closed = !closed;
		 pulseStart = pros::millis();
		 }
	lastBtn = BtnPressed;

	uint32_t elapsed = pros::millis() - pulseStart;

	if (elapsed < kPulseMs) {
		// 全功率脉冲阶段
		Claw.move(closed ? kFull : -kFull);
	} else {
		// 脉冲结束
		if (!closed && holdd) Claw.move(-kHold);
		else {
			Claw.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
			Claw.brake(); 
		}
	}


}




*/
////以上为电机夹子控制函数，已废弃

// ============================================================
// ClawOpen / ClawClose — 计时器控制的电机夹子开关
// 正转 = 开，反转 = 关，满功率脉冲 250ms，之后 HOLD 锁死
// ============================================================
static bool     clawTargetOpen = false;   // 当前目标：true=开, false=关
static uint32_t clawPulseStart = 0;       // 脉冲起始时间
static bool     clawStateInit  = true;    // 首次调用标志
int ClawTime = 300; // 爪子开关脉冲时间（毫秒）

void ClawOpen(){
	/*
	if (!clawTargetOpen || clawStateInit) {
		clawTargetOpen = true;
		clawPulseStart = pros::millis();
		clawStateInit  = false;
	}

	if (pros::millis() - clawPulseStart < ClawTime) {
		Claw.move(127);  // 满功率正转 → 开
	} else {
		//Claw.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
		//Claw.brake();
		Claw.move(10);
	}*/
	ClawOpenSimple();
}


void ClawClose(){

	/*
	if (clawTargetOpen || clawStateInit) {
		clawTargetOpen = false;
		clawPulseStart = pros::millis();
		clawStateInit  = false;
	}

	if (pros::millis() - clawPulseStart < ClawTime) {
		Claw.move(-127);  // 满功率反转 → 关
	} else {
		Claw.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
		Claw.brake();
	}

	*/
	ClawCloseSimple();
}

void ClawOpenSimple(){
	Piston_claw.set_value(true);   // 输出高电平
}
void ClawCloseSimple(){
	//Claw.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
	//Claw.brake();
	
	Piston_claw.set_value(false);  // 输出低电平
}

void ClawDownOpen() {
	Piston_ClawDown.set_value(true);
}

void ClawDownClose() {
	Piston_ClawDown.set_value(false);
}


void ClawIntake(){
	Claw.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
	Claw_Left.move(120);
	Claw_Right.move(-10);
}

void ClawOuttake(){
	Claw_Left.move(-70);
	Claw_Right.move(70);
}

void ClawRevise(bool Forward){
	// 沿用进出爪功率，两侧电机按参数选择相反转向。
	Claw_Left.move(Forward ? 55 : -55);
	Claw_Right.move(Forward ? 55 : -55);
}

void ClawStopIntake(){
	// 停止进爪电机，BRAKE 刹车
	Claw_Left.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
	Claw_Right.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
	Claw_Left.brake();
	Claw_Right.brake();
}



static bool clawOpen  = false;   // 当前目标：true=开, false=关
static bool prevClaw  = false;   // 上一帧按键状态
void ClawControl(bool IntakePressed,bool OuttakePressed,bool ClawPressed){
	Claw_Left.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
	Claw_Right.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
	if(IntakePressed){
		ClawCloseSimple();
		clawOpen = false;
		ClawIntake();
	}
	else if(OuttakePressed){
		//ClawOuttake();
		ClawRevise(false);
	}
	else{
		Claw_Left.move(0);
		Claw_Right.move(0);
	}

	// 爪子：按下切换（上升沿 toggle）
	

	if (!prevClaw && ClawPressed) {
		clawOpen = !clawOpen;
	}
	prevClaw = ClawPressed;

	if (clawOpen) {
		ClawOpenSimple();
	} else {
		ClawCloseSimple();
	}
}

void PickControl(bool tuggleActive){
	
	Back_PickControl(tuggleActive);
	Right_PickControl(tuggleActive);
}

void Back_PickControl(bool tuggleActive){
	if(tuggleActive){
		TugglePick.move(127);
	}
	else{
		TugglePick.move(0);
	}
}
void Right_PickControl(bool tuggleActive){
	if(tuggleActive){
		TugglePick_Right.move(127);
	}
	else{
		TugglePick_Right.move(0);
	}
}
void TugglePistonControl(bool BtnA, bool BtnY, bool BtnDown, bool Reset){
	static bool extendedMode = false;
	static bool prevDown = false;

	if (Reset) {
		extendedMode = false;
		prevDown = BtnDown;
		Piston_tuggle2.set_value(false);
		Piston_tuggle.set_value(false);
		return;
	}

	if (!prevDown && BtnDown) {
		extendedMode = !extendedMode;
	}
	prevDown = BtnDown;

	// 伸出模式屏蔽 A/Y；退出后立即按当前按住状态接管。
	Piston_tuggle2.set_value(extendedMode || BtnA);
	
	Piston_tuggle.set_value(extendedMode || BtnY);
}

// 夹子俯仰轴 45°/竖直 切换（气动，非阻塞）
// 入参传原始按键状态，状态放 static；上升沿切换：
// 气动缩回(false) → 夹子竖直；气动伸出(true) → 夹子斜 45°
bool ClawPitch45(bool BtnPressed) {
	static bool     pistonExtended = false;  // true=伸出(斜45°)，false=缩回(竖直)
	static bool     prevBtn        = false;  // 上一帧按键状态（上升沿检测）

	// 上升沿：按下瞬间切换气动状态
	if (!prevBtn && BtnPressed) {
		pistonExtended = !pistonExtended;
	}
	prevBtn = BtnPressed;

	Piston_pitch45.set_value(pistonExtended);
	return pistonExtended;
}



void Claw_Turn(int btn){
	static bool     toggled   = false;
	static int      prevBtn   = 0;
	static bool     fwdStalled = false;  // 正转堵转
	static bool     revStalled = false;  // 反转堵转
	static double   lastPos   = 0;
	static uint32_t lastCheck = 0;

	// 上升沿切换
	if (prevBtn == 0 && btn == 1) {
		toggled = !toggled;
		fwdStalled = false;
		revStalled = false;
	}
	prevBtn = btn;

	uint32_t now = pros::millis();
	double curPos = Claw_Rot.get_position();

	// 每 250ms 检测一次编码器变化（< 3.0° 判定堵转，> 8.0° 才清除，迟滞防抖）
	if (now - lastCheck >= 250) {
		double delta = std::fabs(curPos - lastPos);
		if (delta < 3.0) {
			if (toggled)  fwdStalled = true;
			else          revStalled = true;
		} else if (delta > 8.0) {
			// 明显移动 → 清除堵转（迟滞带 3.0~8.0° 内维持原状态）
			if (toggled)  fwdStalled = false;
			else          revStalled = false;
		}
		lastPos   = curPos;
		lastCheck = now;
	}

	// 堵转后用 move_voltage 恒定电压顶住限位，避免 move() 速度指令触发 V5 内部堵转蜂鸣
	if (toggled) {
		if (fwdStalled) { Claw_Rot.move_voltage(1000);  }   // 恒定电压顶住正转限位
		else            { Claw_Rot.move(80); }
	} else {
		if (revStalled) { Claw_Rot.move_voltage(-1000); }   // 恒定电压顶住反转限位
		else            { Claw_Rot.move(-80); }
	}
}

// 俯仰轴旋转（目标驱动，非阻塞）
// target=true→90°(正转), false→0°(反转)
void turn_claw(bool target) {
	static bool     stallFwd    = false;
	static bool     stallRev    = false;
	static bool     prevTarget  = false;
	static double   lastPos     = 0;
	static uint32_t lastCheck   = 0;

	// 目标切换时重置堵转
	if (target != prevTarget) {
		stallFwd   = false;
		stallRev   = false;
		prevTarget = target;
		lastPos    = Claw_Rot.get_position();
		lastCheck  = pros::millis();
	}

	uint32_t now    = pros::millis();
	double   curPos = Claw_Rot.get_position();

	// 每 250ms 检测一次堵转（编码器变化 < 3.0° 判定堵转，> 8.0° 才清除堵转，迟滞防抖）
	if (now - lastCheck >= 250) {
		double delta = std::fabs(curPos - lastPos);
		if (delta < 3.0) {
			// 几乎未动 → 堵转
			if (target) stallFwd = true;
			else        stallRev = true;
		} else if (delta > 8.0) {
			// 明显移动 → 清除堵转（迟滞带 3.0~8.0° 内维持原状态）
			if (target) stallFwd = false;
			else        stallRev = false;
		}
		lastPos   = curPos;
		lastCheck = now;
	}

	// 堵转后用 move_voltage（恒定电压）顶住限位，避免 move() 速度指令触发 V5 内部堵转蜂鸣
	if (target) {
		if (stallFwd) { Claw_Rot.move_voltage(1000);  }
		else          { Claw_Rot.move(80); }
	} else {
		if (stallRev) { Claw_Rot.move_voltage(-1000); }
		else          { Claw_Rot.move(-80); }
	}
}

// 夹爪旋转至 90°（正转，堵转即停+HOLD）
void Claw_Turn90() {
	double lastPos = Claw_Rot.get_position();
	Claw_Rot.move(80);
	while (true) {
		pros::delay(200);
		double curPos = Claw_Rot.get_position();
		if (std::fabs(curPos - lastPos) < 5.0) break;
		lastPos = curPos;
	}
	Claw_Rot.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
	Claw_Rot.brake();
}

// 夹爪旋转至 0°（反转，堵转即停+HOLD）
void Claw_Turn0() {
	double lastPos = Claw_Rot.get_position();
	Claw_Rot.move(-80);
	while (true) {
		pros::delay(200);
		double curPos = Claw_Rot.get_position();
		if (std::fabs(curPos - lastPos) < 5.0) break;
		lastPos = curPos;
	}
	Claw_Rot.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
	Claw_Rot.brake();
}


void Claw_Return180(int btn) {
	static bool     toggled      = false;  // false=0°位置, true=180°位置
	static int      prevBtn      = 0;      // 上一帧按键状态（上升沿检测）
	static bool     stallAt180   = false;  // 180°方向堵转（碰到物理限位）
	static bool     stallAt0     = true;  // 0°方向堵转（碰到物理限位）
	static double   lastPos      = 0;
	static uint32_t lastCheck    = 0;

	// === 上升沿切换目标状态 ===
	if (prevBtn == 0 && btn == 1) {
		toggled    = !toggled;
		stallAt180 = false;
		stallAt0   = false;
	}
	prevBtn = btn;

	uint32_t now    = pros::millis();
	double   curPos = Claw_return.get_position();

	// === 每 250ms 检测一次堵转（< 3.0° 判定堵转，> 8.0° 才清除，迟滞防抖） ===
	if (now - lastCheck >= 250) {
		double delta = std::fabs(curPos - lastPos);
		if (delta < 8.0) {
			if (toggled) stallAt180 = true;
			else         stallAt0   = true;
		}
		lastPos   = curPos;
		lastCheck = now;
	}

	// === 驱动：堵转后用 move_voltage 恒定电压顶住，避免 move() 速度指令触发 V5 内部堵转蜂鸣 ===
	if (toggled) {
		// 目标：180°位置（电机反转）
		if (stallAt180) {
			Claw_return.move_voltage(-500);  // 恒定电压顶住180°限位
		} else {
			Claw_return.move(-80);
		}
	} else {
		// 目标：0°位置（电机正转）
		if (stallAt0) {
			Claw_return.move_voltage(500);   // 恒定电压顶住0°限位

		} else {
			Claw_return.move(80);
		}
	}
}

// ============================================================
// Claw_Return180_time — 计时版滚转轴（非阻塞状态机）
// 取消堵转检测，改为 500ms 全功率 + 400mV 保持
// ============================================================
void Claw_Return180_time(int btn) {
	static bool     toggled   = false;  // false=0°, true=180°
	static int      prevBtn   = 0;
	static bool     moving    = false;  // true=全功率移动中, false=保持中
	static uint32_t moveStart = 0;

	// 上升沿切换目标，启动移动
	if (prevBtn == 0 && btn == 1) {
		toggled   = !toggled;
		moving    = true;
		moveStart = pros::millis();
	}
	prevBtn = btn;

	uint32_t now     = pros::millis();
	uint32_t elapsed = now - moveStart;

	if (moving && elapsed < 800) {
		// 全功率移动
		if (toggled) Claw_return.move(-100);
		else         Claw_return.move(100);
	} else {
		// 时间到，切换为小电压保持
		moving = false;
		if (toggled) Claw_return.move_voltage(-400);
		else         Claw_return.move_voltage(400);
	}
}


namespace {
enum class ClawDownState { Idle, Forward, Reverse };
ClawDownState clawDownState = ClawDownState::Idle;
uint32_t clawDownReverseStart = 0;
}

void ResetClawDownControl() {
	clawDownState = ClawDownState::Idle;
	ClawDown.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
	ClawDown.brake();
}

void ClawDownControl(int BtnPressed, int, int) {
	constexpr uint32_t kReverseTime = 150;  // 松键后辅助打开的反转时间（ms）
	constexpr int kFullPower = 127;

	// 重新按下时立即恢复正转。只有从正转松键才启动一次反转。
	if (BtnPressed) {
		clawDownState = ClawDownState::Forward;
		ClawDown.move(kFullPower);
		return;
	}

	const uint32_t now = pros::millis();
	if (clawDownState == ClawDownState::Forward) {
		clawDownReverseStart = now;
		clawDownState = ClawDownState::Reverse;
		ClawDown.move(-kFullPower);
	} else if (clawDownState == ClawDownState::Reverse &&
	           now - clawDownReverseStart >= kReverseTime) {
		// COAST 下停止输出，让皮筋继续拉开下爪。
		ClawDown.brake();
		clawDownState = ClawDownState::Idle;
	}
}

const int kDeadzone = 10; // 摇杆死区阈值
const float TurnScale = 1.0; // 转向缩放系数（可调节转向灵敏度，默认1.0）
void drive(int dir,int turn){
	turn = turn * TurnScale;
	// 摇杆 [-127,127] → LemLib move() 期望 [-1.0, +1.0]
	float leftPower  = (dir + turn) / 127.0f;
	float rightPower = (dir - turn) / 127.0f;
	// 钳位到 [-1.0, 1.0]（dir+turn 最大可达 ±254）
	if (leftPower  >  1.0f) leftPower  =  1.0f;
	if (leftPower  < -1.0f) leftPower  = -1.0f;
	if (rightPower >  1.0f) rightPower =  1.0f;
	if (rightPower < -1.0f) rightPower = -1.0f;
	if(fabs(dir) < kDeadzone && fabs(turn) < kDeadzone){// 前后死区 转向死区 ±10
		left_motors.brake();
		right_motors.brake();
	} else {
		left_motors.move(leftPower);      // 设置左电机电压
		right_motors.move(rightPower);     // 设置右电机电压
	} 
}

/**
 * @brief 底盘锁：按住上键 HOLD，松开 COAST；锁定期间跳过正常 drive 输入
 * @param BtnPressed 上键原始状态 (1=按住, 0=松开)
 * @return true=锁定中，false=正常手动
 *
 * 仅在刹车模式发生变化时写入端口；松开时把左右电机切回 COAST 并清零输出，
 * 之后由 drive() 正常接管手动控制。
 */
bool ChassisLock(int BtnPressed) {
	if (BtnPressed) {
		// 按住：切 HOLD 并立即刹车锁住当前位置
		if (left_motors.getBrakeMode() != lemlib::BrakeMode::HOLD ||
		    right_motors.getBrakeMode() != lemlib::BrakeMode::HOLD) {
			left_motors.setBrakeMode(lemlib::BrakeMode::HOLD);
			right_motors.setBrakeMode(lemlib::BrakeMode::HOLD);
			left_motors.brake();
			right_motors.brake();
		}
	} else {
		// 松开：恢复正常手动 COAST
		if (left_motors.getBrakeMode() != lemlib::BrakeMode::COAST ||
		    right_motors.getBrakeMode() != lemlib::BrakeMode::COAST) {
			left_motors.setBrakeMode(lemlib::BrakeMode::COAST);
			right_motors.setBrakeMode(lemlib::BrakeMode::COAST);
			left_motors.move(0);
			right_motors.move(0);
		}
	}

	return BtnPressed != 0;
}

// ============================================================
// GoForWard — 竖直定位轮 + PID 闭环前进/后退
// ============================================================

// GoForWard 实时位移/目标（供 autonomous 屏幕调试显示，非阻塞读取）
static float walkDistDisplay   = 0.0f;  // 当前 GoForWard 已走距离（英寸）
static float walkTargetDisplay = 0.0f;  // 当前 GoForWard 目标距离（英寸）

float GetWalkDist() { return walkDistDisplay; }
float GetWalkTarget() { return walkTargetDisplay; }

void GoForWard(float Power, float Target, float FullTime, const LiftPID& pid) {
	// 竖直定位轮：horizontalEncoder 测量前进/后退（端口见 sensor.cpp）
	// 轮径 2 英寸，周长 = π × 2 ≈ 6.283 in
	constexpr float kWheelCircumference = 6.2831853f; // 2_in * π

	walkTargetDisplay = Target;  // 供屏幕显示当前段目标

	// --- 可调参数 ---
	constexpr uint32_t kRampTimeMs = 80;   // 软启动斜坡时长（毫秒）
	constexpr float    kRampStart  = 0.8f;  // 斜坡起始功率比例
	constexpr float    kMinPower   = 0.15f; // 最小功率保底（克服静摩擦，需实测标定）
	constexpr float    kStictionDegPerTick = 0.5f; // 堵转判定：每 10ms 编码器变化 < 此值=卡死

	// 记录起始编码器角度（度），不复位，不干扰里程计
	float startAngle = static_cast<float>(
		horizontalEncoder.getAngle().convert(deg));

	float err = 0, lastErr = 0, accErr = 0, out = 0;
	float absTarget = fabs(Target);
	uint32_t startTime = pros::millis();

	// 堵转检测用：上一拍的编码器角度
	float lastEncAngle = startAngle;

	// 运动中用 BRAKE 模式，到位后 brake() 有阻力不会溜车
	left_motors.setBrakeMode(lemlib::BrakeMode::BRAKE);
	right_motors.setBrakeMode(lemlib::BrakeMode::BRAKE);

	while (pros::millis() - startTime < FullTime) {
		// --- 更新当前位移（竖直定位轮变化量）---
		float curAngle = static_cast<float>(
			horizontalEncoder.getAngle().convert(deg));
		float deltaAngle = curAngle - startAngle;        // 编码器角度变化
		float curDist = deltaAngle / 360.0f * kWheelCircumference; // 转为英寸
		walkDistDisplay = curDist;  // 供屏幕显示实时位移

		// --- 误差计算 ---
		// Target > 0 前进，Target < 0 后退
		// curDist 前进时为正（编码器正转），后退时为负
		err = Target - curDist;

		// --- 分段积分（误差绝对值小于目标 10% 时积分，防止 windup）---
		if (fabs(err) < absTarget * 0.1f) {
			accErr += err;
		}

		// --- PID 输出 ---
		out = pid.output(err, lastErr, accErr);

		// --- 软启动斜坡 ---
		uint32_t elapsed = pros::millis() - startTime;
		if (elapsed < kRampTimeMs) {
			out *= (elapsed / static_cast<float>(kRampTimeMs)) * kRampStart;
		}

		// --- 功率限幅 ---
		if (fabs(out) > Power) {
			out = (Target > 0) ? Power : -Power;
		}

		// --- 静摩擦补偿：编码器不动 + PID 还要推 + 没到位 → 堵转，加力 ---
		float encDelta = fabs(curAngle - lastEncAngle);
		bool isStuck = (encDelta < kStictionDegPerTick);
		if (isStuck && fabs(out) > 0.001f && fabs(out) < kMinPower && fabs(err) > 0.3f) {
			out = (out > 0) ? kMinPower : -kMinPower;
		}

		// --- 驱动底盘 ---
		left_motors.move(out);
		right_motors.move(out);

		// --- 退出条件：到位（误差 < 0.3 inch ≈ 7.6mm）---
		if (fabs(err) < 0.3f) {

			break;
		}

		// --- 更新 ---
		lastErr = err;
		lastEncAngle = curAngle;
		pros::delay(10);
	}

	// 刹车

	left_motors.brake();
	right_motors.brake();
}

// ============================================================
// GoForWardCurve — 功率-距离曲线前进/后退（摩擦不敏感版，无 PID）
// ============================================================
void GoForWardCurve(float Power, float Target, float FullTime, float DecelDist) {
	// 竖直定位轮：horizontalEncoder 测量前进/后退（端口见 sensor.cpp）
	// 轮径 2 英寸，周长 = π × 2 ≈ 6.283 in
	constexpr float kWheelCircumference = 6.2831853f; // 2_in * π
	// 保底功率：实测该场地“刚能起动”的功率，摩擦大调高
	constexpr float kBreakawayPower = 0.02f;  // 保底功率降低：否则减速段后半程会被 0.15 抬住，进窗口速度降不下来
	constexpr uint32_t kRampTimeMs = 100;  // 软启动斜坡时长（毫秒），减少起步打滑
	constexpr float kArrivalDist = 0.4f;   // 到位窗口（英寸）：收紧到 0.4，让斜坡把功率压到接近 0 再刹车

	walkTargetDisplay = Target;  // 供屏幕显示当前段目标

	// 记录起始编码器角度（度），不复位，不干扰里程计
	float startAngle = static_cast<float>(horizontalEncoder.getAngle().convert(deg));
	uint32_t startTime = pros::millis();

	// 运动中用 BRAKE 模式，到位后 brake() 有阻力不会溜车
	left_motors.setBrakeMode(lemlib::BrakeMode::BRAKE);
	right_motors.setBrakeMode(lemlib::BrakeMode::BRAKE);

	const float dir       = (Target > 0) ? 1.0f : -1.0f;
	const float decel     = fabs(DecelDist); // 减速区长度（英寸）

	while (pros::millis() - startTime < FullTime) {
		// --- 更新当前位移（竖直定位轮变化量）---
		float curAngle = static_cast<float>(horizontalEncoder.getAngle().convert(deg));
		float curDist  = (curAngle - startAngle) / 360.0f * kWheelCircumference;
		walkDistDisplay = curDist;  // 供屏幕显示实时位移

		// --- 剩余距离（带符号，用于过冲判断）---
		float err    = Target - curDist;
		float absErr = fabs(err);

		// --- 到位：进入窗口即刹停 ---
		if (absErr < kArrivalDist) {
			break;
		}

		// --- 过冲保护：已越过目标立即刹停，绝不反向加速冲出 ---
		if ((Target > 0.0f && err < 0.0f) || (Target < 0.0f && err > 0.0f)) {
			break;
		}

		// --- 功率-距离曲线 ---
		float out;
		if (absErr > decel) {
			out = dir * Power;  // 巡航段：满功率
		} else {
			// 减速段：按剩余距离线性降功率，但保留保底功率克服静摩擦
			out = dir * (Power * (absErr / decel));
			if (fabs(out) < kBreakawayPower) out = dir * kBreakawayPower;
		}

		// --- 软启动斜坡（前 kRampTimeMs 从 0 线性升到目标功率）---
		uint32_t elapsed = pros::millis() - startTime;
		if (elapsed < kRampTimeMs) {
			out *= (elapsed / static_cast<float>(kRampTimeMs));
		}

		// --- 驱动底盘 ---
		left_motors.move(out);
		right_motors.move(out);

		pros::delay(3);
	}

	// 刹车
	left_motors.brake();
	right_motors.brake();
}

// 仅 autonomous 使用，不得在 opcontrol 循环内调用。
void GoForWardCurveIMU(float Power, float Target, float FullTime, float DecelDist,
	                   std::optional<Angle> Heading) {
	constexpr float kWheelCircumference = 6.2831853f;
	constexpr float kBreakawayPower = 0.02f;
	constexpr float kArrivalDist = 0.4f;
	constexpr float kHeadingKp = 0.02f;          // 功率/度，需在实车上微调
	constexpr float kMaxHeadingPower = 0.2f;    // 限制转向对直行的影响
	constexpr uint32_t kRampTimeMs = 100;

	const float maxPower = fminf(fabs(Power), 1.0f);
	if (!std::isfinite(Power) || maxPower <= 0.0f ||
	    !std::isfinite(Target) || Target == 0.0f ||
	    !std::isfinite(FullTime) || FullTime <= 0.0f ||
	    !std::isfinite(DecelDist) || DecelDist <= 0.0f) {
		left_motors.brake();
		right_motors.brake();
		return;
	}

	const float startAngle = static_cast<float>(horizontalEncoder.getAngle().convert(deg));
	const float heading = static_cast<float>(
		(Heading ? *Heading : imu.getRotation()).convert(deg));
	if (!std::isfinite(startAngle) || !std::isfinite(heading)) {
		left_motors.brake();
		right_motors.brake();
		return;
	}

	walkTargetDisplay = Target;
	walkDistDisplay = 0.0f;
	const float dir = Target > 0.0f ? 1.0f : -1.0f;
	const uint32_t startTime = pros::millis();
	left_motors.setBrakeMode(lemlib::BrakeMode::BRAKE);
	right_motors.setBrakeMode(lemlib::BrakeMode::BRAKE);

	// 超时、禁用、到位、过冲或传感器读数异常时退出；每拍让出执行时间。
	while (pros::millis() - startTime < FullTime && !pros::competition::is_disabled()) {
		const float curAngle = static_cast<float>(horizontalEncoder.getAngle().convert(deg));
		const float curHeading = static_cast<float>(imu.getRotation().convert(deg));
		if (!std::isfinite(curAngle) || !std::isfinite(curHeading)) break;

		const float curDist = (curAngle - startAngle) / 360.0f * kWheelCircumference;
		if (!std::isfinite(curDist)) break;
		walkDistDisplay = curDist;
		const float err = Target - curDist;
		const float absErr = fabs(err);
		if (absErr < kArrivalDist || (dir * err) < 0.0f) break;

		float out = dir * fminf(maxPower, fmaxf(kBreakawayPower, maxPower * absErr / DecelDist));
		const uint32_t elapsed = pros::millis() - startTime;
		if (elapsed < kRampTimeMs) out *= elapsed / static_cast<float>(kRampTimeMs);

		// 正航向误差要求逆时针：左减、右加；倒车时仍用相同的转向符号。
		const float headingError = std::remainder(heading - curHeading, 360.0f);
		if (!std::isfinite(headingError)) break;
		const float correctionLimit = fminf(kMaxHeadingPower, fabs(out) * 0.5f);
		const float correction = fmaxf(-correctionLimit,
		                               fminf(kHeadingKp * headingError, correctionLimit));
		// 给较快一侧留出纠偏余量，同时两侧功率不超过 Power、不反向。
		const float base = dir * fminf(fabs(out), maxPower - fabs(correction));
		left_motors.move(base - correction);
		right_motors.move(base + correction);
		pros::delay(10);
	}

	left_motors.brake();
	right_motors.brake();
}

// 仅 autonomous 使用，不得在 opcontrol 循环内调用。
// Heading 有值时按绝对航向规划前进劣弧，否则按有符号弧长和圆心侧规划。
static void runArcCurve(float Power, Length ArcLength, std::optional<Angle> Heading,
                        Time FullTime, Length Radius, Length DecelDist) {
	constexpr double kWheelRadius = 1.0;          // 2 英寸纵向定位轮，直连
	constexpr double kArrivalIn = 0.2;
	constexpr double kArrivalRad = to_stRad(0.5_stDeg);
	constexpr double kHeadingKp = 1.15;           // 差速功率/弧度，约 0.02/度
	constexpr double kBreakawayPower = 0.02;
	constexpr uint32_t kRampMs = 100;
	constexpr uint32_t kPeriodMs = 10;
	constexpr uint32_t kStopHoldMs = 150;

	const uint32_t startTime = pros::millis();
	left_motors.setBrakeMode(lemlib::BrakeMode::BRAKE);
	right_motors.setBrakeMode(lemlib::BrakeMode::BRAKE);
	const auto stop = [] {
		left_motors.brake();
		right_motors.brake();
	};
	walkDistDisplay = walkTargetDisplay = 0.0f;
	const double timeout = to_msec(FullTime);
	const double radius = std::fabs(to_in(Radius));
	const double decel = to_in(DecelDist);
	const double startWheel = to_stRad(horizontalEncoder.getAngle());
	const double startImu = to_stRad(imu.getRotation());
	if (!std::isfinite(Power) || Power <= 0 || !std::isfinite(timeout) || timeout <= 0 ||
	    !std::isfinite(radius) || radius == 0 || !std::isfinite(decel) || decel < 0 ||
	    !std::isfinite(startWheel) || !std::isfinite(startImu)) {
		stop();
		return;
	}

	// setPose 只调整里程计零点。绝对目标沿用 turnTo 的航向和最短角算法，
	// 途中只取 IMU 连续转角的增量，避免把两个不同的零点混用。
	double distance = to_in(ArcLength);
	double sweep = distance / to_in(Radius);
	if (Heading) {
		sweep = to_stRad(lemlib::angleError(*Heading, pose_getter().orientation));
		distance = radius * std::fabs(sweep);
	}
	if (!std::isfinite(distance) || distance == 0 || std::fabs(sweep) > M_PI + 1e-9) {
		stop();
		return;
	}

	walkTargetDisplay = distance;
	const double driveDir = std::copysign(1.0, distance);
	const double turnDir = std::copysign(1.0, sweep);
	const double maxPower = std::fmin(Power, 1.0);
	const double halfTrack = to_in(track_width) / 2.0;
	// 差速底盘内外轮半径为 R ± 半轮距。先按外轮归一化，小半径允许内轮反转。
	const double driveRatio = radius / (radius + halfTrack);
	const double turnRatio = halfTrack / (radius + halfTrack);

	while (!pros::competition::is_disabled()) {
		const uint32_t elapsed = pros::millis() - startTime;
		if (elapsed >= timeout) break;
		// 单个纵向定位轮直接近似弧长，不重置编码器或 IMU。
		const double traveled = (to_stRad(horizontalEncoder.getAngle()) - startWheel) * kWheelRadius;
		const double turned = to_stRad(imu.getRotation()) - startImu;
		if (!std::isfinite(traveled) || !std::isfinite(turned)) break;
		walkDistDisplay = traveled;
		const double progress = driveDir * traveled;
		// 航向模式以 IMU 为终点判据，把剩余角换成英寸，避免定位轮偏置导致提前刹停。
		const double angleLeft = turnDir * (sweep - turned);
		const double remaining = Heading ? radius * angleLeft : std::fabs(distance) - progress;
		if (Heading ? angleLeft <= kArrivalRad : remaining <= kArrivalIn) {
			// 到位或越过目标时主动锁轮，给底盘留出刹停时间，再交给下一段动作。
			left_motors.setBrakeMode(lemlib::BrakeMode::HOLD);
			right_motors.setBrakeMode(lemlib::BrakeMode::HOLD);
			stop();
			const uint32_t brakeStart = pros::millis();
			while (!pros::competition::is_disabled()) {
				const uint32_t now = pros::millis();
				const uint32_t held = now - brakeStart;
				const double budget = timeout - (now - startTime);
				if (held >= kStopHoldMs || budget <= 0) break;
				const uint32_t waitMs = std::min(kPeriodMs, kStopHoldMs - held);
				pros::delay(static_cast<uint32_t>(std::fmin(waitMs, std::ceil(budget))));
			}
			// 恢复自动阶段的常规刹车模式，避免后续动作继承 HOLD。
			left_motors.setBrakeMode(lemlib::BrakeMode::BRAKE);
			right_motors.setBrakeMode(lemlib::BrakeMode::BRAKE);
			break;
		}

		const double slope = decel > 0 ? std::fmin(1.0, remaining / decel) : 1.0;
		const double ramp = std::fmin(1.0, static_cast<double>(elapsed) / kRampMs);
		const double power = ramp * std::fmin(maxPower, std::fmax(kBreakawayPower, maxPower * slope));
		// 由 s = Rθ 得到这一拍应有的航向。落后则加大差速，超前则收小，保留原转向。
		const double expected = turnDir * std::fmin(std::fabs(sweep), std::fmax(0.0, progress / radius));
		const double correction = kHeadingKp * (expected - turned);
		const double turn = turnDir * power * turnRatio;
		const double limit = std::fmin(0.2, std::fabs(turn) * 0.8);
		const double steering = turn + std::fmax(-limit, std::fmin(limit, correction));
		const double drive = driveDir * power * driveRatio;
		// 纠偏后等比缩放，保证两侧都遵守当前斜坡和 Power 上限。
		const double peak = std::fabs(drive) + std::fabs(steering);
		const double scale = peak > power ? power / peak : 1.0;
		left_motors.move((drive - steering) * scale);
		right_motors.move((drive + steering) * scale);
		pros::delay(static_cast<uint32_t>(std::fmin(kPeriodMs, std::ceil(timeout - elapsed))));
	}
	stop();
}

void GoArcCurve(float Power, Length Target, Time FullTime, Length Radius, Length DecelDist) {
	runArcCurve(Power, Target, std::nullopt, FullTime, Radius, DecelDist);
}

void GoArcCurve(float Power, Angle Target, Time FullTime, Length Radius, Length DecelDist) {
	runArcCurve(Power, 0_in, Target, FullTime, Radius, DecelDist);
}

// ============================================================
// LaserGoForWardCurve — 前置激光距离曲线直行（无 PID）
// ============================================================
static LaserDistanceReader frontLaserDistanceReader = nullptr;

void SetFrontLaserDistanceReader(LaserDistanceReader Reader) {
	frontLaserDistanceReader = Reader;
}

void LaserGoForWardCurve(float Power, float Target, float FullTime, float DecelDist) {
	constexpr uint32_t kRampTimeMs = 100;

	// SmartPort 尚未接入时保持失效安全，绝不在没有距离反馈时驱动底盘。
	if (frontLaserDistanceReader == nullptr || FullTime <= 0.0f) {
		left_motors.brake();
		right_motors.brake();
		return;
	}

	const uint32_t startTime = pros::millis();
	left_motors.setBrakeMode(lemlib::BrakeMode::BRAKE);
	right_motors.setBrakeMode(lemlib::BrakeMode::BRAKE);

	// 仅 autonomous 使用：超时、禁用或失去有效读数时立即退出。
	while (pros::millis() - startTime < FullTime && !pros::competition::is_disabled()) {
		const std::int32_t currentDistanceMm = frontLaserDistanceReader();
		auto command = laser_distance_curve::calculateCommand(
			Power, currentDistanceMm, Target, DecelDist);

		if (command.state != laser_distance_curve::CommandState::DRIVE) {
			break;
		}

		// 只限制起步冲击；接近目标时的双向减速由距离曲线负责。
		const uint32_t elapsed = pros::millis() - startTime;
		if (elapsed < kRampTimeMs) {
			command.power *= elapsed / static_cast<float>(kRampTimeMs);
		}

		left_motors.move(command.power);
		right_motors.move(command.power);
		pros::delay(3);
	}

	left_motors.brake();
	right_motors.brake();
}

// 仅 autonomous 使用，不得在 opcontrol 循环内调用。
void LaserGoForWardCurveIMU(float Power, float Target, float FullTime, float DecelDist,
	                         std::optional<Angle> Heading) {
	constexpr float kHeadingKp = 0.02f;       // 功率/度，需在实车上微调
	constexpr float kMaxHeadingPower = 0.2f; // 限制 IMU 纠偏对直行的影响
	constexpr uint32_t kRampTimeMs = 100;

	const float maxPower = fminf(fabs(Power), 1.0f);
	if (frontLaserDistanceReader == nullptr ||
	    !std::isfinite(Power) || maxPower <= 0.0f ||
	    !std::isfinite(Target) || Target <= 0.0f ||
	    !std::isfinite(FullTime) || FullTime <= 0.0f ||
	    !std::isfinite(DecelDist) || DecelDist <= 0.0f) {
		left_motors.brake();
		right_motors.brake();
		return;
	}

	const float heading = static_cast<float>(
		(Heading ? *Heading : imu.getRotation()).convert(deg));
	if (!std::isfinite(heading)) {
		left_motors.brake();
		right_motors.brake();
		return;
	}

	const uint32_t startTime = pros::millis();
	left_motors.setBrakeMode(lemlib::BrakeMode::BRAKE);
	right_motors.setBrakeMode(lemlib::BrakeMode::BRAKE);

	// 超时、禁用、到位、失去有效读数或传感器异常时退出。
	while (pros::millis() - startTime < FullTime && !pros::competition::is_disabled()) {
		const std::int32_t currentDistanceMm = frontLaserDistanceReader();
		auto command = laser_distance_curve::calculateCommand(
			Power, currentDistanceMm, Target, DecelDist);
		if (command.state != laser_distance_curve::CommandState::DRIVE ||
		    !std::isfinite(command.power)) {
			break;
		}

		const uint32_t elapsed = pros::millis() - startTime;
		if (elapsed < kRampTimeMs) {
			command.power *= elapsed / static_cast<float>(kRampTimeMs);
		}

		const float currentHeading = static_cast<float>(imu.getRotation().convert(deg));
		if (!std::isfinite(currentHeading)) break;

		// 正航向误差要求逆时针：左减、右加；倒车时仍用相同的转向符号。
		const float headingError = std::remainder(heading - currentHeading, 360.0f);
		if (!std::isfinite(headingError)) break;
		const float correctionLimit = fminf(kMaxHeadingPower, fabs(command.power) * 0.5f);
		const float correction = fmaxf(-correctionLimit,
		                               fminf(kHeadingKp * headingError, correctionLimit));
		// 给较快一侧留出纠偏余量，同时两侧功率不超过 Power、不反向。
		const float direction = command.power >= 0.0f ? 1.0f : -1.0f;
		const float base = direction * fminf(fabs(command.power), maxPower - fabs(correction));
		left_motors.move(base - correction);
		right_motors.move(base + correction);
		pros::delay(10);
	}

	left_motors.brake();
	right_motors.brake();
}

// ============================================================
// TurnCurve — IMU 航向功率-角度曲线转向（无 PID，摩擦不敏感版）
// ============================================================
void TurnCurve(float Power, float Target, float FullTime, float DecelDeg) {
	// 相对转角：以进入函数时的航向为基准（与 GoForWardCurve 的"从起点算距离"语义一致），正=逆时针
	const float startAngle = static_cast<float>(imu.getRotation().convert(deg));
	const float target = startAngle + Target;

	// 转向方向系数：+1 = 左负右正（与 LemLib turnTo 一致，正角速度=逆时针）
	// 若实测转向方向反了，把这里改成 -1.0f 即可
	constexpr float kTurnSign = -1.0f;

	// 保底功率：实测"刚好能转动"的功率，摩擦力大调高
	constexpr float kBreakawayPower = 0.15f;
	constexpr uint32_t kRampTimeMs = 100;  // 软启动斜坡时长（毫秒），减少起步打滑

	// 减速区角度（度），防 0 值除零
	const float decel = (fabs(DecelDeg) > 0.0f) ? fabs(DecelDeg) : 1.0f;

	uint32_t startTime = pros::millis();

	// 转向过程中用 BRAKE 模式，到位后 brake() 有阻力不会滑过
	left_motors.setBrakeMode(lemlib::BrakeMode::BRAKE);
	right_motors.setBrakeMode(lemlib::BrakeMode::BRAKE);

	while (pros::millis() - startTime < FullTime) {
		// 当前航向角 + 环绕误差（0/359 取最短路径）
		float cur = static_cast<float>(imu.getRotation().convert(deg));
		float e = target - cur;
		if (e > 180.0f)  e -= 360.0f;
		if (e < -180.0f) e += 360.0f;
		float absErr = fabs(e);
		// 方向按当前误差实时决定：过冲后自动反向回正
		const float dir = (e >= 0.0f) ? 1.0f : -1.0f;

		// 功率-角度曲线
		float out;
		if (absErr > decel) {
			out = dir * Power;  // 巡航段：满功率
		} else {
			// 减速段：按剩余角度线性降功率，但保留保底功率克服静摩擦
			out = dir * (Power * (absErr / decel));
			if (fabs(out) < kBreakawayPower) out = dir * kBreakawayPower;
		}

		// 软启动斜坡（前 kRampTimeMs 从 0 线性升到目标功率）
		uint32_t elapsed = pros::millis() - startTime;
		if (elapsed < kRampTimeMs) {
			out *= (elapsed / static_cast<float>(kRampTimeMs));
		}

		// 到位：误差 < 0.5° 直接刹停
		if (absErr < 0.5f) {
			break;
		}

		// 转向：左右轮反向（与 LemLib turnTo 一致：正角速度=逆时针=左负右正）
		left_motors.move(kTurnSign * -out);
		right_motors.move(kTurnSign * out);

		pros::delay(10);
	}

	// 刹停
	left_motors.brake();
	right_motors.brake();
}
