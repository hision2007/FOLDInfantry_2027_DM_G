// 由旧工程迁移；当前双板 Yaw 使用速度级联控制，旧单板路径仅保留作历史参考。
// 任务分工：
//   Chassis —— 只把 DT7 指令转发给 C 板（C 板跑完整底盘算法）。
//   Gimbal  —— BMI088 航向 + yaw 指令计算 + P1/P2 pitch 折叠/展开状态机。
//   Shoot   —— FDCAN3 上的两个 M3508 摩擦轮 + 一个 M2006 拨弹盘。
//   Manager —— 键鼠输入、BMI088 初始化。
// 旧单板实现保留为 Legacy*，没有挂到任务槽位。

#include "app_task.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "alg_gimbal_translation.h"
#include "alg_lpf.h"
#include "alg_yaw_velocity.h"
#include "app_chassis_link.h"
#include "app_protocol.h"
#include "app_referee.h"
#include "bsp_fdcan.h"
#include "bsp_uart.h"
#include "cmsis_os2.h"
#include "app_unit_test.h"
#include "dev_bmi088.h"
#include "dev_bmi088_yaw.h"
#include "dev_dji_dt7.h"
#include "dev_dji_motor.h"
#include "dev_dm_motor.h"
#include "fdcan.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"

// 上赛季Standard机器人的Skywalker版重写。这个文件集中覆盖四个RTOS任务入口，
// 方便后续将整车行为作为模板或范例整体替换。

enum {
  // 1U: 接入裁判系统；0U: 不接入裁判系统，使用本文件内默认参数。
  kStandardRefereeEnabled = 0U,
  // 只接底盘时先关闭云台、发射和视觉链路，只跑 DT7 + FDCAN1 板间链路。
  kStandardChassisEnabled = 1U,
  kStandardGimbalEnabled = 1U,
  kStandardShootEnabled = 1U,
  kStandardVisionEnabled = 0U,
  kStandardKeyboardMouseEnabled = 1U,
  kStandardRemoteSwitchSafeModeEnabled = 0U,
  // 单机测试掩码：kUnitTestNone = 整车正常运行（当前）。
  kStandardUnitTestMask = kUnitTestNone,
  kStandardManagerPeriodMs = 10,
  kStandardGimbalPeriodMs = 2,
  kStandardChassisPeriodMs = 2,
  kStandardShootPeriodMs = 2,
  // 板间链路：Chassis 任务 2ms 节拍，5 分频 = 每 10ms 发一帧。
  kStandardChassisLinkDivider = 5,
  kStandardMotorCount = 4,
  kStandardCanDataLength = 8,
  kStandardDt7OfflineTimeoutMs = 100,
  kStandardImuGyroZAxis = 2,
  // 达妙 yaw 使能维护（见 StandardYawKeepEnabled）
  kStandardDmEnableBootWindowMs = 1000,   // 上电后在这个窗口内每拍补发使能帧
  kStandardDmEnableRetryPeriodMs = 100,   // 反馈丢失后补发使能的周期
  kStandardDmFeedbackTimeoutMs = 500,     // 达妙反馈超时判定
  // 旧 GM6020 pitch 的 CAN 选择（只影响当前未启用的 Legacy 路径）：
  //   0 = FDCAN2
  //   1 = FDCAN1（反馈 0x20B、控制 0x2FE）
  //   ⚠ FDCAN1 已归板间链路专用，这里必须保持 0；恢复 Legacy 路径前
  //     还要先把旧 GM6020 pitch 和 P1/P2 的 CAN2 回调合并，否则会互相覆盖。
  kStandardPitchOnFdcan1 = 0,
};

// 试验：Pitch P1/P2 与发射三电机共用一路 FDCAN。
//   1 = 共用 FDCAN2（原 Pitch 口）：Pitch 两个电机线不动，发射三电机接到 FDCAN2；
//   0 = 恢复分离：Pitch FDCAN2 / 发射 FDCAN3。
// 共用时摩擦轮 ID 改为 3/4（反馈 0x203/0x204），把 0x201/0x202 留给
// Pitch 达妙使能帧，避免同 ID 冲突；M2006 拨弹盘 ID5（反馈 0x205）不变。
#ifndef kStandardPitchShootSharedCan
#define kStandardPitchShootSharedCan 1U
#endif
#if kStandardPitchShootSharedCan
#define kStandardSharedMotorCanHandle (&hfdcan2)
#define kStandardSharedMotorCanIndex 1U
#define kStandardPitchCanHandle kStandardSharedMotorCanHandle
#define kStandardShootCanHandle kStandardSharedMotorCanHandle
#else
#define kStandardPitchCanHandle StandardPitchCan()
#define kStandardShootCanHandle (&hfdcan3)
#endif

static const float kStandardChassisRadiusM = 0.15f;
static const float kStandardWheelRadiusM = 0.01f;
static const float kStandardMaxVxMps = 5.0f;
static const float kStandardMaxVyMps = 5.0f;
static const float kStandardMaxOmegaRadps = 10.0f;
static const float kStandardNoRefereeCurrentScale = 0.5f;
static const float kStandardChassisYawRateFeedbackKp = 0.5f;
static const float kStandardChassisAutoSpinOmegaRadps = 4.0f;
static const float kStandardChassisYawWheelDeadband = 0.05f;
static const float kStandardImuYawRateSign = 1.0f;
static const float kLegacyGimbalYawFieldKp = 6.0f;
static const float kLegacyGimbalYawMotorSign = 1.0f;
static const float kStandardGimbalYawRcSign = -1.0f;
static const float kStandardGimbalYawMaxOmegaRadps = 3.0f;
static const float kStandardGimbalYawDeadband = 0.05f;
// 实车标定确认：G 板原始 Z 陀螺与 C 板同为俯视逆时针为正，直接作为场地系
// 转角参与平移投影；不改变陀螺积分、拨轮、云台 Yaw/Pitch 或 C 板方向定义。
static const float kStandardGimbalYawWorldRotationSign = 1.0f;
// 上电时云台与底盘零点差（rad）。两者上电对齐时保持 0；不对齐时把实测
// 关节角填进来即可，不需要改底盘板。
static const float kStandardGimbalYawWorldOffsetRad = 0.0f;
static const float kStandardGimbalPitchRcSign = -1.0f;  // -1: 右摇杆上推 = pitch 上抬
static const float kStandardGimbalPitchMinRad = -(float)M_PI / 4.0f;
static const float kStandardGimbalPitchMaxRad = (float)M_PI / 4.0f;
static const float kStandardGimbalPitchMaxOmegaRadps = 1.5f;
static const float kStandardGimbalPitchDeadband = 0.05f;
static const float kStandardMouseYawRadPerCount = 0.0015f;
static const float kStandardMousePitchRadPerCount = 0.0008f;
static const float kStandardImuHeaterTargetTemperatureC = 40.0f;
static const float kStandardPitchOffsetRad = -1.66286434f;

// GM6020 pitch 速度反馈处理：
//   1rpm 量化台阶 ≈0.105rad/s，经速度环 kp 会放大成电流抖动 → 先低通；
//   误差小于 1.5 个量化台阶时视为"已到位"（把反馈当作目标值送 PID），
//   比例项不再跟着台阶来回打（不嗡），积分照常工作（不发软）。
static const float kStandardPitchSpeedLpfAlpha = 0.25f;  // 2ms 采样 ≈27Hz 截止
static const float kStandardPitchSpeedErrorDeadbandRadps = 0.16f;
static const float kStandardBulletFeedOmegaRadps = 500.0f;
static const float kStandardFrictionOmegaRadps = 400.0f;
static const float kStandardDefaultChassisPowerW = 100.0f;

// M3508底盘功率估计参数，保留旧车测试得到的基础模型。
static const float kStandardPowerK0 = 0.30f;
static const float kStandardPowerK1 = 0.37f;
static const float kStandardPowerK2 = 8.30f;
static const float kStandardPowerK3 = 0.0f;

static PidConfig g_standard_bmi088_heater_pid = {
    .kp = 0.20f,
    .ki = 0.03f,
    .kd = 0.0f,
    .sampling_time = 0.002f,
    .is_antiwindup_enabled = true,
    .output_max = 1.0f,
    .integral_max = 10.0f,
};

typedef struct {
  float vx;
  float vy;
  float omega_z;
} StandardVelocity;

typedef struct {
  StandardVelocity desired_velocity;
  StandardVelocity actual_velocity;
  float estimated_power;
  float yaw_angle;
  float target_yaw_angle;
  float yaw_rate;
  float control_dt;
  Bmi088Status imu_status;
  bool imu_ready;
} StandardChassisState;

typedef struct {
  float yaw_angle;
  float target_yaw_angle;
  float pitch_angle;
  float yaw_rate;
  float pitch_rate;
  float control_dt;
  Bmi088Status imu_status;
  bool imu_ready;
  uint32_t imu_last_tick;
  // 小陀螺：进入瞬间锁定的场地方向。G 板 IMU 在云台上，若每拍把目标
  // 跟住实测航向，P 项恒为 0，云台会以约一半车体转速漂移。
  float auto_spin_target;
  bool auto_spin_latched;
  float yaw_command_rate;  // direct joint-rate diagnostic, written by sender
  // Translation follows readable G-IMU samples, not stationary-calibration ready.
  GimbalTranslationHeading translation_heading;
} StandardGimbalState;

typedef struct {
  DjiMotor chassis_motor[kStandardMotorCount];
  DjiMotor friction_motor[2];
  DjiMotor bullet_feed_motor;
  DjiMotor pitch_motor;
  DmMotor yaw_motor;
  StandardChassisState chassis;
  StandardGimbalState gimbal;
  uint16_t bullet_count;
  uint32_t chassis_imu_last_tick;
  uint32_t gimbal_last_tick;
  uint32_t yaw_last_rx_tick;       // 最近一次收到达妙反馈的时刻（0 = 从未收到）
  uint32_t yaw_enable_start_tick;  // 初始化时刻（启动窗口内补发使能用）
  uint32_t yaw_reenable_tick;      // 最近一次补发使能帧的时刻
  uint32_t keyboard_mouse_last_frame_count;
  volatile bool is_initialized;
  volatile bool is_initializing;
  // 云台板独立初始化：只开 BMI088/加热，不碰旧单板的 FDCAN2 和达妙。
  volatile bool is_gimbal_initialized;
  volatile bool is_gimbal_initializing;
} StandardApp;

static StandardApp g_standard;
Bmi088YawObject g_imu_yaw; // nonblocking calibration and persistent diagnostics
static Lpf1stObject g_standard_pitch_speed_lpf;  // pitch 速度反馈低通

// Direct manual joint velocity; neither board IMU participates in Yaw control.
static const float kStandardMouseYawPendingMaxRad = 0.35f;
static float g_yaw_pending_mouse_delta;  // Manager produces, sender consumes

// ============================================================================
// 云台 pitch（P1 肩 / P2 肘）正式控制：Gimbal 任务内 2 ms 运行
// ============================================================================
enum {
  kStandardPitchP1Id = 1U,
  kStandardPitchP1MasterId = 0x11U,
  kStandardPitchP2Id = 2U,
  kStandardPitchP2MasterId = 0x12U,
};

static const float kStandardPitchP1Kp = 50.0f;
static const float kStandardPitchP1Kd = 2.0f;
static const float kStandardPitchP2Kp = 25.0f;
static const float kStandardPitchP2Kd = 1.0f;
static const float kStandardPitchModeMaxRateRadps = 1.2f;
static const float kStandardPitchModeAccelRadps2 = 2.5f;
static const float kStandardPitchModeToleranceRad = 0.05f;
static const uint32_t kStandardPitchModeTimeoutMs = 15000U;
static const float kStandardPitchStickDeadband = 0.05f;
static const float kStandardPitchStickRateMaxRadps = 1.5f;

// 折叠时底盘自动对准云台的参考位姿（β_fold，rad）。上电前人工把底盘/云台
// 摆到折叠参考位姿，C 板首帧有效反馈自动回零使该位姿相对角等于此值。
// 2026-12-18 实车平移航向微调：原 2.641479 rad 前推偏右约 3°，两板同步减小
// 3° (0.0523599 rad) 修正；物理折叠目标由每次上电的人工参考位姿锚定不变。
static const float kStandardFoldReferenceYawRad = 2.589119f;
// 底盘对准轨迹使用按剩余角度自适应时长的五次平滑曲线（零初末速度/加速度），
// 不再等待 pitch 的折叠时长：按最大角速度/角加速度限制计算最短平滑时长，
// 使底盘在 pitch 折叠完成前到位；符号首次折叠时用相对角反馈自检并记住。
static const float kStandardFoldAlignKp = 8.0f;
static const float kStandardFoldChassisMaxOmegaRadps = 7.0f;
static const float kStandardFoldChassisMaxAlphaRadps2 = 28.0f;
static const float kStandardFoldAlignDoneToleranceRad = 0.02f;
static const uint32_t kStandardFoldAlignSettleTimeoutMs = 2000U;

// 绝对目标/限幅，GDB 可调。
float g_standard_pitch_p1_folded = 1.65f;
float g_standard_pitch_p1_unfolded = 3.17f;
float g_standard_pitch_p2_collinear = -2.259f;
float g_standard_pitch_p2_forward = -0.734f;
float g_standard_pitch_p2_up_limit = -2.227f;
float g_standard_pitch_p2_down_limit = -0.289f;

typedef enum {
  kStandardPitchModeIdle = 0,
  kStandardPitchModeFoldingAlign,
  kStandardPitchModeFolding,
  kStandardPitchModeFolded,
  kStandardPitchModeUnfolding,
  kStandardPitchModeUnfolded,
} StandardPitchMode;

DmMotor g_standard_pitch_p1;
DmMotor g_standard_pitch_p2;
static StandardPitchMode g_standard_pitch_mode;
static bool g_standard_pitch_switch_armed;
static bool g_standard_pitch_transition_fault;
static float g_standard_pitch_transition_progress;
static float g_standard_pitch_transition_velocity;
static float g_standard_pitch_transition_start_p1;
static float g_standard_pitch_transition_start_p2;
static uint32_t g_standard_pitch_step_start_tick;
static bool g_standard_pitch_hold_prev;
// 无遥控/停机保持锁存：进入无指令状态时只捕获一次当前实际角作为 MIT 目标，
// 之后固定目标由 kp/kd 主动锁住，不再每拍把目标跟到实际角（那样等于没刚度）。
static bool g_standard_pitch_hold_latched;
static float g_standard_pitch_p1_cmd;
static float g_standard_pitch_p2_cmd;
static uint32_t g_standard_pitch_start_tick;
static bool g_standard_fold_align_active;
static bool g_standard_fold_align_initialized;
static bool g_standard_fold_align_detected;
static uint32_t g_standard_fold_align_start_tick;
static uint32_t g_standard_fold_align_duration_ms;
static float g_standard_fold_align_start_rel;
static float g_standard_fold_align_delta_rel;
static float g_standard_fold_align_commanded_delta;
static uint32_t g_standard_fold_align_last_command_tick;
static float g_standard_fold_align_rel_per_wz_sign = 1.0f;
static uint32_t g_standard_pitch_start_tick;
static uint32_t g_standard_pitch_last_enable_tick;
static uint32_t g_standard_pitch_p1_last_rx_tick;
static uint32_t g_standard_pitch_p2_last_rx_tick;
static bool g_standard_pitch_initialized;

static bool StandardIsUnitTestMode(void) {
  return (uint32_t)kStandardUnitTestMask != (uint32_t)kUnitTestNone;
}

static float StandardClamp(float value, float min, float max) {
  if (value > max) {
    return max;
  }
  if (value < min) {
    return min;
  }
  return value;
}

static float StandardRcNormalize(int16_t value) {
  return StandardClamp((float)value / 660.0f, -1.0f, 1.0f);
}

static float StandardApplyDeadband(float value, float deadband) {
  if (value > -deadband && value < deadband) {
    return 0.0f;
  }
  return value;
}

// 小陀螺：SW2 上位。SW1 已改作 pitch 折叠/展开，不能再兼任小陀螺。
static bool StandardAutoSpinIsEnabled(void) {
  return SwitchIsUp(g_dt7_object.rocker.sw2);
}

static float StandardWrapPi(float angle) {
  while (angle > (float)M_PI) {
    angle -= 2.0f * (float)M_PI;
  }
  while (angle < -(float)M_PI) {
    angle += 2.0f * (float)M_PI;
  }
  return angle;
}

static void StandardUpdateKeyboardMouseInput(void) {
  if (kStandardKeyboardMouseEnabled == 0U) {
    g_standard.keyboard_mouse_last_frame_count = Dt7FrameCount();
    return;
  }

  uint32_t frame_count = Dt7FrameCount();
  if (frame_count == g_standard.keyboard_mouse_last_frame_count) {
    return;
  }
  g_standard.keyboard_mouse_last_frame_count = frame_count;

  if ((uint32_t)(osKernelGetTickCount() - Dt7LastUpdateTick()) >
      (uint32_t)kStandardDt7OfflineTimeoutMs) {
    return;
  }
  // Publish mouse increments for the direct 100 Hz sender.
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  g_yaw_pending_mouse_delta = StandardClamp(
      g_yaw_pending_mouse_delta +
          (float)g_dt7_object.mouse.x * kStandardMouseYawRadPerCount,
      -kStandardMouseYawPendingMaxRad, kStandardMouseYawPendingMaxRad);
  if (primask == 0U) {
    __enable_irq();
  }
  g_standard.gimbal.pitch_angle -=
      (float)g_dt7_object.mouse.y * kStandardMousePitchRadPerCount;
}

static float StandardChassisYawRateCommand(void) {
  float wheel_input = StandardApplyDeadband(
      StandardRcNormalize(g_dt7_object.rocker.wheel),
      kStandardChassisYawWheelDeadband);
  // 实车反馈拨轮反向：只翻转拨轮项，不改 Q/E、小陀螺或云台 Yaw。
  float yaw_input = wheel_input - (float)g_dt7_object.key.q +
                    (float)g_dt7_object.key.e;
  float yaw_rate =
      StandardClamp(yaw_input, -1.0f, 1.0f) * kStandardMaxOmegaRadps;
  return StandardClamp(yaw_rate, -kStandardMaxOmegaRadps,
                       kStandardMaxOmegaRadps);
}

static float StandardGimbalYawRateCommand(void) {
  float yaw_input = YawRescaledDeadband(
      StandardRcNormalize(g_dt7_object.rocker.ch0),
      kStandardGimbalYawDeadband);
  float yaw_rate =
      kStandardGimbalYawRcSign * yaw_input * kStandardGimbalYawMaxOmegaRadps;
  return StandardClamp(yaw_rate, -kStandardGimbalYawMaxOmegaRadps,
                       kStandardGimbalYawMaxOmegaRadps);
}

static float StandardGimbalPitchRateCommand(void) {
  float pitch_input = StandardApplyDeadband(
      StandardRcNormalize(g_dt7_object.rocker.ch1),
      kStandardGimbalPitchDeadband);
  float pitch_rate = kStandardGimbalPitchRcSign * pitch_input *
                     kStandardGimbalPitchMaxOmegaRadps;
  return StandardClamp(pitch_rate, -kStandardGimbalPitchMaxOmegaRadps,
                       kStandardGimbalPitchMaxOmegaRadps);
}

static void StandardPackDjiCurrents(const DjiMotor *motor_0,
                                    const DjiMotor *motor_1,
                                    const DjiMotor *motor_2,
                                    const DjiMotor *motor_3,
                                    uint8_t tx_data[8]) {
  const DjiMotor *motors[4] = {motor_0, motor_1, motor_2, motor_3};
  memset(tx_data, 0, 8);
  for (uint8_t i = 0; i < 4U; i++) {
    if (motors[i] == NULL) {
      continue;
    }
    int16_t current_units = DjiMotorCurrentAmperesToUnits(
        motors[i]->type, motors[i]->state.given_current);
    tx_data[i * 2U] = (uint8_t)(current_units >> 8);
    tx_data[i * 2U + 1U] = (uint8_t)(current_units & 0xFFU);
  }
}

static void StandardFdcan2RxCallback(uint32_t std_id, uint8_t *rx_buffer) {
  switch (std_id) {
    case 0x201U:
      DjiMotorUpdate(&g_standard.friction_motor[0], rx_buffer);
      break;
    case 0x202U:
      DjiMotorUpdate(&g_standard.friction_motor[1], rx_buffer);
      break;
    case 0x20BU:
      DjiMotorUpdate(&g_standard.pitch_motor, rx_buffer);
      break;
    default:
      if (std_id == g_standard.yaw_motor.state.id ||
          std_id == g_standard.yaw_motor.state.master_id) {
        DmMotorUpdate(&g_standard.yaw_motor, rx_buffer);
        g_standard.yaw_last_rx_tick = osKernelGetTickCount();
      }
      break;
  }
}

static void StandardFdcan3RxCallback(uint32_t std_id, uint8_t *rx_buffer) {
  if (std_id >= 0x201U && std_id <= 0x204U) {
    DjiMotorUpdate(&g_standard.chassis_motor[std_id - 0x201U], rx_buffer);
  } else if (std_id == 0x205U) {
    DjiMotorUpdate(&g_standard.bullet_feed_motor, rx_buffer);
  }
}

// pitch 所在的总线（kStandardPitchOnFdcan1 选择）
static FDCAN_HandleTypeDef *StandardPitchCan(void) {
  return (kStandardPitchOnFdcan1 != 0U) ? &hfdcan1 : &hfdcan2;
}

// pitch 独占 FDCAN1 时的接收回调（GM6020 反馈 = 0x204 + ID，ID7 -> 0x20B）
static void StandardPitchRxCallback(uint32_t std_id, uint8_t *rx_buffer) {
  if (std_id == 0x20BU) {
    DjiMotorUpdate(&g_standard.pitch_motor, rx_buffer);
  }
}

static void StandardMotorInit(void) {
  static PidConfig m2006_speed_pid = {
      .kp = 1.515502929687f,
      .ki = 1.165771484375f,
      .kd = 0.0f,
      .sampling_time = 0.002f,
      .is_antiwindup_enabled = true,
      .output_max = 5.0f,
      .integral_max = 6.103515625f,
  };
  static PidConfig m3508_speed_pid = {
      .kp = 0.5515502929687f,
      .ki = 0.0f,
      .kd = 0.0f,
      .sampling_time = 0.002f,
      .is_antiwindup_enabled = true,
      .output_max = 14.6484375f,
      .integral_max = 6.103515625f,
  };
  static PidConfig gm6020_speed_pid = {
      .kp = 0.1f,
      .ki = 0.2f,
      .kd = 0.0f,  // 反馈量化 1rpm，不能用 D
      .sampling_time = 0.002f,
      .is_antiwindup_enabled = true,
      .output_max = 1.50f,   // 台测实测的电流上限（< 额定 1.62A）
      .integral_max = 1.20f,  // 积分最多贡献 ki*integral_max ≈ 0.12A
  };
  static PidConfig gm6020_position_pid = {
      .kp = 10.0f,  // (rad/s)/rad：0.1rad(5.7°) 误差 -> 1.0rad/s
      .ki = 0.0f,   // 位置环不加积分，消差交给速度环
      .kd = 0.0f,
      .sampling_time = 0.002f,
      .is_antiwindup_enabled = true,
      .output_max = 8.00f,  // 内环速度指令限幅 8rad/s ≈ 76rpm
      .integral_max = 8.00f,
  };
  for (uint8_t i = 0; i < kStandardMotorCount; i++) {
    DjiMotorInit(&g_standard.chassis_motor[i], kDjiMotorM3508,
                 kDjiMotorModeSpeed, &m3508_speed_pid, NULL);
  }
  DjiMotorInit(&g_standard.friction_motor[0], kDjiMotorM3508,
               kDjiMotorModeSpeed, &m3508_speed_pid, NULL);
  DjiMotorInit(&g_standard.friction_motor[1], kDjiMotorM3508,
               kDjiMotorModeSpeed, &m3508_speed_pid, NULL);
  DjiMotorInit(&g_standard.bullet_feed_motor, kDjiMotorM2006,
               kDjiMotorModeSpeed, &m2006_speed_pid, NULL);
  DjiMotorInit(&g_standard.pitch_motor, kDjiMotorGm6020,
               kDjiMotorModePosition, &gm6020_speed_pid,
               &gm6020_position_pid);
  Lpf1stInit(&g_standard_pitch_speed_lpf, kStandardPitchSpeedLpfAlpha);
  // 达妙 J4310（云台 yaw）：CAN ID = 6，主机(Master) ID = 0x11。
  //   速度控制帧 = 0x200 + 0x06 = 0x206；反馈帧 = 主机 ID = 0x11。
  //   CAN ID 选 6 是为了避开摩擦轮反馈帧 0x201/0x202，免得同 ID 双向仲裁。
  //   ⚠ 电机侧（达妙上位机）也要设成 CAN ID=6 / 主机 ID=0x11，否则收不到反馈。
  DmMotorInit(&g_standard.yaw_motor, kDmMotorTypeJ4310, kDmMotorModeVelocity,
              0x06U, 0x11U);
}

static void StandardSharedInit(void) {
  if (g_standard.is_initialized) {
    return;
  }

  uint32_t lock = osKernelLock();
  if (g_standard.is_initialized || g_standard.is_initializing) {
    (void)osKernelRestoreLock(lock);
    while (!g_standard.is_initialized) {
      osDelay(1);
    }
    return;
  }
  memset(&g_standard, 0, sizeof(g_standard));
  g_standard.is_initializing = true;
  (void)osKernelRestoreLock(lock);

  StandardMotorInit();
  if (kStandardGimbalEnabled != 0U && kStandardPitchOnFdcan1 != 0U) {
    FdcanInit(&hfdcan1, StandardPitchRxCallback);  // pitch 独占 FDCAN1
  }
  if (kStandardGimbalEnabled != 0U || kStandardShootEnabled != 0U) {
    FdcanInit(&hfdcan2, StandardFdcan2RxCallback);
  }
  // FDCAN1 现在归 app_chassis_link 的板间链路所有。恢复云台/发射任务时不要
  // 在 FDCAN1 上重新 FdcanInit，否则会覆盖链路的接收回调。FDCAN3 归正式发射
  // 任务所有；下面这段只在 BOARD_LINK_USE_CAN == 0（UART 回退）时给旧底盘/
  // 发射使用，届时会与 StandardShootInit() 抢 CAN3，不应同时启用。
  if ((kStandardChassisEnabled != 0U || kStandardShootEnabled != 0U) &&
      (BOARD_LINK_USE_CAN == 0)) {
    FdcanInit(&hfdcan3, StandardFdcan3RxCallback);
  }
  UartInit(&huart5, Dt7RxCallback);
  if (kStandardVisionEnabled != 0U) {
    UartInit(&huart10, VisionProtocolRxCallback);
  }
  if (kStandardRefereeEnabled != 0U) {
    RefereeInit(&g_referee, &huart1, &huart1);
  }
  if (kStandardChassisEnabled != 0U) {
    g_standard.chassis.imu_status = Bmi088Init(&g_bmi088, &hspi2);
    if (g_standard.chassis.imu_status == kBmi088NoError) {
      Bmi088HeaterInit(&g_bmi088, &htim3, TIM_CHANNEL_4,
                       &g_standard_bmi088_heater_pid,
                       kStandardImuHeaterTargetTemperatureC);
      g_standard.chassis.imu_status =
          Bmi088CalibrateGyroOffset(&g_bmi088, 300U, 1U);
      g_standard.chassis.imu_ready =
          g_standard.chassis.imu_status == kBmi088NoError;
    }
    g_standard.chassis.target_yaw_angle = g_standard.chassis.yaw_angle;
    g_standard.gimbal.target_yaw_angle = g_standard.chassis.target_yaw_angle;
  }
  g_standard.gimbal.pitch_angle = kStandardPitchOffsetRad;

  if (kStandardGimbalEnabled != 0U) {
    uint8_t tx_data[kStandardCanDataLength] = {0};
    DmMotorPackEnable(&g_standard.yaw_motor, tx_data);
    FdcanTransmit(&hfdcan2, tx_data, kStandardCanDataLength,
                  DmMotorTxId(&g_standard.yaw_motor));
    // 记录初始化时刻：StandardYawKeepEnabled() 会在这个窗口内持续补发使能帧
    g_standard.yaw_enable_start_tick = osKernelGetTickCount();
  }
  g_standard.chassis_imu_last_tick = osKernelGetTickCount();
  g_standard.gimbal_last_tick = osKernelGetTickCount();
  g_standard.is_initialized = true;
  g_standard.is_initializing = false;
}

// ============================================================================
// 云台板独立初始化：只开 BMI088/加热，不初始化 FDCAN2、GM6020 和本地达妙。
// 由 ManagerTaskInit（BelowNormal）初始化芯片；标定在 Gimbal 任务中逐拍执行。
// ============================================================================
static void StandardGimbalSharedInit(void) {
  if (g_standard.is_gimbal_initialized) {
    return;
  }

  g_standard.is_gimbal_initializing = true;
  g_standard.gimbal.yaw_angle = 0.0f;
  g_standard.gimbal.target_yaw_angle = 0.0f;
  g_standard.gimbal.pitch_angle = 0.0f;
  g_standard.gimbal.yaw_rate = 0.0f;
  g_standard.gimbal.pitch_rate = 0.0f;
  g_standard.gimbal.control_dt = 0.0f;
  g_standard.gimbal.imu_ready = false;
  g_standard.gimbal.auto_spin_target = 0.0f;
  g_standard.gimbal.auto_spin_latched = false;
  g_standard.gimbal.yaw_command_rate = 0.0f;
  g_standard.gimbal.translation_heading = (GimbalTranslationHeading){0};

  g_standard.gimbal.imu_status = Bmi088Init(&g_bmi088, &hspi2);
  if (g_standard.gimbal.imu_status == kBmi088NoError) {
    Bmi088HeaterInit(&g_bmi088, &htim3, TIM_CHANNEL_4,
                     &g_standard_bmi088_heater_pid,
                     kStandardImuHeaterTargetTemperatureC);
  }
  g_standard.gimbal.target_yaw_angle = g_standard.gimbal.yaw_angle;
  g_standard.gimbal.imu_last_tick = osKernelGetTickCount();
  Bmi088YawInit(&g_imu_yaw, g_standard.gimbal.imu_last_tick,
                 kStandardImuGyroZAxis, kStandardImuYawRateSign);
  if (g_bmi088.is_inited) g_standard.gimbal.imu_status = g_imu_yaw.status;
  // 标定期间收到的 DT7 帧不补算鼠标增量。
  g_standard.keyboard_mouse_last_frame_count = Dt7FrameCount();

  if (kStandardVisionEnabled != 0U) {
    UartInit(&huart10, VisionProtocolRxCallback);
  }
  if (kStandardRefereeEnabled != 0U) {
    RefereeInit(&g_referee, &huart1, &huart1);
  }

  g_standard.is_gimbal_initializing = false;
  g_standard.is_gimbal_initialized = true;
}

// 云台航向只用 Z 轴陀螺积分，和旧单板一致；加热片控制跟随本任务 2 ms 节拍。
static void StandardGimbalImuUpdate(void) {
  uint32_t now = osKernelGetTickCount();
  uint32_t elapsed_ms = now - g_standard.gimbal.imu_last_tick;
  g_standard.gimbal.imu_last_tick = now;
  g_standard.gimbal.control_dt = (float)elapsed_ms * 0.001f;

  // Poll even while uncalibrated: each stable window can recover readiness.
  Bmi088YawUpdate(&g_imu_yaw, &g_bmi088, now);
  g_standard.gimbal.imu_status = g_imu_yaw.status;
  g_standard.gimbal.imu_ready = g_imu_yaw.ready;
  g_standard.gimbal.yaw_angle = g_imu_yaw.angle;
  g_standard.gimbal.yaw_rate = g_imu_yaw.rate;

  // A real G rotation can keep the old stationary calibration pending forever.
  // Track translation from the readable sample regardless of that ready flag;
  // never replace this angle with the calibration estimator's initial zero.
  bool sample_available = g_bmi088.is_inited &&
      g_imu_yaw.phase != kBmi088YawReadFault &&
      g_imu_yaw.phase != kBmi088YawTimingFault;
  GimbalTranslationTrackImu(&g_standard.gimbal.translation_heading,
      kStandardImuYawRateSign * g_bmi088.corrected_gyro[kStandardImuGyroZAxis],
      g_standard.gimbal.control_dt, sample_available);
}


// The only mechanism condition is Pitch unfolded; otherwise send joint zero.
static bool StandardPitchYawAllowed(void) {
  return g_standard_pitch_mode == kStandardPitchModeUnfolded;
}

static float StandardManualYawRate(void) {
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  float mouse_delta = g_yaw_pending_mouse_delta;
  g_yaw_pending_mouse_delta = 0.0f;
  if (primask == 0U) __enable_irq();
  if (!StandardPitchYawAllowed()) return 0.0f;
  float dt = (float)(kStandardChassisPeriodMs * kStandardChassisLinkDivider) * 0.001f;
  return StandardClamp(StandardGimbalYawRateCommand() + mouse_delta / dt,
      -kStandardGimbalYawMaxOmegaRadps, kStandardGimbalYawMaxOmegaRadps);
}

// ============================================================================
// 云台 pitch：P1 肩 / P2 肘
// ============================================================================
static bool StandardPitchFeedbackAlive(uint32_t last_tick, uint32_t now) {
  return last_tick != 0U &&
         (uint32_t)(now - last_tick) <= (uint32_t)kStandardDmFeedbackTimeoutMs;
}

// 达妙特殊命令 0xFF...0xFC：基础 ID 和速度模式 ID 都发，兼容两种固件。
static void StandardPitchEnable(void) {
  uint8_t cmd[8];
  memset(cmd, 0xFF, 7);
  cmd[7] = 0xFC;
  FdcanTransmit(kStandardPitchCanHandle, cmd, 8U,
                (uint32_t)kStandardPitchP1Id);
  FdcanTransmit(kStandardPitchCanHandle, cmd, 8U,
                (uint32_t)kStandardPitchP2Id);
  // 0x201/0x202 在共用总线上已由摩擦轮迁到 ID3/4 让出。
  FdcanTransmit(kStandardPitchCanHandle, cmd, 8U,
                0x200U + (uint32_t)kStandardPitchP1Id);
  FdcanTransmit(kStandardPitchCanHandle, cmd, 8U,
                0x200U + (uint32_t)kStandardPitchP2Id);
}

// 把目标角折算到离当前反馈最近的 2π 分支，避免 P1 为了追同一个物理位置再转一圈。
static float StandardPitchNearest2Pi(float target, float current) {
  const float two_pi = 2.0f * (float)M_PI;
  while (target - current > (float)M_PI) {
    target -= two_pi;
  }
  while (target - current < -(float)M_PI) {
    target += two_pi;
  }
  return target;
}

// 梯形速度曲线单步：*position 向 target 运动，先按 accel 加速到 max_rate，
// 中段匀速，接近目标时按同一 accel 减速，终点速度为 0。
// *velocity 为调用者持久保存的速度状态，单位与 position 一致（per second）。
static float StandardPitchTrapezoidStep(float *position, float *velocity,
                                        float target, float max_rate,
                                        float accel, float dt) {
  if (position == NULL || velocity == NULL) {
    return 0.0f;
  }
  if (!isfinite(*position) || !isfinite(*velocity) || !isfinite(target) ||
      !isfinite(max_rate) || max_rate <= 0.0f ||
      !isfinite(accel) || accel <= 0.0f ||
      !isfinite(dt) || dt <= 0.0f) {
    *velocity = 0.0f;
    return *position;
  }
  float error = target - *position;
  if (fabsf(error) <= 1e-6f) {
    *position = target;
    *velocity = 0.0f;
    return *position;
  }
  float direction = error > 0.0f ? 1.0f : -1.0f;
  float remaining = fabsf(error);
  // 离散可刹停速度：保证走完这一步后，剩余距离仍够按同一 accel 减速到 0。
  float braking_speed =
      -accel * dt +
      sqrtf(accel * accel * dt * dt + 2.0f * accel * remaining);
  float target_speed = direction * fminf(max_rate, braking_speed);
  float max_dv = accel * dt;
  float dv = target_speed - *velocity;
  if (dv > max_dv) {
    dv = max_dv;
  } else if (dv < -max_dv) {
    dv = -max_dv;
  }
  float velocity_next = *velocity + dv;
  if (direction * velocity_next > braking_speed) {
    velocity_next = direction * braking_speed;
  }
  float position_next = *position + velocity_next * dt;
  if ((target - position_next) * direction <= 0.0f) {
    *position = target;
    *velocity = 0.0f;
    return *position;
  }
  *position = position_next;
  *velocity = velocity_next;
  return *position;
}

// 开始一次 0..1 过渡；起点取当前命令角，进度与速度清零。
static void StandardPitchStartTransition(void) {
  g_standard_pitch_transition_progress = 0.0f;
  g_standard_pitch_transition_velocity = 0.0f;
  g_standard_pitch_transition_start_p1 = g_standard_pitch_p1_cmd;
  g_standard_pitch_transition_start_p2 = g_standard_pitch_p2_cmd;
}

// 当前过渡模式的目标端点；P1 取离过渡起点最近的 2π 分支。
static void StandardPitchTransitionTargets(float *p1_target,
                                           float *p2_target) {
  if (g_standard_pitch_mode == kStandardPitchModeFolding) {
    *p1_target = g_standard_pitch_p1_folded;
    *p2_target = g_standard_pitch_p2_collinear;
  } else {
    *p1_target = g_standard_pitch_p1_unfolded;
    *p2_target = g_standard_pitch_p2_forward;
  }
  *p1_target = StandardPitchNearest2Pi(
      *p1_target, g_standard_pitch_transition_start_p1);
}

// 折叠开始时只置位请求；实际起点/角度在 Chassis 任务首拍拿到有效编码器
// 相对角后初始化，并按剩余角度计算底盘对准时长。
static void StandardFoldAlignStart(uint32_t now) {
  g_standard_fold_align_active = true;
  g_standard_fold_align_initialized = false;
  g_standard_fold_align_detected = false;
  g_standard_fold_align_start_tick = now;
  g_standard_fold_align_duration_ms = 0U;
  g_standard_fold_align_start_rel = 0.0f;
  g_standard_fold_align_delta_rel = 0.0f;
  g_standard_fold_align_commanded_delta = 0.0f;
  g_standard_fold_align_last_command_tick = now;
}

// 折叠底盘对准命令（G Chassis 任务 10ms 调用）。返回 true 时调用方必须
// 清零平移/小陀螺、仅发 *wz_normalized，并在 0x101 置 world_hold 让 C 保向。
// 相对角 feedback 或 C 板 IMU 保向能力丢失、或离开折叠/已折叠过渡态会立即
// 中止，不盲转。pitch 折叠完成后若底盘尚有小偏差，继续保向补齐一小段时间。
static bool StandardFoldAlignChassisCommand(float current_rel,
                                            bool encoder_available,
                                            uint32_t now,
                                            float *wz_normalized) {
  if (wz_normalized == NULL) {
    return false;
  }
  *wz_normalized = 0.0f;
  if (!g_standard_fold_align_active) {
    return false;
  }
  if (g_standard_pitch_mode != kStandardPitchModeFoldingAlign &&
      g_standard_pitch_mode != kStandardPitchModeFolding &&
      g_standard_pitch_mode != kStandardPitchModeFolded) {
    g_standard_fold_align_active = false;
    g_standard_fold_align_initialized = false;
    return false;
  }
  if (!encoder_available || !isfinite(current_rel)) {
    g_standard_fold_align_active = false;
    g_standard_fold_align_initialized = false;
    return false;
  }
  current_rel = StandardWrapPi(current_rel);
  if (!g_standard_fold_align_initialized) {
    g_standard_fold_align_start_rel = current_rel;
    g_standard_fold_align_delta_rel =
        StandardWrapPi(kStandardFoldReferenceYawRad - current_rel);
    float magnitude = fabsf(g_standard_fold_align_delta_rel);
    // 五次曲线峰值速度 1.875*Δ/T，峰值加速度 5.7735*Δ/T²。
    float t_velocity =
        1.875f * magnitude / kStandardFoldChassisMaxOmegaRadps;
    float t_accel = sqrtf(5.77350269f * magnitude /
                          kStandardFoldChassisMaxAlphaRadps2);
    float duration_s = fmaxf(t_velocity, t_accel);
    if (duration_s < 0.2f) {
      duration_s = 0.2f;
    }
    uint32_t duration_ms = (uint32_t)(duration_s * 1000.0f + 0.999f);
    if (duration_ms < 1U) {
      duration_ms = 1U;
    }
    g_standard_fold_align_duration_ms = duration_ms;
    g_standard_fold_align_detected = false;
    g_standard_fold_align_commanded_delta = 0.0f;
    g_standard_fold_align_last_command_tick = now;
    g_standard_fold_align_initialized = true;
  }
  float command_dt_ms =
      (float)(uint32_t)(now - g_standard_fold_align_last_command_tick);
  g_standard_fold_align_last_command_tick = now;
  if (command_dt_ms > 50.0f) {
    command_dt_ms = 50.0f;
  }
  float command_dt = command_dt_ms * 0.001f;
  float duration_s = (float)g_standard_fold_align_duration_ms * 0.001f;
  uint32_t elapsed_ms = now - g_standard_fold_align_start_tick;
  float t = (duration_s > 0.0f)
                ? ((float)elapsed_ms * 0.001f / duration_s)
                : 1.0f;
  bool profile_done = t >= 1.0f;
  if (t < 0.0f) {
    t = 0.0f;
  } else if (t > 1.0f) {
    t = 1.0f;
  }
  // 五次平滑曲线 s(t)=6t^5-15t^4+10t^3：初末速度/加速度均为 0。
  float t2 = t * t;
  float t3 = t2 * t;
  float s = t3 * (10.0f + t * (-15.0f + 6.0f * t));
  float desired_rel =
      g_standard_fold_align_start_rel + g_standard_fold_align_delta_rel * s;
  float desired_rate = 0.0f;
  if (!profile_done && duration_s > 0.0f) {
    float one_minus_t = 1.0f - t;
    float ds_dt = 30.0f * t2 * one_minus_t * one_minus_t / duration_s;
    desired_rate = g_standard_fold_align_delta_rel * ds_dt;
  }
  float error = StandardWrapPi(desired_rel - current_rel);
  bool aligned = fabsf(error) <= kStandardFoldAlignDoneToleranceRad;
  bool folded = g_standard_pitch_mode == kStandardPitchModeFolded;
  if (folded && profile_done && aligned) {
    g_standard_fold_align_active = false;
    g_standard_fold_align_initialized = false;
    *wz_normalized = 0.0f;
    return false;
  }
  if (folded && elapsed_ms > g_standard_fold_align_duration_ms +
                                  kStandardFoldAlignSettleTimeoutMs) {
    g_standard_fold_align_active = false;
    g_standard_fold_align_initialized = false;
    *wz_normalized = 0.0f;
    return false;
  }
  if (profile_done && aligned) {
    return true;  // 保持 world_hold 直到 pitch 也完成折叠
  }
  // 首次运动方向自检：累计“未乘符号的期望相对角变化”与实测相对角变化；
  // 若两者反向，说明车轮 wz 与相对角的实际关系与当前符号相反，立即翻转并
  // 记住。阈值覆盖小角度目标，避免默认符号错误时积分/误差项反向发散。
  if (!g_standard_fold_align_detected) {
    float actual_delta =
        StandardWrapPi(current_rel - g_standard_fold_align_start_rel);
    if (elapsed_ms >= 50U &&
        fabsf(g_standard_fold_align_commanded_delta) >= 0.01f &&
        fabsf(actual_delta) >= 0.005f) {
      if (g_standard_fold_align_commanded_delta * actual_delta < 0.0f) {
        g_standard_fold_align_rel_per_wz_sign =
            -g_standard_fold_align_rel_per_wz_sign;
      }
      g_standard_fold_align_detected = true;
    }
  }
  float rate_cmd = desired_rate + kStandardFoldAlignKp * error;
  if (isfinite(rate_cmd)) {
    g_standard_fold_align_commanded_delta += rate_cmd * command_dt;
  }
  float omega_cmd = g_standard_fold_align_rel_per_wz_sign * rate_cmd;
  omega_cmd = StandardClamp(omega_cmd, -kStandardFoldChassisMaxOmegaRadps,
                            kStandardFoldChassisMaxOmegaRadps);
  *wz_normalized =
      StandardClamp(omega_cmd / kStandardMaxOmegaRadps, -1.0f, 1.0f);
  return true;
}

#if !kStandardPitchShootSharedCan
// FDCAN2 接收：P1 主 ID 0x11，P2 主 ID 0x12。
static void StandardDmPitchRxCallback(uint32_t std_id, uint8_t *rx_buffer) {
  if (rx_buffer == NULL ||
      g_fdcan_object[1].rx_header.DataLength != FDCAN_DLC_BYTES_8) {
    return;
  }
  uint32_t now = osKernelGetTickCount();
  if (std_id == (uint32_t)kStandardPitchP1MasterId &&
      (rx_buffer[0] & 0x0FU) == (uint8_t)kStandardPitchP1Id) {
    DmMotorUpdate(&g_standard_pitch_p1, rx_buffer);
    g_standard_pitch_p1_last_rx_tick = now;
  } else if (std_id == (uint32_t)kStandardPitchP2MasterId &&
             (rx_buffer[0] & 0x0FU) == (uint8_t)kStandardPitchP2Id) {
    DmMotorUpdate(&g_standard_pitch_p2, rx_buffer);
    g_standard_pitch_p2_last_rx_tick = now;
  }
}
#endif

#if kStandardPitchShootSharedCan
static bool g_standard_pitch_shoot_can_initialized;
static void StandardPitchShootSharedRxCallback(uint32_t std_id,
                                               uint8_t *rx_buffer);

static void StandardPitchShootSharedCanInit(void) {
  uint32_t lock = osKernelLock();
  if (!g_standard_pitch_shoot_can_initialized) {
    g_standard_pitch_shoot_can_initialized = true;
    FdcanInit(kStandardSharedMotorCanHandle,
              StandardPitchShootSharedRxCallback);
  }
  (void)osKernelRestoreLock(lock);
}
#endif

static void StandardGimbalPitchInit(void) {
#if kStandardPitchShootSharedCan
  StandardPitchShootSharedCanInit();
#else
  FdcanInit(&hfdcan2, StandardDmPitchRxCallback);
#endif

  DmMotorInit(&g_standard_pitch_p1, kDmMotorTypeJ4310, kDmMotorModeMit,
              (uint32_t)kStandardPitchP1Id,
              (uint32_t)kStandardPitchP1MasterId);
  DmMotorInit(&g_standard_pitch_p2, kDmMotorTypeJ4310, kDmMotorModeMit,
              (uint32_t)kStandardPitchP2Id,
              (uint32_t)kStandardPitchP2MasterId);
  g_standard_pitch_p1.state.kp = kStandardPitchP1Kp;
  g_standard_pitch_p1.state.kd = kStandardPitchP1Kd;
  g_standard_pitch_p2.state.kp = kStandardPitchP2Kp;
  g_standard_pitch_p2.state.kd = kStandardPitchP2Kd;
  g_standard_pitch_p1.state.given_omega = 0.0f;
  g_standard_pitch_p2.state.given_omega = 0.0f;
  g_standard_pitch_p1.state.given_torque = 0.0f;
  g_standard_pitch_p2.state.given_torque = 0.0f;

  g_standard_pitch_mode = kStandardPitchModeIdle;
  g_standard_pitch_switch_armed = false;
  g_standard_pitch_transition_fault = false;
  g_standard_pitch_transition_progress = 0.0f;
  g_standard_pitch_transition_velocity = 0.0f;
  g_standard_pitch_transition_start_p1 = 0.0f;
  g_standard_pitch_transition_start_p2 = 0.0f;
  g_standard_pitch_hold_prev = false;
  g_standard_pitch_hold_latched = false;
  g_standard_pitch_p1_cmd = 0.0f;
  g_standard_pitch_p2_cmd = 0.0f;
  g_standard_pitch_initialized = false;
  g_standard_pitch_start_tick = osKernelGetTickCount();
  g_standard_pitch_step_start_tick = g_standard_pitch_start_tick;
  g_standard_pitch_last_enable_tick = 0U;
  g_standard_pitch_p1_last_rx_tick = 0U;
  g_standard_pitch_p2_last_rx_tick = 0U;
  g_standard_fold_align_active = false;
  g_standard_fold_align_initialized = false;
  g_standard_fold_align_detected = false;
  g_standard_fold_align_start_tick = 0U;
  g_standard_fold_align_duration_ms = 0U;
  g_standard_fold_align_start_rel = 0.0f;
  g_standard_fold_align_delta_rel = 0.0f;
  g_standard_fold_align_commanded_delta = 0.0f;
  g_standard_fold_align_last_command_tick = 0U;
  g_standard_fold_align_rel_per_wz_sign = 1.0f;
}

// 云台 pitch 2 ms 周期：使能维护、SW1 折叠/展开、同步等枪口角过渡、
// 展开模式 P2 油门 pitch，最后下发 P1/P2 MIT 帧。
static void StandardGimbalPitchUpdate(void) {
  uint32_t now = osKernelGetTickCount();
  bool p1_alive =
      StandardPitchFeedbackAlive(g_standard_pitch_p1_last_rx_tick, now);
  bool p2_alive =
      StandardPitchFeedbackAlive(g_standard_pitch_p2_last_rx_tick, now);

  bool in_boot = (uint32_t)(now - g_standard_pitch_start_tick) <=
                 (uint32_t)kStandardDmEnableBootWindowMs;
  bool lost = !p1_alive || !p2_alive;
  bool disabled = (g_standard_pitch_p1.state.error_code == 0U) ||
                  (g_standard_pitch_p2.state.error_code == 0U);
  bool retry_due = (uint32_t)(now - g_standard_pitch_last_enable_tick) >=
                   (uint32_t)kStandardDmEnableRetryPeriodMs;
  if (in_boot || ((lost || disabled) && retry_due)) {
    StandardPitchEnable();
    g_standard_pitch_last_enable_tick = now;
  }

  // 未收到两路新鲜、已使能的正常反馈，不能沿用上一次的展开许可。
  if (lost || g_standard_pitch_p1.state.error_code != 1U ||
      g_standard_pitch_p2.state.error_code != 1U) {
    g_standard_pitch_mode = kStandardPitchModeIdle;
    g_standard_pitch_switch_armed = false;
    g_standard_pitch_transition_velocity = 0.0f;
    g_standard_pitch_hold_prev = false;
    g_standard_pitch_hold_latched = false;
    g_standard_pitch_initialized = false;  // 恢复后从实测角保持，不追旧目标。
    g_standard_fold_align_active = false;
    g_standard_fold_align_initialized = false;
    return;
  }

  if (!g_standard_pitch_initialized) {
    g_standard_pitch_p1_cmd = g_standard_pitch_p1.state.angle;
    g_standard_pitch_p2_cmd = g_standard_pitch_p2.state.angle;
    g_standard_pitch_p1.state.given_angle = g_standard_pitch_p1_cmd;
    g_standard_pitch_p2.state.given_angle = g_standard_pitch_p2_cmd;
    g_standard_pitch_initialized = true;
  }

  const float dt = (float)kStandardGimbalPeriodMs * 0.001f;
  bool dt7_online = Dt7FrameCount() > 0U &&
                    (uint32_t)(now - Dt7LastUpdateTick()) <=
                        (uint32_t)kStandardDt7OfflineTimeoutMs;
  if (!dt7_online || SwitchIsDown(g_dt7_object.rocker.sw2)) {
    // DT7 掉线或 SW2 下位（整车停机）：进入时锁存一次当前实际角，之后
    // 固定目标主动锁住 P1/P2（MIT kp/kd），不再每拍跟随实测角。
    if (!g_standard_pitch_hold_latched) {
      g_standard_pitch_p1_cmd = g_standard_pitch_p1.state.angle;
      g_standard_pitch_p2_cmd = g_standard_pitch_p2.state.angle;
      g_standard_pitch_hold_latched = true;
    }
    g_standard_pitch_mode = kStandardPitchModeIdle;
    g_standard_pitch_switch_armed = false;
    g_standard_pitch_transition_velocity = 0.0f;
    g_standard_fold_align_active = false;
    g_standard_fold_align_initialized = false;
  } else {
    g_standard_pitch_hold_latched = false;
    bool sw_up = SwitchIsUp(g_dt7_object.rocker.sw1);
    bool sw_mid = SwitchIsMid(g_dt7_object.rocker.sw1);
    bool sw_down = SwitchIsDown(g_dt7_object.rocker.sw1);

    // SW1：下=折叠，中=展开，上=展开并启动发射（发射由 Shoot 任务直接读 SW1）。
    if (sw_down) {
      g_standard_pitch_switch_armed = true;
      if (!g_standard_pitch_hold_prev) {
        // 只在刚拨到下的那一下触发，避免每拍重启动过渡。
        g_standard_pitch_transition_fault = false;
        if (g_standard_pitch_mode == kStandardPitchModeUnfolded ||
            g_standard_pitch_mode == kStandardPitchModeUnfolding) {
          // 折叠前先回正：P1 保持展开位，P2 先回正前。
          g_standard_pitch_mode = kStandardPitchModeFoldingAlign;
          StandardPitchStartTransition();
          g_standard_pitch_step_start_tick = now;
          StandardFoldAlignStart(now);
        } else if (g_standard_pitch_mode == kStandardPitchModeIdle) {
          // 上电/故障恢复后位姿未知：先保持，下位只作为解锁。
          g_standard_pitch_transition_velocity = 0.0f;
          g_standard_pitch_p1_cmd = g_standard_pitch_p1.state.angle;
          g_standard_pitch_p2_cmd = g_standard_pitch_p2.state.angle;
        }
        // Folded/Folding/FoldingAlign：保持当前，继续折叠。
      }
      g_standard_pitch_hold_prev = true;
    } else {
      g_standard_pitch_hold_prev = false;
      if (g_standard_pitch_switch_armed && (sw_mid || sw_up)) {
        if (g_standard_pitch_mode == kStandardPitchModeIdle ||
            g_standard_pitch_mode == kStandardPitchModeFolded ||
            g_standard_pitch_mode == kStandardPitchModeFolding ||
            g_standard_pitch_mode == kStandardPitchModeFoldingAlign) {
          g_standard_pitch_mode = kStandardPitchModeUnfolding;
          StandardPitchStartTransition();
          g_standard_pitch_step_start_tick = now;
          g_standard_fold_align_active = false;
          g_standard_fold_align_initialized = false;
        }
      }
    }

    if (g_standard_pitch_mode == kStandardPitchModeFoldingAlign ||
        g_standard_pitch_mode == kStandardPitchModeFolding ||
        g_standard_pitch_mode == kStandardPitchModeUnfolding) {
      float target_p1 = 0.0f;
      float target_p2 = 0.0f;
      StandardPitchTransitionTargets(&target_p1, &target_p2);
      float delta_p1 =
          fabsf(target_p1 - g_standard_pitch_transition_start_p1);
      float delta_p2 =
          fabsf(target_p2 - g_standard_pitch_transition_start_p2);
      float max_delta = fmaxf(delta_p1, delta_p2);
      if (max_delta <= 1e-4f) {
        g_standard_pitch_transition_progress = 1.0f;
        g_standard_pitch_transition_velocity = 0.0f;
      } else {
        float max_s_rate = kStandardPitchModeMaxRateRadps / max_delta;
        float s_accel = kStandardPitchModeAccelRadps2 / max_delta;
        StandardPitchTrapezoidStep(&g_standard_pitch_transition_progress,
                                   &g_standard_pitch_transition_velocity,
                                   1.0f, max_s_rate, s_accel, dt);
      }
    }

    if (g_standard_pitch_mode == kStandardPitchModeUnfolded) {
      // 展开模式：P2 油门式 pitch，右摇杆 ch1 控制目标角速度。
      float stick = (float)g_dt7_object.rocker.ch1 / 660.0f;
      stick = StandardClamp(stick, -1.0f, 1.0f);
      if (stick > -kStandardPitchStickDeadband &&
          stick < kStandardPitchStickDeadband) {
        stick = 0.0f;
      }
      g_standard_pitch_p2_cmd +=
          (-stick) * kStandardPitchStickRateMaxRadps * dt;
      g_standard_pitch_p2_cmd =
          StandardClamp(g_standard_pitch_p2_cmd,
                        g_standard_pitch_p2_up_limit,
                        g_standard_pitch_p2_down_limit);
    }
  }

  float p1_desired = g_standard_pitch_p1_cmd;
  float p2_desired = g_standard_pitch_p2_cmd;
  switch (g_standard_pitch_mode) {
    case kStandardPitchModeFoldingAlign:
    case kStandardPitchModeFolding:
    case kStandardPitchModeUnfolding: {
      float target_p1 = 0.0f;
      float target_p2 = 0.0f;
      StandardPitchTransitionTargets(&target_p1, &target_p2);
      float s = g_standard_pitch_transition_progress;
      p1_desired = g_standard_pitch_transition_start_p1 +
                   s * (target_p1 - g_standard_pitch_transition_start_p1);
      p2_desired = g_standard_pitch_transition_start_p2 +
                   s * (target_p2 - g_standard_pitch_transition_start_p2);
      g_standard_pitch_p1_cmd = p1_desired;
      g_standard_pitch_p2_cmd = p2_desired;
      break;
    }
    case kStandardPitchModeFolded:
      p1_desired = StandardPitchNearest2Pi(
          g_standard_pitch_p1_folded, g_standard_pitch_p1_cmd);
      p2_desired = g_standard_pitch_p2_collinear;
      g_standard_pitch_p1_cmd = p1_desired;
      g_standard_pitch_p2_cmd = p2_desired;
      break;
    case kStandardPitchModeUnfolded:
      p1_desired = StandardPitchNearest2Pi(
          g_standard_pitch_p1_unfolded, g_standard_pitch_p1_cmd);
      p2_desired = g_standard_pitch_p2_cmd;
      g_standard_pitch_p1_cmd = p1_desired;
      break;
    case kStandardPitchModeIdle:
    default:
      p1_desired = g_standard_pitch_p1_cmd;
      p2_desired = g_standard_pitch_p2_cmd;
      break;
  }

  bool p1_reached =
      fabsf(p1_desired - g_standard_pitch_p1.state.angle) <=
      kStandardPitchModeToleranceRad;
  bool p2_reached =
      fabsf(p2_desired - g_standard_pitch_p2.state.angle) <=
      kStandardPitchModeToleranceRad;

  switch (g_standard_pitch_mode) {
    case kStandardPitchModeFoldingAlign:
      if (g_standard_pitch_transition_progress >= 1.0f && p1_reached &&
          p2_reached) {
        g_standard_pitch_mode = kStandardPitchModeFolding;
        StandardPitchStartTransition();
        g_standard_pitch_step_start_tick = now;
      }
      break;
    case kStandardPitchModeFolding:
      if (g_standard_pitch_transition_progress >= 1.0f && p1_reached &&
          p2_reached) {
        g_standard_pitch_mode = kStandardPitchModeFolded;
        // 底盘对准由 Chassis 任务在到位后释放；若尚有微小偏差继续补齐。
      }
      break;
    case kStandardPitchModeUnfolding:
      if (g_standard_pitch_transition_progress >= 1.0f && p1_reached &&
          p2_reached) {
        g_standard_pitch_mode = kStandardPitchModeUnfolded;
      }
      break;
    default:
      break;
  }

  if ((g_standard_pitch_mode == kStandardPitchModeFoldingAlign ||
       g_standard_pitch_mode == kStandardPitchModeFolding ||
       g_standard_pitch_mode == kStandardPitchModeUnfolding) &&
      (uint32_t)(now - g_standard_pitch_step_start_tick) >
          (uint32_t)kStandardPitchModeTimeoutMs) {
    g_standard_pitch_transition_fault = true;
    g_standard_pitch_mode = kStandardPitchModeIdle;
    g_standard_pitch_transition_velocity = 0.0f;
    g_standard_pitch_p1_cmd = g_standard_pitch_p1.state.angle;
    g_standard_pitch_p2_cmd = g_standard_pitch_p2.state.angle;
    g_standard_fold_align_active = false;
    g_standard_fold_align_initialized = false;
  }

  g_standard_pitch_p1.state.given_angle = g_standard_pitch_p1_cmd;
  g_standard_pitch_p1.state.given_omega = 0.0f;
  g_standard_pitch_p1.state.given_torque = 0.0f;
  g_standard_pitch_p2.state.given_angle = g_standard_pitch_p2_cmd;
  g_standard_pitch_p2.state.given_omega = 0.0f;
  g_standard_pitch_p2.state.given_torque = 0.0f;

  uint8_t data[8];
  DmMotorPackMit(&g_standard_pitch_p1, data);
  FdcanTransmit(kStandardPitchCanHandle, data, 8U,
                DmMotorTxId(&g_standard_pitch_p1));
  DmMotorPackMit(&g_standard_pitch_p2, data);
  FdcanTransmit(kStandardPitchCanHandle, data, 8U,
                DmMotorTxId(&g_standard_pitch_p2));
}

static float StandardEstimateChassisPower(void) {
  float sum_power = 0.0f;
  for (uint8_t i = 0; i < kStandardMotorCount; i++) {
    float current = g_standard.chassis_motor[i].state.given_current;
    float omega = g_standard.chassis_motor[i].state.omega;
    float torque = kStandardPowerK0 * current;
    float wheel_power = torque * omega + kStandardPowerK1 * fabsf(omega) +
                        kStandardPowerK2 * torque * torque +
                        kStandardPowerK3 / (float)kStandardMotorCount;
    if (wheel_power > 0.0f) {
      sum_power += wheel_power;
    }
  }
  return sum_power;
}

static void StandardApplyChassisPowerLimit(float max_power) {
  float command_power = StandardEstimateChassisPower();
  if (max_power <= 0.0f) {
    for (uint8_t i = 0; i < kStandardMotorCount; i++) {
      g_standard.chassis_motor[i].state.given_current = 0.0f;
    }
    g_standard.chassis.estimated_power = 0.0f;
    return;
  }

  if (command_power > max_power) {
    float scale = max_power / command_power;
    for (uint8_t i = 0; i < kStandardMotorCount; i++) {
      g_standard.chassis_motor[i].state.given_current *= scale;
    }
    g_standard.chassis.estimated_power = max_power;
  } else {
    g_standard.chassis.estimated_power = command_power;
  }
}

static float StandardChassisPowerLimit(void) {
  if (kStandardRefereeEnabled != 0U &&
      g_referee.game_robot_state.chassis_power_limit > 0U) {
    return (float)g_referee.game_robot_state.chassis_power_limit;
  }
  return kStandardDefaultChassisPowerW;
}

static void StandardChassisImuUpdate(void) {
  uint32_t now = osKernelGetTickCount();
  uint32_t elapsed_ms = now - g_standard.chassis_imu_last_tick;
  g_standard.chassis_imu_last_tick = now;
  g_standard.chassis.control_dt = (float)elapsed_ms * 0.001f;

  if (!g_standard.chassis.imu_ready) {
    return;
  }

  Bmi088Status status = Bmi088Update(&g_bmi088);
  if (g_bmi088.is_heater_enabled) {
    (void)Bmi088HeaterControl(&g_bmi088);
  }
  g_standard.chassis.imu_status = status;
  if (status != kBmi088NoError) {
    g_standard.chassis.imu_ready = false;
    g_standard.chassis.yaw_rate = 0.0f;
    g_standard.chassis.target_yaw_angle = g_standard.chassis.yaw_angle;
    return;
  }

  float yaw_rate =
      kStandardImuYawRateSign * g_bmi088.corrected_gyro[kStandardImuGyroZAxis];
  g_standard.chassis.yaw_rate = yaw_rate;
  g_standard.chassis.yaw_angle = StandardWrapPi(
      g_standard.chassis.yaw_angle + yaw_rate * (float)elapsed_ms * 0.001f);
}

static void StandardChassisKinematics(void) {
  float vx_input = -StandardRcNormalize(g_dt7_object.rocker.ch3) -
                   (float)g_dt7_object.key.w + (float)g_dt7_object.key.s;
  float vy_input = StandardRcNormalize(g_dt7_object.rocker.ch2) +
                   (float)g_dt7_object.key.a - (float)g_dt7_object.key.d;
  float desired_yaw_rate = StandardChassisYawRateCommand();
  bool auto_spin_enabled = StandardAutoSpinIsEnabled();
  if (auto_spin_enabled) {
    if (g_standard.chassis.imu_ready) {
      g_standard.chassis.target_yaw_angle = g_standard.chassis.yaw_angle;
    }
    desired_yaw_rate += kStandardChassisAutoSpinOmegaRadps;
    desired_yaw_rate = StandardClamp(desired_yaw_rate, -kStandardMaxOmegaRadps,
                                     kStandardMaxOmegaRadps);
  }

  g_standard.chassis.desired_velocity.vx =
      StandardClamp(vx_input, -1.0f, 1.0f) * kStandardMaxVxMps;
  g_standard.chassis.desired_velocity.vy =
      StandardClamp(vy_input, -1.0f, 1.0f) * kStandardMaxVyMps;
  g_standard.chassis.desired_velocity.omega_z = desired_yaw_rate;

  float field_vx = g_standard.chassis.desired_velocity.vx;
  float field_vy = g_standard.chassis.desired_velocity.vy;
  float yaw = g_standard.chassis.imu_ready ? g_standard.chassis.yaw_angle : 0.0f;
  float cos_yaw = cosf(yaw);
  float sin_yaw = sinf(yaw);
  float vx = cos_yaw * field_vx + sin_yaw * field_vy;
  float vy = -sin_yaw * field_vx + cos_yaw * field_vy;
  float wz = desired_yaw_rate;
  if (g_standard.chassis.imu_ready) {
    wz += kStandardChassisYawRateFeedbackKp *
          (desired_yaw_rate - g_standard.chassis.yaw_rate);
  }
  wz = StandardClamp(wz, -kStandardMaxOmegaRadps, kStandardMaxOmegaRadps);
  g_standard.chassis.actual_velocity.vx = vx;
  g_standard.chassis.actual_velocity.vy = vy;
  g_standard.chassis.actual_velocity.omega_z = g_standard.chassis.yaw_rate;
  float rotation_speed = wz * kStandardChassisRadiusM;

  g_standard.chassis_motor[0].state.given_omega =
      (-0.707f * vx + 0.707f * vy + rotation_speed) /
      kStandardWheelRadiusM;
  g_standard.chassis_motor[1].state.given_omega =
      (-0.707f * vx - 0.707f * vy + rotation_speed) /
      kStandardWheelRadiusM;
  g_standard.chassis_motor[2].state.given_omega =
      (0.707f * vx - 0.707f * vy + rotation_speed) /
      kStandardWheelRadiusM;
  g_standard.chassis_motor[3].state.given_omega =
      (0.707f * vx + 0.707f * vy + rotation_speed) / kStandardWheelRadiusM;
}

static void StandardChassisControl(void) {
  StandardChassisImuUpdate();
  StandardChassisKinematics();

  for (uint8_t i = 0; i < kStandardMotorCount; i++) {
    DjiMotorCurrentCalculate(&g_standard.chassis_motor[i]);
  }
  if (kStandardRefereeEnabled != 0U) {
    StandardApplyChassisPowerLimit(StandardChassisPowerLimit());
  } else {
    for (uint8_t i = 0; i < kStandardMotorCount; i++) {
      g_standard.chassis_motor[i].state.given_current *=
          kStandardNoRefereeCurrentScale;
    }
    g_standard.chassis.estimated_power = StandardEstimateChassisPower();
  }
  uint8_t tx_data[kStandardCanDataLength] = {0};
  StandardPackDjiCurrents(&g_standard.chassis_motor[0],
                          &g_standard.chassis_motor[1],
                          &g_standard.chassis_motor[2],
                          &g_standard.chassis_motor[3], tx_data);
  FdcanTransmit(&hfdcan3, tx_data, kStandardCanDataLength, 0x200U);
}

// pitch 闭环计算：速度反馈先低通 + 误差死区（治 1rpm 量化引起的静止嗡声），
// 上报仍用真实反馈值。
static void StandardPitchCurrentCalculate(void) {
  float raw_omega = g_standard.pitch_motor.state.omega;
  float feedback = Lpf1stUpdate(&g_standard_pitch_speed_lpf, raw_omega);
  if (fabsf(g_standard.pitch_motor.state.given_omega - feedback) <
      kStandardPitchSpeedErrorDeadbandRadps) {
    feedback = g_standard.pitch_motor.state.given_omega;
  }
  g_standard.pitch_motor.state.omega = feedback;
  DjiMotorCurrentCalculate(&g_standard.pitch_motor);
  g_standard.pitch_motor.state.omega = raw_omega;
}

static void StandardGimbalControl(void) {
  if (g_vision_to_gimbal.mode == 1U || g_vision_to_gimbal.mode == 2U) {
    g_standard.gimbal.yaw_rate = g_vision_to_gimbal.yaw_velocity;
    g_standard.gimbal.pitch_angle =
        g_vision_to_gimbal.pitch + kStandardPitchOffsetRad;
    g_standard.gimbal.pitch_rate = g_vision_to_gimbal.pitch_velocity;
  } else {
    uint32_t now = osKernelGetTickCount();
    uint32_t elapsed_ms = now - g_standard.gimbal_last_tick;
    g_standard.gimbal_last_tick = now;
    float dt = (float)elapsed_ms * 0.001f;

    g_standard.gimbal.target_yaw_angle = StandardWrapPi(
        g_standard.gimbal.target_yaw_angle +
        StandardGimbalYawRateCommand() * dt);
    if (StandardAutoSpinIsEnabled()) {
      g_standard.gimbal.target_yaw_angle =
          g_standard.chassis.target_yaw_angle;
    }

    float chassis_yaw = g_standard.chassis.imu_ready
                            ? g_standard.chassis.yaw_angle
                            : 0.0f;
    float yaw_error =
        StandardWrapPi(g_standard.gimbal.target_yaw_angle - chassis_yaw);
    g_standard.gimbal.yaw_rate =
        kLegacyGimbalYawMotorSign *
        (kLegacyGimbalYawFieldKp * yaw_error -
         g_standard.chassis.yaw_rate);

    g_standard.gimbal.pitch_rate = StandardGimbalPitchRateCommand();
    g_standard.gimbal.pitch_angle += g_standard.gimbal.pitch_rate * dt;
  }

  g_standard.gimbal.pitch_angle =
      StandardClamp(g_standard.gimbal.pitch_angle,
                    kStandardPitchOffsetRad + kStandardGimbalPitchMinRad,
                    kStandardPitchOffsetRad + kStandardGimbalPitchMaxRad);
  g_standard.pitch_motor.state.given_angle = g_standard.gimbal.pitch_angle;
  StandardPitchCurrentCalculate();

  // GM6020 pitch：反馈 0x20B（ID7），控制帧 0x2FE 第3路电流；总线由 kStandardPitchOnFdcan1 选择。
  uint8_t pitch_tx_data[kStandardCanDataLength] = {0};
  StandardPackDjiCurrents(NULL, NULL, &g_standard.pitch_motor, NULL,
                          pitch_tx_data);
  FdcanTransmit(StandardPitchCan(), pitch_tx_data, kStandardCanDataLength,
                0x2FEU);

  g_standard.yaw_motor.state.given_omega = g_standard.gimbal.yaw_rate;
  uint8_t yaw_tx_data[kStandardCanDataLength] = {0};
  DmMotorPackVelocity(&g_standard.yaw_motor, yaw_tx_data);
  FdcanTransmit(&hfdcan2, yaw_tx_data, kStandardCanDataLength,
                DmMotorTxId(&g_standard.yaw_motor));
  if (g_standard.yaw_motor.state.error_code != 0U) {
    DmMotorPackClearError(&g_standard.yaw_motor, yaw_tx_data);
    FdcanTransmit(&hfdcan2, yaw_tx_data, kStandardCanDataLength,
                  DmMotorTxId(&g_standard.yaw_motor));
  }
}

static void StandardShootControl(void) {
  bool should_feed =
      g_dt7_object.mouse.l != 0U || g_vision_to_gimbal.mode == 2U;
  bool should_spin = SwitchIsUp(g_dt7_object.rocker.sw2) || should_feed;

  g_standard.bullet_feed_motor.state.given_omega =
      should_feed ? kStandardBulletFeedOmegaRadps : 0.0f;
  g_standard.friction_motor[0].state.given_omega =
      should_spin ? -kStandardFrictionOmegaRadps : 0.0f;
  g_standard.friction_motor[1].state.given_omega =
      should_spin ? kStandardFrictionOmegaRadps : 0.0f;

  DjiMotorCurrentCalculate(&g_standard.bullet_feed_motor);
  uint8_t bullet_tx_data[kStandardCanDataLength] = {0};
  StandardPackDjiCurrents(&g_standard.bullet_feed_motor, NULL, NULL, NULL,
                          bullet_tx_data);
  FdcanTransmit(&hfdcan3, bullet_tx_data, kStandardCanDataLength, 0x1FFU);

  DjiMotorCurrentCalculate(&g_standard.friction_motor[0]);
  DjiMotorCurrentCalculate(&g_standard.friction_motor[1]);
  uint8_t friction_tx_data[kStandardCanDataLength] = {0};
  StandardPackDjiCurrents(&g_standard.friction_motor[0],
                          &g_standard.friction_motor[1], NULL, NULL,
                          friction_tx_data);
  FdcanTransmit(&hfdcan2, friction_tx_data, kStandardCanDataLength,
                0x200U);
}

static void StandardStopChassisMotors(void) {
  for (uint8_t i = 0; i < kStandardMotorCount; i++) {
    g_standard.chassis_motor[i].state.given_omega = 0.0f;
    g_standard.chassis_motor[i].state.given_current = 0.0f;
  }
  g_standard.chassis.target_yaw_angle = g_standard.chassis.yaw_angle;
  g_standard.chassis_imu_last_tick = osKernelGetTickCount();
}

static void StandardStopGimbalMotors(void) {
  g_standard.gimbal.target_yaw_angle = g_standard.chassis.target_yaw_angle;
  g_standard.gimbal.pitch_angle = kStandardPitchOffsetRad;
  g_standard.gimbal.pitch_rate = 0.0f;
  g_standard.pitch_motor.state.given_angle = g_standard.gimbal.pitch_angle;
  g_standard.pitch_motor.state.given_omega = 0.0f;
  g_standard.pitch_motor.state.given_current = 0.0f;
  g_standard.yaw_motor.state.given_omega = 0.0f;
  g_standard.gimbal_last_tick = osKernelGetTickCount();
}

static void StandardStopShootMotors(void) {
  g_standard.bullet_feed_motor.state.given_omega = 0.0f;
  g_standard.bullet_feed_motor.state.given_current = 0.0f;
  g_standard.friction_motor[0].state.given_omega = 0.0f;
  g_standard.friction_motor[0].state.given_current = 0.0f;
  g_standard.friction_motor[1].state.given_omega = 0.0f;
  g_standard.friction_motor[1].state.given_current = 0.0f;
}

static void StandardTransmitGimbalStopCurrents(void) {
  uint8_t pitch_tx_data[kStandardCanDataLength] = {0};
  uint8_t yaw_tx_data[kStandardCanDataLength] = {0};
  DmMotorPackVelocity(&g_standard.yaw_motor, yaw_tx_data);

  FdcanTransmit(StandardPitchCan(), pitch_tx_data, kStandardCanDataLength,
                0x2FEU);
  FdcanTransmit(&hfdcan2, yaw_tx_data, kStandardCanDataLength,
                DmMotorTxId(&g_standard.yaw_motor));
}

static void StandardTransmitChassisStopCurrents(void) {
  uint8_t tx_data[kStandardCanDataLength] = {0};

  FdcanTransmit(&hfdcan3, tx_data, kStandardCanDataLength, 0x200U);
}

static void StandardTransmitShootStopCurrents(void) {
  uint8_t friction_tx_data[kStandardCanDataLength] = {0};
  uint8_t bullet_tx_data[kStandardCanDataLength] = {0};

  FdcanTransmit(&hfdcan2, friction_tx_data, kStandardCanDataLength,
                0x200U);
  FdcanTransmit(&hfdcan3, bullet_tx_data, kStandardCanDataLength, 0x1FFU);
}

static bool StandardDt7IsOnline(void) {
  if (Dt7FrameCount() == 0U) {
    return false;
  }
  return (uint32_t)(osKernelGetTickCount() - Dt7LastUpdateTick()) <=
         kStandardDt7OfflineTimeoutMs;
}

static bool StandardIsSafeMode(void) {
  if (!StandardDt7IsOnline()) {
    return true;
  }
  // 右拨杆 SW2 下位 = 整车停机（底盘、Yaw、发射、Pitch 自动动作全停）。
  if (SwitchIsDown(g_dt7_object.rocker.sw2)) {
    return true;
  }
  return kStandardRemoteSwitchSafeModeEnabled != 0U &&
         SwitchIsDown(g_dt7_object.rocker.sw1);
}

static void StandardEnterGimbalSafeMode(void) {
  StandardStopGimbalMotors();
  StandardTransmitGimbalStopCurrents();
}

static void StandardEnterChassisSafeMode(void) {
  StandardStopChassisMotors();
  StandardTransmitChassisStopCurrents();
}

static void StandardEnterShootSafeMode(void) {
  StandardStopShootMotors();
  StandardTransmitShootStopCurrents();
}

// 达妙 yaw 使能维护。
// 达妙电机上电后必须收到 0xFC 使能帧才进入"电机模式"，而通讯丢失/重新上电后会自己退出。
// 初始化时只发一次的话，遇到"电机启动比板子慢"、"那帧丢仲裁"、"事后重新上电"
// 就会一直不使能（现象：yaw 完全没劲）。这里：
//   1) 上电后 kStandardDmEnableBootWindowMs 内：每拍补发使能帧；
//   2) 反馈丢失超过 kStandardDmFeedbackTimeoutMs（含从未收到）：每
//      kStandardDmEnableRetryPeriodMs 补发一次。
static void StandardYawKeepEnabled(void) {
  if (kStandardGimbalEnabled == 0U) {
    return;
  }

  uint32_t now = osKernelGetTickCount();
  bool in_boot_window = (uint32_t)(now - g_standard.yaw_enable_start_tick) <=
                        (uint32_t)kStandardDmEnableBootWindowMs;
  bool feedback_lost =
      g_standard.yaw_last_rx_tick == 0U ||
      (uint32_t)(now - g_standard.yaw_last_rx_tick) >
          (uint32_t)kStandardDmFeedbackTimeoutMs;
  bool retry_due = (uint32_t)(now - g_standard.yaw_reenable_tick) >=
                   (uint32_t)kStandardDmEnableRetryPeriodMs;

  if (!in_boot_window && !(feedback_lost && retry_due)) {
    return;
  }

  uint8_t tx_data[kStandardCanDataLength] = {0};
  DmMotorPackEnable(&g_standard.yaw_motor, tx_data);
  FdcanTransmit(&hfdcan2, tx_data, kStandardCanDataLength,
                DmMotorTxId(&g_standard.yaw_motor));
  g_standard.yaw_reenable_tick = now;
}

static void StandardUpdateVisionTx(void) {
  g_gimbal_to_vision.mode = 0U;
  g_gimbal_to_vision.q[0] = 1.0f;
  g_gimbal_to_vision.q[1] = 0.0f;
  g_gimbal_to_vision.q[2] = 0.0f;
  g_gimbal_to_vision.q[3] = 0.0f;
  // 双板后 yaw 电机在底盘板，云台板用自身 IMU 的绝对航向回传视觉。
  g_gimbal_to_vision.yaw =
      g_standard.gimbal.imu_ready ? g_standard.gimbal.yaw_angle : 0.0f;
  g_gimbal_to_vision.yaw_velocity =
      g_standard.gimbal.imu_ready ? g_standard.gimbal.yaw_rate : 0.0f;
  g_gimbal_to_vision.pitch = g_standard.pitch_motor.state.angle;
  g_gimbal_to_vision.pitch_velocity = g_standard.pitch_motor.state.omega;
  g_gimbal_to_vision.bullet_speed =
      (kStandardRefereeEnabled != 0U) ? g_referee.shoot_data.bullet_speed
                                      : 0.0f;
  g_gimbal_to_vision.bullet_count = g_standard.bullet_count;
}

__attribute__((unused)) static uint32_t LegacyManagerTaskInit(void) {
  if (StandardIsUnitTestMode()) {
    return UnitTestInit(kStandardUnitTestMask);
  }
  StandardSharedInit();
  return kStandardManagerPeriodMs;
}

__attribute__((unused)) static void LegacyManagerTaskLoop(void) {
  if (StandardIsUnitTestMode()) {
    UnitTestLoop();
    return;
  }
  if (kStandardRefereeEnabled != 0U) {
    RefereeUpdate(&g_referee);
  }
  StandardUpdateKeyboardMouseInput();
  if (kStandardVisionEnabled != 0U) {
    StandardUpdateVisionTx();
    VisionProtocolTransmitGimbalState();
  }
}

__attribute__((unused)) static uint32_t LegacyGimbalTaskInit(void) {
  if (StandardIsUnitTestMode()) {
    return kStandardGimbalPeriodMs;
  }
  if (kStandardGimbalEnabled == 0U) {
    return kStandardGimbalPeriodMs;
  }
  StandardSharedInit();
  return kStandardGimbalPeriodMs;
}

__attribute__((unused)) static void LegacyGimbalTaskLoop(void) {
  if (StandardIsUnitTestMode()) {
    return;
  }
  if (kStandardGimbalEnabled == 0U) {
    return;
  }
  StandardYawKeepEnabled();  // 保证达妙 yaw 处于"电机模式"（见函数注释）
  if (StandardIsSafeMode()) {
    StandardEnterGimbalSafeMode();
    return;
  }
  StandardGimbalControl();
}

__attribute__((unused)) static uint32_t LegacyChassisTaskInit(void) {
  if (StandardIsUnitTestMode()) {
    return kStandardChassisPeriodMs;
  }
  if (kStandardChassisEnabled == 0U) {
    return kStandardChassisPeriodMs;
  }
  StandardSharedInit();
  return kStandardChassisPeriodMs;
}

__attribute__((unused)) static void LegacyChassisTaskLoop(void) {
  if (StandardIsUnitTestMode()) {
    return;
  }
  if (kStandardChassisEnabled == 0U) {
    return;
  }
  if (StandardIsSafeMode()) {
    StandardEnterChassisSafeMode();
    return;
  }
  StandardChassisControl();
}

__attribute__((unused)) static uint32_t LegacyShootTaskInit(void) {
  if (StandardIsUnitTestMode()) {
    return kStandardShootPeriodMs;
  }
  if (kStandardShootEnabled == 0U) {
    return kStandardShootPeriodMs;
  }
  StandardSharedInit();
  return kStandardShootPeriodMs;
}

__attribute__((unused)) static void LegacyShootTaskLoop(void) {
  if (StandardIsUnitTestMode()) {
    return;
  }
  if (kStandardShootEnabled == 0U) {
    return;
  }
  if (StandardIsSafeMode()) {
    StandardEnterShootSafeMode();
    return;
  }
  StandardShootControl();
}

// ============================================================================
// 发射（正式）：当前与 Pitch 共用 FDCAN2；分离模式下用 FDCAN3
//   摩擦轮 M3508 #3：反馈 0x203，控制 0x200 第 3 路（ESC ID 已改 3）
//   摩擦轮 M3508 #4：反馈 0x204，控制 0x200 第 4 路（ESC ID 已改 4）
//   拨弹盘 M2006 #5：反馈 0x205，控制 0x1FF 第 1 路
// SW1 上位直接启动三个电机；中/下位停转；DT7 掉线自动停。
// 拨弹盘转速持续接近 0 视为堵转：反转一小段时间退弹，再恢复正转。
// ============================================================================
static DjiMotor g_standard_shoot_friction[2];
static DjiMotor g_standard_shoot_feed;
static uint32_t g_standard_shoot_feed_last_rx_tick;
static bool g_standard_shoot_initialized;

typedef enum {
  kStandardShootFeedNormal = 0,
  kStandardShootFeedReverse,
} StandardShootFeedState;

static StandardShootFeedState g_standard_shoot_feed_state;
static uint32_t g_standard_shoot_feed_stall_tick;
static uint32_t g_standard_shoot_feed_reverse_tick;

// 堵转判定/退弹参数，按实车再调。
static const float kStandardShootFeedStallOmegaRadps = 100.0f;
static const uint32_t kStandardShootFeedStallMs = 500U;
static const float kStandardShootFeedReverseOmegaRadps = 300.0f;
static const uint32_t kStandardShootFeedReverseMs = 300U;
static const uint32_t kStandardShootFeedbackTimeoutMs = 100U;

#if !kStandardPitchShootSharedCan
static void StandardShootCanRxCallback(uint32_t std_id, uint8_t *rx_buffer) {
  if (rx_buffer == NULL) {
    return;
  }
  if (std_id == 0x203U) {
    DjiMotorUpdate(&g_standard_shoot_friction[0], rx_buffer);
  } else if (std_id == 0x204U) {
    DjiMotorUpdate(&g_standard_shoot_friction[1], rx_buffer);
  } else if (std_id == 0x205U) {
    DjiMotorUpdate(&g_standard_shoot_feed, rx_buffer);
    g_standard_shoot_feed_last_rx_tick = osKernelGetTickCount();
  }
}
#endif

#if kStandardPitchShootSharedCan
// 共用 FDCAN2 统一 RX：0x11/0x12 为 Pitch DM4310 反馈；0x203/0x204/0x205 为
// 发射摩擦轮（ID3/4）/拨弹盘反馈。0x201/0x202 留给 Pitch DM 使能帧，无冲突。
static void StandardPitchShootSharedRxCallback(uint32_t std_id,
                                               uint8_t *rx_buffer) {
  if (rx_buffer == NULL ||
      g_fdcan_object[kStandardSharedMotorCanIndex].rx_header.DataLength !=
          FDCAN_DLC_BYTES_8) {
    return;
  }
  uint32_t now = osKernelGetTickCount();
  if (std_id == (uint32_t)kStandardPitchP1MasterId &&
      (rx_buffer[0] & 0x0FU) == (uint8_t)kStandardPitchP1Id) {
    DmMotorUpdate(&g_standard_pitch_p1, rx_buffer);
    g_standard_pitch_p1_last_rx_tick = now;
    return;
  }
  if (std_id == (uint32_t)kStandardPitchP2MasterId &&
      (rx_buffer[0] & 0x0FU) == (uint8_t)kStandardPitchP2Id) {
    DmMotorUpdate(&g_standard_pitch_p2, rx_buffer);
    g_standard_pitch_p2_last_rx_tick = now;
    return;
  }
  if (std_id == 0x203U) {
    DjiMotorUpdate(&g_standard_shoot_friction[0], rx_buffer);
  } else if (std_id == 0x204U) {
    DjiMotorUpdate(&g_standard_shoot_friction[1], rx_buffer);
  } else if (std_id == 0x205U) {
    DjiMotorUpdate(&g_standard_shoot_feed, rx_buffer);
    g_standard_shoot_feed_last_rx_tick = now;
  }
}
#endif

static void StandardShootInit(void) {
  // 参数沿用旧发射模块。
  static PidConfig m2006_speed_pid = {
      .kp = 1.515502929687f,
      .ki = 1.165771484375f,
      .kd = 0.0f,
      .sampling_time = 0.002f,
      .is_antiwindup_enabled = true,
      .output_max = 5.0f,
      .integral_max = 6.103515625f,
  };
  static PidConfig m3508_speed_pid = {
      .kp = 0.5515502929687f,
      .ki = 0.0f,
      .kd = 0.0f,
      .sampling_time = 0.002f,
      .is_antiwindup_enabled = true,
      .output_max = 14.6484375f,
      .integral_max = 6.103515625f,
  };

#if kStandardPitchShootSharedCan
  StandardPitchShootSharedCanInit();
#else
  FdcanInit(&hfdcan3, StandardShootCanRxCallback);
#endif

  DjiMotorInit(&g_standard_shoot_friction[0], kDjiMotorM3508,
               kDjiMotorModeSpeed, &m3508_speed_pid, NULL);
  DjiMotorInit(&g_standard_shoot_friction[1], kDjiMotorM3508,
               kDjiMotorModeSpeed, &m3508_speed_pid, NULL);
  DjiMotorInit(&g_standard_shoot_feed, kDjiMotorM2006, kDjiMotorModeSpeed,
               &m2006_speed_pid, NULL);

  g_standard_shoot_feed_last_rx_tick = 0U;
  g_standard_shoot_feed_state = kStandardShootFeedNormal;
  g_standard_shoot_feed_stall_tick = 0U;
  g_standard_shoot_feed_reverse_tick = 0U;
  g_standard_shoot_initialized = true;
}

static void StandardShootUpdate(void) {
  uint32_t now = osKernelGetTickCount();
  // 测试阶段直接当开关用：SW1 上位就转，中/下位停，DT7 掉线停。
  bool shoot_on =
      SwitchIsUp(g_dt7_object.rocker.sw1) && !StandardIsSafeMode();

  g_standard_shoot_friction[0].state.given_omega =
      shoot_on ? -kStandardFrictionOmegaRadps : 0.0f;
  g_standard_shoot_friction[1].state.given_omega =
      shoot_on ? kStandardFrictionOmegaRadps : 0.0f;

  float feed_target = 0.0f;
  if (shoot_on) {
    bool feedback_alive =
        g_standard_shoot_feed_last_rx_tick != 0U &&
        (uint32_t)(now - g_standard_shoot_feed_last_rx_tick) <=
            kStandardShootFeedbackTimeoutMs;
    switch (g_standard_shoot_feed_state) {
      case kStandardShootFeedNormal:
        feed_target = kStandardBulletFeedOmegaRadps;
        // 正常上弹时转速应接近目标；持续接近 0 视为堵转。
        if (feedback_alive &&
            fabsf(g_standard_shoot_feed.state.omega) <
                kStandardShootFeedStallOmegaRadps) {
          if (g_standard_shoot_feed_stall_tick == 0U) {
            g_standard_shoot_feed_stall_tick = now;
          } else if ((uint32_t)(now - g_standard_shoot_feed_stall_tick) >=
                     kStandardShootFeedStallMs) {
            g_standard_shoot_feed_state = kStandardShootFeedReverse;
            g_standard_shoot_feed_reverse_tick = now;
            g_standard_shoot_feed_stall_tick = 0U;
          }
        } else {
          g_standard_shoot_feed_stall_tick = 0U;
        }
        break;
      case kStandardShootFeedReverse:
        // 退弹：反转一段时间后恢复正转。
        feed_target = -kStandardShootFeedReverseOmegaRadps;
        if ((uint32_t)(now - g_standard_shoot_feed_reverse_tick) >=
            kStandardShootFeedReverseMs) {
          g_standard_shoot_feed_state = kStandardShootFeedNormal;
          g_standard_shoot_feed_stall_tick = 0U;
        }
        break;
      default:
        g_standard_shoot_feed_state = kStandardShootFeedNormal;
        break;
    }
  } else {
    // 松开后清掉退弹状态，下次从正转上弹开始。
    g_standard_shoot_feed_state = kStandardShootFeedNormal;
    g_standard_shoot_feed_stall_tick = 0U;
  }
  g_standard_shoot_feed.state.given_omega = feed_target;

  DjiMotorCurrentCalculate(&g_standard_shoot_friction[0]);
  DjiMotorCurrentCalculate(&g_standard_shoot_friction[1]);
  DjiMotorCurrentCalculate(&g_standard_shoot_feed);

  uint8_t friction_tx_data[kStandardCanDataLength] = {0};
  // 摩擦轮 ESC ID 为 3/4，对应 0x200 帧第 3/4 路。
  StandardPackDjiCurrents(NULL, NULL, &g_standard_shoot_friction[0],
                          &g_standard_shoot_friction[1],
                          friction_tx_data);
  FdcanTransmit(kStandardShootCanHandle, friction_tx_data,
                kStandardCanDataLength, 0x200U);

  uint8_t feed_tx_data[kStandardCanDataLength] = {0};
  StandardPackDjiCurrents(&g_standard_shoot_feed, NULL, NULL, NULL,
                          feed_tx_data);
  FdcanTransmit(kStandardShootCanHandle, feed_tx_data,
                kStandardCanDataLength, 0x1FFU);
}

// ============================================================================
// 新任务钩子：原 Chassis 任务槽位改作板间链路转发。
// Manager / Gimbal / Chassis 的旧实现保留为 Legacy*，没有挂到任务槽位；
// 原底盘控制实现完整保留在 StandardChassisControl() 中，将来恢复时
// 把 Legacy 前缀去掉、恢复原钩子名即可（注意与当前强钩子重名）。
//
// 云台 yaw/pitch：Manager 做鼠标/视觉输入和 BMI088 初始化，Gimbal 做 yaw 外环、
// P1/P2 pitch 状态机和 FDCAN2 上的达妙控制；本地旧达妙 yaw 仍留在 Legacy 里。
// ============================================================================

uint32_t ManagerTaskInit(void) {
  if (StandardIsUnitTestMode()) {
    return UnitTestInit(kStandardUnitTestMask);
  }
  if (kStandardGimbalEnabled != 0U) {
    StandardGimbalSharedInit();
  }
  return kStandardManagerPeriodMs;
}

void ManagerTaskLoop(void) {
  if (StandardIsUnitTestMode()) {
    UnitTestLoop();
    return;
  }
  if (kStandardRefereeEnabled != 0U) {
    RefereeUpdate(&g_referee);
  }
  if (!g_standard.is_gimbal_initialized) {
    return;
  }
  StandardUpdateKeyboardMouseInput();
  if (kStandardVisionEnabled != 0U) {
    StandardUpdateVisionTx();
    VisionProtocolTransmitGimbalState();
  }
}

uint32_t GimbalTaskInit(void) {
  if (kStandardGimbalEnabled != 0U) {
    StandardGimbalPitchInit();
  }
  return kStandardGimbalPeriodMs;
}

void GimbalTaskLoop(void) {
  if (StandardIsUnitTestMode()) {
    return;
  }
  if (kStandardGimbalEnabled == 0U) {
    return;
  }
  if (!g_standard.is_gimbal_initialized) {
    return;
  }

  StandardGimbalImuUpdate();
  StandardGimbalPitchUpdate();

  // Manual Yaw is computed directly by the sender; IMU cannot block it.
}

uint32_t ChassisTaskInit(void) {
  // 只初始化本任务需要的外设；不调用 StandardSharedInit()，避免电机/IMU/达妙使能。
  UartInit(&huart5, Dt7RxCallback);  // DT7（PD2/SBUS 接口，仅 RX）
  ChassisLinkInit();                 // FDCAN1（PD0 RX / PD1 TX）板间链路
  return kStandardChassisPeriodMs;   // 2ms 节拍
}

void ChassisTaskLoop(void) {
  static uint8_t divider;

  if (StandardIsUnitTestMode()) {
    return;
  }

  // 2ms × 5 = 10ms 发一帧，与 docs/chassis_link_protocol.md 一致。
  divider++;
  if (divider < (uint8_t)kStandardChassisLinkDivider) {
    return;
  }
  divider = 0U;

  // 平移由 G 板连续航向定义；C 板 IMU 只完成最后的车体系换算。
  // 真正缺失采样或无返回遥测时按车头系发送，不丢弃操作手的平移输入。
  float vx_gimbal = StandardClamp(
      -StandardRcNormalize(g_dt7_object.rocker.ch3) -
          (float)g_dt7_object.key.w + (float)g_dt7_object.key.s,
      -1.0f, 1.0f);
  float vy_gimbal = StandardClamp(
      -StandardRcNormalize(g_dt7_object.rocker.ch2) +
          (float)g_dt7_object.key.a - (float)g_dt7_object.key.d,
      -1.0f, 1.0f);
  float wz = StandardClamp(
      StandardChassisYawRateCommand() / kStandardMaxOmegaRadps, -1.0f, 1.0f);

  // 优先使用 C 板大 Yaw 编码器直接把云台系平移转到底盘系（无双陀螺漂移）；
  // 编码器离线/故障时回退到双 IMU 场地系或车头系，不丢弃操作手的平移输入。
  ChassisYawFeedback yaw_feedback;
  bool feedback_online = ChassisLinkGetYawFeedback(&yaw_feedback);
  bool encoder_available =
      feedback_online && yaw_feedback.motor_feedback_online &&
      !yaw_feedback.fault_latched &&
      (yaw_feedback.error_code == 0U || yaw_feedback.error_code == 1U);
  // Snapshot the translation reference for dual-IMU fallback, NOT the legacy calibration-ready yaw.
  uint32_t imu_primask = __get_PRIMASK();
  __disable_irq();
  bool gimbal_heading_available = g_standard.is_gimbal_initialized &&
      g_standard.gimbal.translation_heading.available;
  float gimbal_yaw_angle = g_standard.gimbal.translation_heading.angle;
  if (imu_primask == 0U) __enable_irq();
  bool heading_available = feedback_online && yaw_feedback.chassis_imu_ready &&
      gimbal_heading_available;
  // 遥控器左右在输入处反转后，平移向量统一逆时针旋转 90 度：
  // R(+pi/2) * (vx, vy) = (-vy, vx)，编码器系、IMU 换系与回退均使用此结果。
  GimbalTranslation translation = GimbalTranslationSelect(
      -vy_gimbal, vx_gimbal, encoder_available,
      kStandardGimbalYawWorldRotationSign * gimbal_yaw_angle +
          kStandardGimbalYawWorldOffsetRad,
      heading_available);

  bool safe = StandardIsSafeMode();
  // 小陀螺需要 Yaw 电机反向补偿保向；Pitch 非 Unfolded 时 Yaw 不允许相对转动，
  // 因此折叠/展开过渡/Idle 状态下不发送自动自转位。
  bool auto_spin = StandardAutoSpinIsEnabled() && StandardPitchYawAllowed();

  // SW1 折叠期间：底盘按最短路径、与 pitch 折叠同步转向 β_fold；云台通过
  // 0x101 world_hold 保持世界航向，操作手平移/Yaw 输入暂时被覆盖为零。
  bool fold_active = false;
  float fold_wz = 0.0f;
  if (!safe) {
    bool fold_feedback_ok =
        encoder_available && yaw_feedback.chassis_imu_ready;
    fold_active = StandardFoldAlignChassisCommand(
        yaw_feedback.angle, fold_feedback_ok, osKernelGetTickCount(),
        &fold_wz);
  } else {
    g_standard_fold_align_active = false;
    g_standard_fold_align_initialized = false;
  }

  if (fold_active) {
    ChassisLinkSendCommand(0.0f, 0.0f, fold_wz, true, false, false, false);
    g_standard.gimbal.yaw_command_rate = 0.0f;
    ChassisLinkSendYawCommand(0.0f, true);
  } else {
    ChassisLinkSendCommand(translation.vx, translation.vy, wz, !safe,
                           auto_spin,
                           translation.field_relative,
                           translation.gimbal_relative);
    float yaw_rate = StandardManualYawRate();
    g_standard.gimbal.yaw_command_rate = safe ? 0.0f : yaw_rate;
    ChassisLinkSendYawCommand(g_standard.gimbal.yaw_command_rate, false);
  }
}

// 发射任务钩子：覆盖 app_task.c 的 weak 空实现。
uint32_t ShootTaskInit(void) {
  if (StandardIsUnitTestMode()) {
    return kStandardShootPeriodMs;
  }
  if (kStandardShootEnabled == 0U) {
    return kStandardShootPeriodMs;
  }
  StandardShootInit();
  return kStandardShootPeriodMs;
}

void ShootTaskLoop(void) {
  if (StandardIsUnitTestMode()) {
    return;
  }
  if (kStandardShootEnabled == 0U || !g_standard_shoot_initialized) {
    return;
  }
  StandardShootUpdate();
}
