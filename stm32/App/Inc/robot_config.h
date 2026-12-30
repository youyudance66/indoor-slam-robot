#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H

/* User confirmed the original TspRosCar base wiring. Nominal geometry comes
 * from base_ctrl.launch, not measurements of this particular assembled car. */
#define ROBOT_HW_CONFIRMED             1
#define ROBOT_WHEEL_DIAMETER_M         0.0450f
#define ROBOT_TRACK_WIDTH_M            0.1025f
#define ROBOT_ENCODER_CPR              1400U /* 7 cycles * 50 gearbox * x4 */
#define ROBOT_LEFT_ENCODER_SIGN        1
#define ROBOT_RIGHT_ENCODER_SIGN       1
/* Encoder signs describe vehicle-forward counts; motor polarity is separate.
 * Bench: both hand-forward encoders increase, but the original right drive
 * produced negative counts. Reverse its electrical output, not its feedback. */
#ifndef ROBOT_LEFT_MOTOR_SIGN
#define ROBOT_LEFT_MOTOR_SIGN          1
#endif
#ifndef ROBOT_RIGHT_MOTOR_SIGN
#define ROBOT_RIGHT_MOTOR_SIGN        -1
#endif
#if (ROBOT_LEFT_MOTOR_SIGN != 1 && ROBOT_LEFT_MOTOR_SIGN != -1) || \
    (ROBOT_RIGHT_MOTOR_SIGN != 1 && ROBOT_RIGHT_MOTOR_SIGN != -1)
#error "Motor signs must be +1 or -1"
#endif
/* Logical forward: left BIN1=PA5 high/BIN2=PA7 low;
 * right AIN1=PA4 low/AIN2=PA3 high with the current -1 motor sign.
 * Verify this adaptation on the raised wheels. STBY is tied to 3V3, NOT PB5. */

// 控制周期由 TIM1 提供；命令续期、前台心跳和遥测周期独立计时。
#define ROBOT_CONTROL_PERIOD_MS        10U
#define ROBOT_COMMAND_TIMEOUT_MS       500U
#define ROBOT_FOREGROUND_TIMEOUT_MS    100U
#define ROBOT_TELEMETRY_PERIOD_MS       50U
// 底板限幅使用 m/s、rad/s 和 m/s²，PWM 上限使用 0～1 的比例。
#define ROBOT_MAX_LINEAR_MPS           0.8f
#define ROBOT_MAX_ANGULAR_RADPS         6.0f
#define ROBOT_MAX_WHEEL_MPS            1.2f
#define ROBOT_ACCEL_MPS2               0.8f
#define ROBOT_MAX_DUTY                 0.95f
#define ROBOT_SPEED_FILTER_ALPHA       0.35f
/* Starting values ONLY, duty / (m/s); tune with wheels off the ground. */
#define ROBOT_PID_KP                   1.0f
#define ROBOT_PID_RIGHT_KP             1.2f /* Assembled-vehicle comparison; left Kp and both Ki/Kd unchanged. */
#define ROBOT_PID_KI                   2.0f
// 微分项默认关闭，默认轮速闭环使用 PI。
#define ROBOT_PID_KD                   0.0f
#define ROBOT_PID_INTEGRAL_LIMIT       0.5f

/* RViz in-place turns at 0.65 rad/s request about 33 mm/s per wheel.
 * Use the previously tested 140 permille assist ceiling for the new floor. */
#define ROBOT_DEMO_TURN_FLOOR_MIN_MPS      0.030f
#define ROBOT_DEMO_TURN_FLOOR_MAX_MPS      0.038f
#define ROBOT_DEMO_TURN_FLOOR_FADE_MPS     0.020f
#define ROBOT_DEMO_TURN_FLOOR_DUTY          ROBOT_START_ASSIST_TURN60_DUTY
#define ROBOT_DEMO_TURN_STILL_MPS          0.005f
#define ROBOT_DEMO_TURN_MOVING_MPS         0.012f
#define ROBOT_DEMO_TURN_STILL_MS           120U
#define ROBOT_DEMO_TURN_MOVING_MS          60U
#define ROBOT_DEMO_TURN_PULSE_MS           320U
#define ROBOT_DEMO_TURN_RECOVERY_DRIVE_MS  100U
#define ROBOT_DEMO_TURN_RECOVERY_STILL_MS  200U
#define ROBOT_DEMO_TURN_RECOVERY_PULSE_MS  240U
#define ROBOT_DEMO_TURN_PULSE_DUTY         0.175f
// 两项斜率的单位为占空比比例每秒；退出补偿用独立的下降斜率。
#define ROBOT_DEMO_TURN_DUTY_RISE_PER_S    0.35f
#define ROBOT_DEMO_TURN_DUTY_FALL_PER_S    1.0f

/* 低速起转补偿在短时间内提供占空比下限；轮速闭环仍按原增益计算。 */
#ifndef ROBOT_START_ASSIST_ENABLED
#define ROBOT_START_ASSIST_ENABLED     1
#endif
#define ROBOT_START_ASSIST_MIN_MPS     0.030f
#define ROBOT_START_ASSIST_MAX_MPS     0.070f
#define ROBOT_START_ASSIST_MAX_DUTY    0.120f
/* 右轮前进的额外补偿仅适用于 44～48 mm/s 的目标轮速。 */
#define ROBOT_START_ASSIST_RIGHT_FWD_MIN_MPS  0.044f
#define ROBOT_START_ASSIST_RIGHT_FWD_MAX_MPS  0.048f
#define ROBOT_START_ASSIST_RIGHT_FWD_MAX_DUTY 0.140f
/* 为指定原地转向目标单独设置占空比下限。 */
#define ROBOT_START_ASSIST_TURN60_RAD_S 1.171f
#define ROBOT_START_ASSIST_TURN60_DUTY   0.140f
#define ROBOT_START_ASSIST_QUIET_MS    150U
#define ROBOT_START_ASSIST_MAX_MS      300U
#define ROBOT_START_ASSIST_RISE_MS     120U
#define ROBOT_START_ASSIST_FADE_MS     70U
#define ROBOT_START_ASSIST_MOVE_TICKS  5U
#define ROBOT_START_ASSIST_MOVE_COUNTS 3U

/* Project IMU: MPU6050 (WHO=0x68), PB10/SCL + PB11/SDA on I2C2.
 * The driver also recognizes MPU6500 (WHO=0x70). Missing IMU is optional.
 * Signed 1-based sensor axes mapped to robot +x forward, +y left, +z up.
 * Must form a right-handed rotation. Verify mounting before selecting fusion. */
#ifndef ROBOT_IMU_ENABLED
#define ROBOT_IMU_ENABLED              1
#endif
/* Current mounting: sensor +Y points forward, sensor -X points left.
 * Confirmed nose-up motion appeared as +sensor roll with identity mapping;
 * CCW rotation and upright gravity retain sensor +Z. Recheck after mounting changes. */
#define ROBOT_IMU_AXIS_X               2
#define ROBOT_IMU_AXIS_Y              -1
#define ROBOT_IMU_AXIS_Z               3
// 新鲜度按采样时刻计算；校准样本数指通过静止检查的连续样本。
#define ROBOT_IMU_STALE_MS             100U
#define ROBOT_IMU_CALIBRATION_SAMPLES  200U
#define ROBOT_IMU_GYRO_WEIGHT          0.8f

/* Original board: PA2/ADC1_IN2, Rtop=200k, Rbottom=100k, 2S Li-ion. */
#ifndef ROBOT_BATTERY_ADC_ENABLED
#define ROBOT_BATTERY_ADC_ENABLED      1
#endif
#define ROBOT_BATTERY_REQUIRED         ROBOT_BATTERY_ADC_ENABLED
#define ROBOT_BATTERY_VDDA_MV          3300U
#define ROBOT_BATTERY_DIVIDER_NUM      3U
#define ROBOT_BATTERY_DIVIDER_DEN      1U
#define ROBOT_BATTERY_CALIBRATION      1.0f
// 阈值均为电池端毫伏值，已包含分压换算。告警恢复和故障清除均使用回升迟滞。
#define ROBOT_BATTERY_WARN_MV          7000U
#define ROBOT_BATTERY_STOP_MV          6400U
#define ROBOT_BATTERY_HYSTERESIS_MV    200U

#ifndef ROBOT_STAGE1_MODE
#define ROBOT_STAGE1_MODE              0
#endif
#ifndef ROBOT_IWDG_ENABLED
#define ROBOT_IWDG_ENABLED             1
#endif
#endif
