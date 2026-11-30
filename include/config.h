/*
 * config.h — 硬體型態與所有可調參數（全組共用，改參數只改這裡）
 *
 * ===== 預設硬體型態（Stage 1 機構完成後請實測並修改）=====
 *
 *   主機   : LEGO EV3 brick + ev3dev (Debian) + ev3dev-c 函式庫
 *   底盤   : 雙輪差速驅動，後方萬向球 (caster)
 *
 *   Output A : 中型馬達  - 夾爪 (gripper)，往正方向 = 夾緊
 *   Output B : 大型馬達  - 左輪
 *   Output C : 大型馬達  - 右輪
 *   Output D : 大型馬達  - 投射臂 (launcher / catapult)，往正方向 = 揮出
 *
 *   Input 1  : 超音波感測器 - 朝正前方，量牆/障礙距離
 *   Input 2  : 陀螺儀       - 水平裝在車體中心附近
 *   Input 3  : 顏色感測器   - 朝下裝在車頭，偵測中線
 *   Input 4  : 觸碰感測器   - 裝在夾爪內側，偵測是否夾到球
 *
 * ===== 座標系 =====
 *   原點在我方場地「左後角」，x 軸沿底線向右，y 軸朝向對手（中線方向）。
 *   θ 以 x 軸為 0°，逆時針為正（θ = 90° 表示車頭朝中線）。
 *   機器人位置 (x, y) 指兩輪軸心中點。
 */
#ifndef CONFIG_H
#define CONFIG_H

/* ---------- 馬達接埠 ---------- */
#define PORT_GRIPPER    'A'
#define PORT_LEFT       'B'
#define PORT_RIGHT      'C'
#define PORT_LAUNCHER   'D'

/* 馬達方向：+1 / -1，讓「正速度 = 前進 / 夾緊 / 揮出」。裝反就改號 */
#define LEFT_DIR        (+1)
#define RIGHT_DIR       (+1)
#define GRIPPER_DIR     (+1)
#define LAUNCHER_DIR    (+1)

/* EV3 陀螺儀原生是「順時針為正」，我們用逆時針為正 → -1。
 * 若陀螺儀上下顛倒安裝，改成 +1。 */
#define GYRO_DIR        (-1)

/* ---------- 底盤幾何 (mm) ---------- */
#define WHEEL_DIAMETER_MM    56.0    /* EV3 標準輪胎 56x28 */
#define AXLE_TRACK_MM        120.0   /* 左右輪接地點距離，實測後校正轉彎 */
#define COUNTS_PER_REV       360.0   /* EV3 馬達 tacho 每圈 360 count */
#define MM_PER_COUNT         (3.14159265358979323846 * WHEEL_DIAMETER_MM / COUNTS_PER_REV)

#define ROBOT_FRONT_MM       110.0   /* 輪軸中心 → 車頭最前端（含張開的夾爪） */
#define ROBOT_BACK_MM        60.0    /* 輪軸中心 → 車尾（撞牆校正用） */
#define ROBOT_HALF_WIDTH_MM  75.0
#define US_OFFSET_MM         80.0    /* 超音波感測器在輪軸前方多少 */
#define COLOR_OFFSET_MM      100.0   /* 顏色感測器在輪軸前方多少 */

/* ---------- 場地 (mm)：TODO 依規則量測 ---------- */
#define FIELD_WIDTH_MM       1200.0
#define FIELD_LENGTH_MM      2400.0  /* 兩個半場合計 */
#define MIDLINE_Y_MM         (FIELD_LENGTH_MM / 2.0)

/* 開賽起始位置（車尾貼底線、置中、朝中線） */
#define START_X_MM           (FIELD_WIDTH_MM / 2.0)
#define START_Y_MM           (ROBOT_BACK_MM)
#define START_THETA_DEG      90.0

/* ---------- 時序 ---------- */
#define GAME_DURATION_S      180     /* 比賽 3 分鐘 */
#define SENSOR_PERIOD_MS     10      /* 感測 thread 100 Hz */
#define CONTROL_PERIOD_MS    10      /* 運動控制迴圈 */
#define SAFETY_PERIOD_MS     10      /* 中線監控 */
#define US_READ_EVERY        5       /* 超音波每 5 個週期讀一次（硬體約 10–15 Hz） */

/* ---------- 運動控制 ---------- */
#define DRIVE_MAX_SPEED      700     /* tacho count/s（大型馬達上限約 1050） */
#define DRIVE_MIN_SPEED      80
#define DRIVE_ACCEL          1500.0  /* count/s^2，起步加速 */
#define DRIVE_DECEL          1200.0  /* count/s^2，到點前減速 */
#define STRAIGHT_TOL_MM      3.0
#define HEADING_KP           12.0    /* 直走時航向修正：每 1° 誤差差速 12 count/s */
#define HEADING_KD           40.0
#define TURN_MAX_SPEED       350
#define TURN_MIN_SPEED       60
#define TURN_KP              6.0
#define TURN_TOL_DEG         1.0
#define STALL_TIMEOUT_MS     400     /* 這麼久沒前進就判定卡住 */

/* 航向融合：dθ = w * dθ_gyro + (1-w) * dθ_encoder（無陀螺儀時自動退回純編碼器） */
#define GYRO_WEIGHT          0.98

/* ---------- 位置校正 ---------- */
#define US_MIN_VALID_MM      40
#define US_MAX_VALID_MM      2000
#define US_GATE_MM           150.0   /* 量到的和預期差太多 → 視為看到球/對手，不採用 */
#define AXIS_ALIGN_TOL_DEG   8.0     /* 車頭需大致對齊座標軸才用超音波校正 */

/* ---------- 安全：中線 ---------- */
#define MIDLINE_WARN_MM      150.0   /* 進入此距離開始減速 */
#define MIDLINE_STOP_MM      40.0    /* 車體任一點離中線小於此值 → 強制停車後退 */
#define MIDLINE_BACKOFF_MM   100.0
#define BACKOFF_SPEED        300
#define USE_COLOR_MIDLINE    1       /* 用顏色感測器做第二道防線 */
#define MIDLINE_COLOR        1       /* COL-COLOR: 0無 1黑 2藍 3綠 4黃 5紅 6白 7棕 */
#define COLOR_PLAUSIBLE_MM   300.0   /* 里程計顯示離中線這麼近才相信顏色判斷，避免誤判場上其他黑線 */

/* ---------- 夾爪 ---------- */
#define GRIP_SPEED           400
#define GRIP_CLOSE_DEG       160     /* 從全開到全閉的角度 */
#define GRIP_BALL_MARGIN_DEG 25      /* 沒觸碰感測器時：比全閉少這麼多就算夾到球 */

/* ---------- 投射臂 ---------- */
#define LAUNCH_ANGLE_DEG     170     /* 揮出角度 */
#define LAUNCH_RETURN_SPEED  200
#define LAUNCH_HOME_SPEED    150

#endif
