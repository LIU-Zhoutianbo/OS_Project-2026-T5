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
 *   Output D : 馬達      - 左側擊打臂 (side striker)：掃過 LAUNCH_ANGLE_DEG，把物體像冰球一樣打出去
 *
 *   Input 1  : 超音波感測器 - 朝正前方，量牆/障礙距離
 *   Input 2  : 陀螺儀       - 水平裝在車體中心附近
 *   Input 3  : 顏色感測器   - 朝下裝在車頭，偵測中線
 *   Input 4  : 觸碰感測器   - 裝在車尾（後保險桿），倒車碰到牆就會按下
 *
 * ===== Coordinate system (matches the 2026 field drawing, robot #1 = lower half) =====
 *   Origin = lower-left corner of the field, x along the SHORT fence to the right (0..1200),
 *   y along the LONG fence toward the opponent (0..2000, midline at y = 1000).
 *   Both starting areas touch the LEFT long fence (x = 0).
 *   theta: 0 deg = +x, counter-clockwise positive (90 deg = facing the midline).
 *   Robot position (x, y) = midpoint between the two drive wheels (the axle).
 *   Robot frame: forward = fore-aft axis, LEFT is positive lateral (the striker is on the left).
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

/* --- measured by the team (Dec 2026) --- */
#define CLAW_AHEAD_OF_EV3_MM  145.0  /* front claw tip is 14.5 cm in front of the EV3 front edge (claw open) */
/* --- ESTIMATED from the photo: MEASURE with a ruler and fix --- */
#define EV3_FRONT_AHEAD_OF_AXLE_MM 0.0    /* sketch of 10 Dec: the wheels sit on the EV3 front edge, so axle = EV3 front edge (MEASURE) */
#define ROBOT_BACK_MM        120.0   /* axle -> rear end: EV3 is 12 cm long, backed against a fence the axle is 120 mm away (sketch) */
#define ROBOT_RIGHT_MM       75.0    /* axle centre line -> right side (outer face of the right wheel) */
#define ROBOT_LEFT_MM        200.0   /* axle centre line -> left side incl. striker arm resting at home (MEASURE) */
#define CLAW_CLOSED_AHEAD_OF_EV3_MM 200.0   /* sketch: the CLOSED claw reaches 20 cm ahead of the EV3 front edge, the open one 14 cm */
#define ROBOT_FRONT_OPEN_MM  (EV3_FRONT_AHEAD_OF_AXLE_MM + CLAW_AHEAD_OF_EV3_MM)          /* axle -> open claw tip */
#define ROBOT_FRONT_MM       (EV3_FRONT_AHEAD_OF_AXLE_MM + CLAW_CLOSED_AHEAD_OF_EV3_MM)    /* axle -> closed claw tip (worst case) */
#define US_OFFSET_MM         110.0   /* ultrasonic sensor in front of the axle (sketch: 11 cm ahead of the EV3 front edge) */
#define COLOR_OFFSET_MM      110.0   /* colour sensor, same row as the sonar in the sketch (MEASURE) */
#define HOLD_OBJ_AHEAD_MM    125.0   /* axle -> centre of an object held in the closed claw (MEASURE) */
#define CLAW_HALF_WIDTH_MM   70.0    /* half of the width of the OPEN claw (MEASURE) */
#define STRIKER_HALF_DEPTH_MM 30.0   /* half of the fore-aft depth of the striker assembly on the left */

/* ---------- Field (mm), from the 2026 field drawing ---------- */
#define FIELD_WIDTH_MM       1200.0  /* 1 m 20 */
#define FIELD_LENGTH_MM      2000.0  /* 2 m, both halves */
#define MIDLINE_Y_MM         (FIELD_LENGTH_MM / 2.0)

#define CENTER_TARGET_X_MM        (FIELD_WIDTH_MM / 2.0)   /* central target: circle on the midline */
#define CENTER_TARGET_Y_MM        MIDLINE_Y_MM
#define CENTER_TARGET_DIAM_MM     300.0

/* Starting areas: 300 x 300 mm, touching the LEFT long fence.
 * The drawing says "40 cm from the shorter fence" in the text but the dimension arrow says "35 cm".
 * MEASURE the real field and set this one number (distance from the short fence to the nearest edge
 * of OUR starting area). The opponent area is the mirror image (see OPP_AREA_*). */
#define START_AREA_SIZE_MM   300.0
#define START_AREA_X_MIN_MM  0.0
#define START_AREA_Y_MIN_MM  350.0
#define OPP_AREA_Y_CENTER_MM (FIELD_LENGTH_MM - START_AREA_Y_MIN_MM - START_AREA_SIZE_MM / 2.0)
#define OPP_AREA_X_CENTER_MM (START_AREA_X_MIN_MM + START_AREA_SIZE_MM / 2.0)

/* Game pieces: cube 50 x 50 x 48 mm, cylinder diameter 50 x 49 mm */
#define OBJ_SIZE_MM          50.0
#define OBJ_HALF_MM          25.0

/* Start pose: robot centred inside our starting area, facing the midline.
 * (x, y) is the axle; the footprint is [x-LEFT, x+RIGHT] x [y-BACK, y+FRONT] when facing north. */
#define START_THETA_DEG      90.0
#define START_X_MM           (START_AREA_X_MIN_MM + START_AREA_SIZE_MM / 2.0 + (ROBOT_LEFT_MM - ROBOT_RIGHT_MM) / 2.0)
#define START_Y_MM           (START_AREA_Y_MIN_MM + START_AREA_SIZE_MM / 2.0 + (ROBOT_BACK_MM - ROBOT_FRONT_OPEN_MM) / 2.0)

/* Robot outline in the robot frame {fore, left} in mm: claw, body, and the striker "wing" on the left.
 * The robot is T-shaped: the striker sticks out ~20 cm on the left, only around STRIKER_PLANE_FORE_MM.
 * This is the outline with the claw OPEN; with an object held the closed claw tip (ROBOT_FRONT_MM) is added.
 * Used for the fence check when turning, for the midline guard and by the simulator. Vertices only:
 * the field is convex, so a polygon is inside when all its vertices are. */
#define ROBOT_OUTLINE_INIT \
    { ROBOT_FRONT_OPEN_MM,                              CLAW_HALF_WIDTH_MM }, \
    { ROBOT_FRONT_OPEN_MM,                             -CLAW_HALF_WIDTH_MM }, \
    { 45.0,                                            -ROBOT_RIGHT_MM }, \
    { -ROBOT_BACK_MM,                                  -ROBOT_RIGHT_MM }, \
    { -ROBOT_BACK_MM,                                   ROBOT_RIGHT_MM }, \
    { STRIKER_PLANE_FORE_MM - STRIKER_HALF_DEPTH_MM,    ROBOT_LEFT_MM }, \
    { STRIKER_PLANE_FORE_MM + STRIKER_HALF_DEPTH_MM,    ROBOT_LEFT_MM }, \
    { 45.0,                                             ROBOT_RIGHT_MM }

/* Game pieces on OUR half (used by the SIMULATOR ONLY to place objects; the robot finds objects with its sensor). (centres, from the drawing; verify with a tape measure).
 * (3 cubes, then 2 cylinders.) The other half is mirrored about the midline and is out of reach. */
#define OUR_OBJECTS_INIT_XY \
    {  600.0,  500.0 }, \
    {  600.0,  100.0 }, \
    { 1100.0,  100.0 }, \
    { 1100.0,  400.0 }, \
    { 1100.0,  700.0 }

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
#define GYRO_BIAS_MS         4000    /* 開機時靜止量測陀螺儀零偏的時間（車必須完全不動） */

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
#define FRONT_STOP_MM        100.0   /* 前進時超音波讀數小於此值就停（需 > US_MIN_VALID_MM） */
#define USE_COLOR_MIDLINE    1       /* 用顏色感測器做第二道防線 */
#define MIDLINE_COLOR        1       /* COL-COLOR: 0無 1黑 2藍 3綠 4黃 5紅 6白 7棕 */
#define COLOR_PLAUSIBLE_MM   300.0   /* 里程計顯示離中線這麼近才相信顏色判斷，避免誤判場上其他黑線 */

/* ---------- 夾爪 ---------- */
#define GRIP_SPEED           400
#define GRIP_CLOSE_DEG       160     /* 從全開到全閉的角度 */
#define GRIP_BALL_MARGIN_DEG 25      /* 沒觸碰感測器時：比全閉少這麼多就算夾到球 */

/* ---------- Side striker (left side, swings in a vertical plane like a hockey stick) ----------
 * Geometry measured by the team: arm 9 cm, pivot 8.5 cm to the LEFT of the EV3 left edge,
 * pivot 8 cm BEHIND the EV3 front edge, strike height 2.5 cm, mechanical stop at 30 deg above
 * horizontal (= home, position 0), sweep 90 deg. */
#define STRIKER_ARM_MM            90.0
#define EV3_HALF_WIDTH_MM         36.0    /* EV3 brick is 72 mm wide */
#define STRIKER_PIVOT_LEFT_MM     (EV3_HALF_WIDTH_MM + 85.0)   /* centre line -> pivot, lateral */
#define STRIKER_PLANE_FORE_MM     (EV3_FRONT_AHEAD_OF_AXLE_MM - 80.0)   /* axle -> strike plane (negative = BEHIND the axle) */
/* Lateral distance from the robot centre line to the striking face at the moment it touches the object
 * (arm horizontal at contact = pivot + arm length). MEASURE: this decides how far the robot stands from
 * the object. */
#define STRIKER_CONTACT_LEFT_MM   (STRIKER_PIVOT_LEFT_MM + STRIKER_ARM_MM)

#define LAUNCH_ANGLE_DEG          90      /* total sweep from the home block */
#define LAUNCH_BRAKE_LEAD_DEG     12      /* start braking this many deg before the end (tune: arm must not slam) */
#define LAUNCH_MIN_POWER_PCT      20
#define LAUNCH_HOME_DUTY_PCT      25      /* gentle duty while searching for the home block */
#define LAUNCH_HOME_MAX_TRAVEL_DEG 140    /* give up homing if the arm moved this far without stalling */
#define LAUNCH_HOME_HOLD_DEG      3       /* park this far from the block and HOLD (gravity pulls the arm down) */
#define LAUNCH_RETURN_SPEED       120     /* slow return so the arm does not drag or bump the object */
#define LAUNCH_STRIKE_TIMEOUT_MS  700

/* Slide distance vs power. {power %, measured slide distance of the object in mm}, ascending.
 * THESE ARE PLACEHOLDERS (d = 1000 * (p/100)^2). Replace with measurements: shoot each power 5 times,
 * average the distance the object slides, type the numbers here. */
#define LAUNCH_CAL_INIT \
    {  40,  160.0 }, \
    {  60,  360.0 }, \
    {  80,  640.0 }, \
    { 100, 1000.0 }

/* ---------- Strategy geometry ---------- */
/* Column used when sending north. It must be inside the opponent's starting area (x 0..300 mm) but the
 * robot has to turn at this x with the striker (about 210 mm from the axle) next to the left fence. */
#define SEND_COLUMN_X_MM      225.0
#define SEND_RELEASE_Y_MM     850.0          /* object centre when released before the strike (150 mm from the midline) */
#define SEND_TARGET_Y_MM      OPP_AREA_Y_CENTER_MM   /* where the object should come to rest */
#define PLACE_Y_MM            900.0          /* object centre when placed in the central target (our side) */

/* ---------- Blocked / boundary awareness ---------- */
#define BLOCK_ESCAPE_MS       5000    /* blocked this long (fence, object, opponent) -> back off the other way */
#define BLOCK_PROGRESS_MM     30.0    /* moving at least this far between two stalls restarts the blocked timer */
#define ESCAPE_BACKOFF_MM     150.0   /* how far to go the other way */
#define BLOCK_RETRY_PAUSE_MS  200     /* pause between pushes while waiting for the blocker to clear */

/* ---------- Real-time object detection (ultrasonic sweep, no fixed coordinates) ---------- */
#define US_CONE_HALF_DEG      12.0    /* half opening angle of the ultrasonic beam (HC/LEGO sonar: roughly 12-15 deg) */
#define SCAN_RATE_DPS         50.0    /* sweep speed; ~2 deg between two readings at 25 readings/s */
#define SCAN_MIN_GAP_MM       70.0    /* a reading this much shorter than the fence behind it = something is there */
#define SCAN_MAX_RANGE_MM     750.0   /* farther echoes are too close to the fence echo to trust; move and look again */
#define SCAN_CLUSTER_MM       90.0    /* echoes closer together than this belong to the same object */
#define SCAN_MIN_SAMPLES      2
#define SCAN_FENCE_MARGIN_MM  40.0    /* ignore echoes this close to a fence (fence corners, noise) */
#define SCAN_MIDLINE_MARGIN_MM 60.0   /* objects closer to the midline than this are not ours to take */
#define SCAN_REFINE_MM        250.0   /* re-scan the object from this far in front of the claw before picking it up */
#define SCAN_REFINE_HALF_DEG  35.0

#endif
