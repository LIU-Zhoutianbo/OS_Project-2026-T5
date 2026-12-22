/*
 * config.h — hardware layout and every tunable parameter (shared by the whole group; change parameters only here)
 *
 * ===== Default hardware layout (measure and update after the Stage 1 build is finished) =====
 *
 *   Main unit : LEGO EV3 brick + ev3dev (Debian) + ev3dev-c library
 *   Chassis   : two-wheel differential drive, caster ball at the back
 *
 *   Output A : medium motor - gripper; angles are hard-coded in the "Gripper" section below (2026-12-12)
 *   Output B : large motor  - left wheel
 *   Output C : large motor  - right wheel
 *   Output D : medium motor - side golf club (motor drives the club directly, changed back on 2026-12-12), positive direction = swing forward (log: max speed 1560 = medium motor)
 *
 *   Input 1  : ultrasonic sensor - facing straight ahead, measures distance to walls/obstacles
 *   Input 2  : gyro sensor       - mounted flat near the centre of the body
 *   Input 3  : colour sensor     - facing down at the front, detects the middle line
 *   Input 4  : touch sensor      - since 2026-12-12 mounted at the back: pressed when reversing into a wall = touched the wall (the gripper now uses the ultrasonic sensor instead)
 *
 * ===== Coordinate system =====
 *   Origin at the "back-left corner" of our half, x axis along the back line to the right, y axis toward the opponent (toward the middle line).
 *   θ = 0° along the x axis, counter-clockwise positive (θ = 90° means the front faces the middle line).
 *   Robot position (x, y) = midpoint between the two wheel centres (the axle).
 *
 *   This coordinate system is always "our side", so whichever side we are given, y always points to the middle line and the middle line is always at y = 1000.
 *   Every x in this file is written as Robot 1 in the rules drawing (start area on the left-hand side);
 *   the program reads them through FX(x), which mirrors them automatically when the side is SIDE_RIGHT. See "Which side are we on" below.
 */
#ifndef CONFIG_H
#define CONFIG_H

/* ---------- Motor ports ---------- */
#define PORT_GRIPPER    'A'
#define PORT_LEFT       'B'
#define PORT_RIGHT      'C'
#define PORT_LAUNCHER   'D'

/* Motor direction: +1 / -1, so that "positive speed = forward / close / swing out". If mounted the other way, change the sign */
#define LEFT_DIR        (+1)
#define RIGHT_DIR       (+1)
#define GRIPPER_DIR     (+1)    /* gripper does not need changing: fill GRIP_OPEN_POS / GRIP_CLOSE_POS directly with the motor angles measured with grip_jog.sh */
#define LAUNCHER_DIR    (+1)

/* The EV3 gyro natively counts "clockwise positive"; we use counter-clockwise positive → -1.
 * If the gyro is mounted upside down, change to +1. */
#define GYRO_DIR        (-1)
/* Gyro scale correction.
 * 2026-12-13 measured: ./robot sensors 60, turned by hand counter-clockwise 5 full turns, printed 1863.1° (GYRO_SCALE was 1.042 then)
 *   → raw reading 1863.1 / 1.042 = 1788 → 1800 / 1788 = 1.007 (the gyro only under-counts by 0.7 %).
 * So the 15° error in square 300 is mainly not caused by the gyro.
 * How to measure again: ./robot sensors 60, turn N full turns, read R → new GYRO_SCALE = old × 360N / R */
#define GYRO_SCALE      1.007

/* ---------- Chassis geometry (mm) ---------- */
#define WHEEL_DIAMETER_MM    56.0    /* 2026-12-19: back to the standard 56 (the 53 below was probably partly wheel slip at speed 700). Earlier the same day: straight 1000 → odometry 1005 mm, tape 950 mm (floor, not the field) → 56 × 950/1005 ≈ 53. Re-check on the field */
#define AXLE_TRACK_MM        120.0   /* distance between the left and right wheel contact points; calibrate turning after measuring */
#define COUNTS_PER_REV       360.0   /* EV3 motor tacho: 360 counts per turn */
#define MM_PER_COUNT         (3.14159265358979323846 * WHEEL_DIAMETER_MM / COUNTS_PER_REV)

/* [2026-12-09 updated by Ting] Real sizes: EV3 is 12 cm long; tip of the (closed) claw → where the bracket touches the EV3 = 17 cm; claw length 7 cm;
 * claw open width 18 cm; axle 9 cm, width including tyres 15 cm. Whole robot is about 29 cm long.
 * The three values below are converted assuming "the axle is right under the middle of the EV3". TODO measure: axle centre → claw tip, → rear end */
#define ROBOT_FRONT_MM       200.0   /* axle centre → front-most point of the robot (claw tip) */
#define ROBOT_BACK_MM        120.0    /* axle centre → rear end (used for wall alignment) */
#define ROBOT_HALF_WIDTH_MM  90.0    /* half width at the FRONT corners (claw open 18 cm / 2); used for the turning sweep radius hypot(ROBOT_FRONT, this) = 219 mm.
                                      * 2026-12-19: the club on the left sticks out 17 cm (Felix) but sits 6.8 cm behind the axle: hypot(68, 170) = 183 mm < 219, so it does not change the sweep. Kept at 90 (170 shrank all safe areas) */
#define US_OFFSET_MM         110.0    /* 2026-12-13 measured 11 cm (11.5 on 12-12): how far the front of the ultrasonic sensor is ahead of the axle */
#define COLOR_OFFSET_MM      110.0   /* how far the colour sensor is ahead of the axle */

/* ========== Which side are we on (CHECK BEFORE THE GAME!) ==========
 *
 *   Standing on our back line, looking toward the middle line:
 *     SIDE_LEFT  : start area against the long wall on the "left-hand side", the cylinder row on the right-hand side (= Robot 1 in the rules drawing)
 *     SIDE_RIGHT : start area against the long wall on the "right-hand side" (given the other start area, or the field is set up mirrored)
 *
 *   With SIDE_RIGHT every x automatically becomes FIELD_WIDTH_MM - x; y, the middle line and the 90° toward the middle line do not change.
 *
 *   Two ways to change it, pick one:
 *     1. Change the line below and recompile
 *     2. No recompiling, add an option when running:  ./robot -s L run    or    ./robot -s R run
 */
#define DEFAULT_FIELD_SIDE   SIDE_LEFT

/* ---------- Field (mm), from the rules drawing ---------- */
#define FIELD_WIDTH_MM       1220.0  /* 2026-12-21: 1200 -> 1220, field drawing (122 cm = 4 ft) */
#define FIELD_LENGTH_MM      2000.0  /* 2m, both halves together */
#define MIDLINE_Y_MM         990.0   /* 2026-12-21: 1000 -> 990, measured by Felix on the field: start axle -> back wall 55 cm, -> midline 44 cm. Used by the midline safety */
/* The four corners of the field are not right angles, they are arcs (measured 2026-12-09):
 *   the arc's top is 4 cm from the real corner, and it runs along both walls to 2 cm from the corner before joining the wall.
 *   The rear of the robot is 15 cm wide (half width 75 mm), so when reversing into the back wall with the front facing the middle line, the axle x must be at least 95 (= 20 + 75)
 *   for the rear to sit flat against the back wall and not hit the arc first; for example (95, 120). Same for the side wall.
 *   The program does not model the arcs yet: in the corners the wall is at most ~4 cm closer than the rectangle, far less than SEARCH_WALL_MARGIN_MM (12 cm),
 *   so it is not mistaken for an object. At the start we hit the side wall at y = START_Y_MM, far from the corner, so it is not affected. */
#define FIELD_CORNER_ARC_MM  20.0    /* how far from the corner the arc runs along the wall */

/* Start area: 30 x 30 cm, against the long side wall (on the left as seen by Robot 1) */
#define START_AREA_MM        300.0
#define START_AREA_Y0_MM     350.0   /* TODO updated by TING: the side of the start area nearest the x axis is 35 cm from the x axis */

/* Start position (updated 2026-12-09): axle centre at (120, START_Y_MM), claws pointing at (1200, START_Y_MM), i.e. the front faces 0° (straight to the right).
 * x and the angle are Robot 1 view; wrap them with FX() / FTH() when used; with SIDE_RIGHT they become (1080, START_Y_MM), facing 180°, automatically */
#define START_X_MM           120.0
#define START_Y_MM           550.0   /* 2026-12-21: 500 -> 550, measured by Felix on the competition field: axle at the start position -> back wall = 55 cm */
#define START2_Y_MM          560.0   /* 2026-12-21, measured by Felix: field 2 start: axle -> midline 43 cm (field 1: 44 cm), so 99 - 43 = 56 cm from the back wall */
#define START_Y_HERE         (g_field_side == SIDE_LEFT ? START_Y_MM : START2_Y_MM)
#define START_THETA_DEG      0.0
/* 2026-12-12: at the start, reverse into the side wall to correct x and heading or not (used by run / center / place).
 *   0 = don't hit it: trust the start position placed by hand. When placing the robot, the rear must sit "fully" flat against the side wall (then x and heading are right), with the axle START_Y_MM from our back line (then y is right).
 *       The program only drives forward a few cm to leave the wall, so the rear does not sweep the wall when turning in place.
 *   1 = hit it: reverse into the side wall, correct x and heading automatically (y must still be placed by hand). */
#define START_WALL_ALIGN     0
/* 2026-12-12: correct y at the start (the rear against the side wall only fixes x; where the y = 0 back line is must be measured separately).
 *   1 = drive forward to where turning in place will not sweep the wall → turn the front toward our back line (−90°) → measure the distance to the back wall with the ultrasonic sensor, correct y. Takes about 4 s more.
 *   If the ultrasonic reading differs from the hand-placed y by more than US_GATE_MM (15 cm) it is rejected and the original y is kept. */
#define START_Y_US_CORRECT   0       /* 2026-12-20: 1 → 0. Measures the back wall ~39 cm away, but the ultrasonic now only trusts 17 cm, so it was always rejected and only cost ~4 s */

/* ---------- Scoring targets (Robot 1 view) ---------- */
#define CENTER_TARGET_X_MM   (FIELD_WIDTH_MM / 2.0)   /* centre target: 30 cm diameter, centre on the middle line */
#define CENTER_TARGET_Y_MM   MIDLINE_Y_MM
#define OPP_START_X_MM       (START_AREA_MM / 2.0)    /* centre of the opponent's start area; hitting objects in there also scores */
#define OPP_START_Y_MM       (FIELD_LENGTH_MM - START_AREA_Y0_MM - START_AREA_MM / 2.0)

/* ---------- Placing in the centre circle (Robot 1 view) ----------
 *   The first object grabbed in the game goes to the centre circle (commands run / center / frontcenter, code in place_center() in src/main.c):
 *     1. Drive to the staging point: axle at (CENTER_AXLE_X, CENTER_AXLE_Y − CENTER_STAGE_MM); here the robot is still far from the middle line
 *     2. Front to 90°, drive straight forward until the axle = (CENTER_AXLE_X, CENTER_AXLE_Y)
 *     3. Turn the front toward the centre of the circle, open the claws to drop it → reverse PLACE_BACKOFF_MM
 *   The claws may reach over the middle line (the rules allow it); safety only looks at the axle centre, so CENTER_AXLE_Y_MM must be less than the stop line 920 (see "Safety: middle line"). */
#define CENTER_AXLE_X_MM     550.0   /* 2026-12-12 set by the user, to be measured and tuned tomorrow: where the axle stops when placing in the centre circle */
#define CENTER_AXLE_Y_MM     800.0
#define CENTER_DIRECT        1       /* 2026-12-22: 1 = drive straight to the place and turn toward the circle there; 0 = old way via the staging point below it */
#define CENTER_STAGE_MM      150.0   /* how far straight behind the stop point the staging point is */
#define CENTER_APPROACH_SPEED 250    /* speed from the staging point → stop point (count/s); slower so the object doesn't slip */
#define CENTER_RELEASE_WAIT_MS 150   /* 2026-12-22: 500 -> 150, the claws open on while backing off. placing in the centre circle: how long to wait after opening the claws before reversing (ms) */
#define PLACE_BACKOFF_MM     150.0   /* how far to reverse after putting the object down (claws leave the object) */

/* ---------- Parking spots (Robot 1 view): changed to two stages on 2026-12-11 ----------
 *   Parking spot 1 (drop spot): drive the axle to (PLACE_AXLE_X_MM, PLACE_AXLE_Y_MM), turn the front toward "object → aim point", open the gripper to put the object down.
 *                       The object will be GRAB_REACH_MM in front of the axle.
 *   Parking spot 2 (strike spot): no coordinates needed, the program works it out from the object's position so the object ends up right in front of the club head (see SWING_* below):
 *                       reverse LAUNCH_BACKOFF_MM → turn right 90° → drive right about SWING_Y_MM → turn back left → drive forward into place → strike.
 *   The front faces the same way at both parking spots, so the face of the cube that the gripper straightened faces the club head. */
#define PLACE_AXLE_X_MM      250.0   /* 2026-12-12: axle stops at (250, 760) (was (800, 350) before) */
#define PLACE2_AXLE_X_MM     400.0   /* 2026-12-19: field 2 drop spot (Robot 1 view, mirrored automatically). Axle (800, 650) in field-2 coordinates: aim ≈ 74° toward
                                      * robot 1's start area, object ≈ (852, 826), strike spot axle ≈ (993, 829) = 21 cm from the wall (at 250 it would touch the wall) */
#define PLACE2_AXLE_Y_MM     650.0
#define PLACE_AXLE_Y_MM      650.0   /* 2026-12-19: 760 → 650. With the measured club (head 6.8 cm behind the axle) the strike spot axle is ~43 mm AHEAD of the object:
                                      * at 760 the object was at y≈940 and the strike axle at y≈1000 = on the midline (safety stops at 920). Now: object y≈833 (17 cm before the
                                      * midline), strike axle y≈876 (in the slow-down zone 850–920, below the stop line) */
#define AIM_X_MM             OPP_START_X_MM       /* for now we only shoot at the opponent's starting area; to shoot at the centre change to CENTER_TARGET_X/Y_MM */
#define AIM_Y_MM             OPP_START_Y_MM
/* 2026-12-19 (Felix): wall strike = put the object by the WEST wall just before the midline and strike it parallel to the wall (strike_at_wall in main.c).
 * It is always the west wall (x = 0): the club is on the robot's left, so heading to the midline the object must be on the left = west side.
 * Field 1 = midline on the robot's left at the start (-s 1 = SIDE_LEFT), field 2 = midline on the robot's right (-s 2 = SIDE_RIGHT). -w 0|1 overrides. */
#define STRIKE_WALL_FIELD1   1       /* 2026-12-19 (Felix, field diagram): field 1 = robot 1. Both start areas touch the west fence, so robot 1 puts the object by the
                                      * west wall and strikes parallel to it, straight into robot 2's start area */
#define STRIKE_WALL_FIELD2   1       /* 2026-12-21 (Felix): 0 -> 1, field 2 uses the same smooth route as field 1 (strike_at_wall), only turned: it strikes diagonally at robot 1's
                                      * start area, because the club is on the left and it cannot strike parallel along its own wall. -w 0 = old drop + aim method (PLACE2_AXLE) */
#define STRIKE2_OBJ_Y_MM     (MIDLINE_Y_MM - 100.0)   /* 2026-12-21 (Felix): field 2 strikes 3 cm further forward than field 1: object centre 10 cm from the midline */
#define STRIKE1_RIGHT_DEG    3.0     /* 2026-12-22: 0 -> 3 (Felix: -a 3 was the best of 3, 6, -o 15). field 1 strike turned this much to the right (away from our side wall), test with -a. Felix: the cube hit the side wall and bounced into the area */
#define STRIKE2_RIGHT_DEG    17.0    /* 2026-12-22: 20 -> 17 (Felix: the cube bounced off the side wall; -a 17 with power 91 good). 2026-12-21 (Felix): 10 -> 20. Field 2: the cube went far enough but drifted out of the opponent start area on the side of the field
                                        middle: the whole strike is turned this much further to the right (toward the side wall). 20 leaves only 23 mm between robot and side wall: not further */
#define STRIKE2_LANE_OUT_MM  15.0    /* 2026-12-21: 30 -> 15 (Felix compared: better; further out the club only catches the corner of the cube). 2026-12-21: 25 -> 30 (Felix: further from the wheel, it slides too short). 2026-12-21: 15 -> 25 (Felix): 1 cm further from the left wheel, both fields. 2026-12-21 (Felix): field 2: object 1 cm further from the left wheel than in field 1 (STRIKE_LANE_OUT_MM). Flies off at an angle? -> back to 5 */
#define STRIKE2_OBJ_X_MM     (FIELD_WIDTH_MM - 350.0)   /* field 2 coordinates: object centre x when it is struck (y = STRIKE2_OBJ_Y_MM). Strike axle is then ~22 cm from our wall */
#define STRIKE_OBJ_X_MM      130.0   /* 2026-12-21 (Felix): object centre 13 cm from the long side when it is struck (after the push). Before: 55. 2026-12-19 (Felix): wanted object centre 55 mm from the left wall (side 3 cm, must be ≤ 30 cm). With the back-off / turn-right route the program
                                      * moves it out to the closest the claws allow (≈ 105 mm, see strike_at_wall log) */
#define STRIKE_OBJ_Y_MM      (MIDLINE_Y_MM - 130.0)   /* 2026-12-22: back to 130 (Felix: at 110 the cube went too short twice, it ended closer to the side wall). 90 -> 110: at 90 the midline safety stopped the push (contact pose heading 110, the right wheel edge 2 cm from the line). Felix: push further (130 -> 90): strike axle y about 928, wheel front edge 6 cm from the midline (the safety stops at 2 cm).  2026-12-21: always 13 cm from the real midline (860), strike axle y = 903. 2026-12-21: 865 -> 870 (Felix: 13 cm from the midline when it is struck), strike axle y = 913. 2026-12-21: 875 -> 865 (Felix: stop 1 cm further from the midline), strike axle y = 908. 2026-12-19 (Felix): object centre 125 mm before the midline = its front side 10 cm from the midline. Strike axle y ≈ 875 + 43 = 918 */
/* 2026-12-21 (Felix): the object kept touching the left wheel, because the claws leave the cube at the drop heading, crooked for the 90 deg strike.
 * Now the robot pushes it straight with the club while driving a curve (wall strike only). The club motor does not move, it is locked (HOLD) at the ready position:
 *   drop -> back off -> turn right to 90 -> ONE smooth drive: past the object, a curve to the left (the club then stands almost parallel to the crooked cube
 *   and touches it), then (Felix: no more driving forward, saves distance) turn right IN PLACE back to 90, the club takes the object along and turns it straight -> swing.
 *   The drop spot is calculated backwards from STRIKE_OBJ_Y_MM. */
#define STRIKE_PUSH_TURN     1       /* 1 = as above; 0 = old way: drop at STRIKE_OBJ_Y_MM, drive up beside it and strike */
#define STRIKE_PASS_MM       140.0   /* the object is this far to the left (centre to centre) while driving past it */
#define STRIKE_CURVE_DEG     25.0    /* 2026-12-21: 20 -> 25. How far the curve goes to the left; the cube stands about 31 deg crooked. Larger = flatter contact, but the right wheel gets closer to the midline (25: 30 mm left, safety stop at 20) */
#define STRIKE_AXLE_EXTRA_MM 3.0     /* object dropped too close to the midline: the axle still goes at most this far past the planned strike spot */
#define STRIKE_PRE_CONTACT_MM 20.0   /* 2026-12-21: drive at normal speed until this much before the club can touch the object, only then at STRIKE_PUSH_SPEED */
#define STRIKE_PUSH_SPEED    120     /* pushing speed (count/s), slow so the object does not slide ahead of the club */
#define RECAL_Y_AFTER_STRIKE 1       /* 2026-12-21 (Felix): after every strike reverse into the back wall (rear touch sensor) to correct y; costs about 8 s */
#define STRIKE_AWAY_MM       100.0   /* before that, drive this far toward the middle of the field */
#define INGAME_RECAL         0       /* 2026-12-21: 1 -> 0 (Felix: walls only with the touch sensor, the ultrasonic is not reliable for this). 2026-12-20: 1 = at observation points near a wall, measure it with the ultrasonic (confirmed by backing off) and correct x / y */
#define RECAL_MID_AFTER_MS   70000   /* 2026-12-22 (Felix): in a match the one wall touch (side wall only) comes after the first strike that ends after this time (~half time) */
#define RECAL_AFTER_SHOT     2       /* 2026-12-21 (Felix): in a game touch the walls only once, after this many strikes (back wall + side wall, about 19 s). Single tests: after every strike */
#define RECAL_X_AFTER_STRIKE 1       /* 2026-12-21 (Felix): after the back wall also reverse into our side wall with empty claws: exact x for the next object. Not after the last one */
#define RECAL_X_AT_Y_MM      260.0   /* do that at this y: away from the red corner piece (legs 10 cm) */
#define RECAL_MIN_MM         60.0    /* only walls whose expected distance from the sensor is in this range (17 cm range, minus the back-off) */
#define RECAL_MAX_MM         140.0
#define RECAL_BACK_MM        30.0    /* back off this much between the two readings: a wall reading grows by this much, a floor echo does not */
#define RECAL_TOL_MM         12.0
#define RECAL_GATE_MM        150.0   /* a correction larger than this is not trusted */
#define RECAL_BEFORE_DROP    0       /* 2026-12-21: 1 -> 0 (Felix): no wall touch while an object is held, it wastes time; the walls are touched after each strike instead (RECAL_X_AFTER_STRIKE). 2026-12-20: field 1 wall strike: reverse into the west wall (rear touch sensor) before the drop: exact x and heading */
#define RECAL_SKIP_MM        800.0   /* 2026-12-21: driven less than this since the rear last touched a wall (or since the start) = position still exact, no wall touch before the drop (saves ~5 s and the turn to the right) */
#define RECAL_ALIGN_X_MM     260.0   /* where to turn before reversing into the west wall (axle x; turning in place needs > 239) */
#define STRIKE_BACK_MM       90.0    /* 2026-12-20: 70 → 80 → 90 (Felix), Felix: claw tips touched the object when turning. 2026-12-19: after dropping, reverse this much before turning right to 90° (claws clear of the object) */
#define STRIKE_PREDROP_MM    150.0   /* 2026-12-19: line up on the drop heading this far before the drop spot, then drive straight in (turning closer to the wall would hit it) */
#define STRIKE_WALL_CLEAR_MM 70.0    /* 2026-12-21: 90 -> 70, otherwise the object cannot end 13 cm from the wall; about 3 cm really left. 2026-12-21: 70 -> 90 (Felix: 2 cm more room for the front claws and the club when turning). 2026-12-21: 100 -> 70 (Felix: 6 cm were left between the claw and the wall). 2026-12-21: 20 -> 60 -> 100 (Felix: the left claw touched the fence when opening; the push turn also moves the robot closer to the wall). Object dropped about 19 cm from the wall. 2026-12-19: open claw tip must stay this far from the wall at the drop spot; limits how close the object can go (≈ 10 cm centre) */
#define LAUNCH_HEADING_OFFSET_DEG  0.0   /* if after testing the object always goes a fixed angle left/right of the front, put it here (counter-clockwise positive) */

/* Strike point (robot frame, measure "the front edge of the club head when the club is vertical"). No change needed when switching sides: the club is always on the robot's left */
#define SWING_X_MM           -68.0   /* 2026-12-19 measured by Felix: club head front edge 6.8 cm BEHIND the wheel centre (was a guess of 30; strike missed, object 13.5 cm in front of the head). Original note: how many mm the front edge of the club head is in front of the axle (negative if behind the axle) */
#define SWING_Y_MM           120.0   /* 2026-12-19 measured by Felix: 12 cm (was a guess of 140). Original note: how many mm the centre of the club head is to the "left" of the robot's centre line */
#define STRIKE_LANE_OUT_MM   25.0    /* 2026-12-21: 15 -> 25 (Felix): 1 cm further from the left wheel, both fields. 2026-12-21: 5 -> 15 (Felix): the cube touched the left wheel when struck. Flies off at an angle? -> back to 5. 2026-12-19 (2nd): 15 → 5, Felix: object 1 cm closer to the body, it flew off at an angle. 2026-12-19: the object passes this much further left than the club head centre (it rubbed the left wheel at 0). Larger = safer from the wheel, but hits more off-centre */
#define STRIKE_GAP_MM        0.0     /* distance from the object's back edge to the club head's front edge. If the club is stopped by the block and can't reach the object → make it negative (e.g. -5) */
#define LAUNCH_BACKOFF_MM    100.0   /* how far to reverse after putting the object down before turning: the object must be further from the axle than the claw turning radius 22 cm + object radius + margin */
#define STRIKE_STILL_MS      200     /* 2026-12-21: wheels AND heading unchanged for this long = the robot stands still */
#define STRIKE_STILL_MAX_MS  1000    /* 2026-12-21: 2500 -> 1000. Wait at most this long for that (the held wheels can tremble by a count, then it never looked still) */
#define STRIKE_LEAVE_MM      150.0   /* 2026-12-21: after the strike reverse this much, away from the midline, before turning */
#define STRIKE_SETTLE_MS     0       /* 2026-12-21: 300 -> 0 (Felix: no extra wait, STRIKE_STILL_MS already checks that the robot stands still). 2026-12-19: after the robot has stopped at the strike spot, wait this long more before swinging */
#define STRIKE_SPEED         250     /* speed of the last forward drive at parking spot 2 (the object slides past the claws into the club's path), count/s */
#define GRAB_REACH_MM        183.0   /* 2026-12-19 (3rd): 183 → 203 → back to 183 (Felix). Earlier: measured holding, sensor front → object near face = 48 mm → 110 + 48 + 25 = 183. Before: 175, 2026-12-13 measured: when holding, axle centre → object centre = 17.5 cm (object about 175 − 110 − 25 = 4 cm from the ultrasonic sensor) */

/* ---------- Searching for objects (search.c) ----------
 *   Method: turn slowly in place once, recording (heading, ultrasonic distance) while turning. Each reading is compared with "the distance the wall should be in this direction";
 *         a continuous stretch clearly closer than the wall = an object. See the explanation at the top of search.c for details.
 *   Observation points are all Robot 1 view; wrap them with FX() when used. The program automatically keeps observation points inside the area where "turning once in place will not hit a wall / touch the middle line". */
/* Starting positions of the 5 objects (Robot 1 view, field drawing 2026-12-12: P1..P5, with FX() also Q1..Q5 for field 2). x from our start-side fence, y from our short fence */
#define SEARCH_PRIOR_OBJECTS    { { 610.0, 500.0 }, { 610.0, 100.0 }, { 1110.0, 700.0 }, { 1110.0, 400.0 }, { 1110.0, 100.0 } }
/* 2026-12-21 (Felix): the objects start at known spots, so drive straight to them instead of scanning the field.
 * Why the scan found nothing: the ultrasonic only sees 17 cm, it often gives a false ~7 cm echo that hides the object (it stays the same while driving, so only
 * driving toward an object tells them apart), and at the first scan point (600, 300) the turning claws (radius 22 cm) could sweep P1 and P2 away (20 cm).
 *   { spot number, heading (Robot 1 view), stand-off axle -> object, extra }; heading 999 = straight from where the robot is.
 *   extra = look at most this many mm past the expected grab point. 2026-12-21 test: the objects at P2 and P4 were ~3 cm further than calculated.
 *   P5 has less room (fence). P4 60 -> 35: with 60 the robot drove 4 cm further than in the two good runs, right up to the cylinder, which then fell over in the claws.
 *   2026-12-21: P2 -45 -> -90 (from the middle, flat onto the face): at 45 deg the sensor looks at the edge of the cube, which throws the echo aside (seen only at
 *   the last moment in one run, not at all in the next). P1 stands on that way, so P1 must come first. P5 stays at -45: the club or a claw would hit the side fence */
/* P2 and P5 lie 10 cm from the fence: coming along the fence the claws would hit it */
/* 2026-12-22: 5th value = drive at a point this many mm beside the spot (Robot 1 x).
 * P5: at -45 deg the sensor saw the EDGE of the cube and missed it 6 of 6 times. Straight down (-90) the robot can not turn after the grab: the rear and the
 * club come to the side wall. -60 deg leaves the claws 1-2 cm from the wall / corner arc at the grab and 3 cm when turning after 10 cm back.
 * If it is not found anywhere, the last round grabs blind at the spot */
/* 2026-12-22 (Felix): order 1 2 5 4 3 (was 1 2 4 3 5): after P2 the corner spot P5 lies on the way along the short fence */
#define SPOT_PLAN               { { 1, 999.0, 330.0, 60.0, 0.0 }, { 2, -90.0, 300.0, 60.0, 0.0 }, { 5, -60.0, 330.0, 30.0, 0.0 }, { 4, 0.0, 300.0, 35.0, 0.0 }, { 3, 0.0, 330.0, 60.0, 0.0 } }
/* 2026-12-22 (Felix): the corner spot P5 is approached on a CURVE: the robot can not turn in place near the fence (claws, club), so it starts at
 * CURVE_H0 and turns slowly while driving, toward the side wall, to CURVE_H1 (almost facing the back wall: the sensor sees a flat face of the cube).
 * Then straight on with the sensor checking (CURVE_LOOK_MM before the grab point). Out the same way, reversing. P5's shift -30 = 3 cm toward the
 * field middle. By calculation the robot stays 4 cm from the fence and the round corner */
#define SPOT_CURVE_NR           5
/* 2026-12-22 (Felix): along the SHORT fence (back wall): from -35 to -5 deg, almost facing the side wall, cube taken 3 cm toward the field (y + 30).
 * This way passes over P2: used only when P2's object is gone (struck, or not in a -p test); else the old way along the long fence (-55 -> -85, x - 30).
 * By calculation 2.4 cm from the fences / round corner, the turn at the curve start 2.5 cm from the back wall */
#define CURVE_H0_DEG            -40.0   /* 2026-12-22: -35 -> -40 */
#define CURVE_H1_DEG            -15.0   /* 2026-12-22 (Felix): stop turning once the robot points at P5, drive at it diagonally (was 0 = parallel to the back wall) */     /* 2026-12-22 (Felix): -5 -> 0, parallel to the back wall is enough */
#define CURVE_SHORT_R_MM        400.0   /* 2026-12-22: 600 -> 400 with the end at -15: by calculation 6 cm from the back wall on the curve, 2 cm (claw tip to the round corner) at the grab, 6 cm when turning at the start */   /* 2026-12-22: 500 -> 600 with the end at 0 deg: 3.1 cm from the back wall on the curve, 3.8 cm when turning at its start */
#define CURVE_DX_MM             0.0
#define CURVE_DY_MM             25.0    /* 2026-12-22: 50 -> 25 with the diagonal end: aim 2.5 cm beside P5's centre, aimed at the centre the right claw tip would touch the round corner. Was 30 -> 50 */    /* 2026-12-22: 30 -> 50 (field 2: the left claw rubbed the back wall) */
#define CURVE_LONG_H0_DEG       -55.0
#define CURVE_LONG_H1_DEG       -85.0
#define CURVE_LONG_DX_MM        -30.0
#define CURVE_LONG_DY_MM        0.0
#define CURVE_R_MM              500.0
#define CURVE_LOOK_MM           120.0
#define CORNER_FENCE_MM         4.0     /* 2026-12-22: last straight into the corner: claw tips may come this close to the fence / round corner (else 12) */
#define CURVE_END_TOL_DEG       2.0     /* after the curve: turn to CURVE_H1 only if further off than this */
#define CURVE_SPEED             200
#define GOTO_ARC                1       /* 2026-12-22 (Felix): goto turns while driving (arc, then straight) instead of stop - turn - drive */
#define GOTO_ARC_R_MM           200.0   /* arc radius */
#define GOTO_ARC_MIN_DEG        8.0     /* smaller turns: the old way (straight with heading control) */
#define GOTO_ARC_CLEAR_MM       40.0    /* the robot's corners stay this far inside the fences / round corners on the whole way, else the old way */
#define GOTO_ARC_MID_MM         60.0    /* ... and this far from the midline */
#define UNSTUCK_DEG             12.0    /* 2026-12-22 (Felix): a stuck turn turns back this much the other way, then tries again */
#define UNSTUCK_TRIES           2
#define SCAN_MAX_MS             30000   /* 2026-12-22 (Felix: too long before the blind grab): scan the field at most this long, then grab blind */
#define BLIND_EXTRA_MM          25.0    /* 2026-12-22: 15 -> 25 (Felix: 1 cm further).  2026-12-22 (Felix): the blind grab drives this much further than the calculated grab point */
#define CORNER_R_MM             110.0   /* 2026-12-22 measured by Felix: each corner is a quarter circle, radius 11 cm, touching both fences */
/* 2026-12-21 (Felix): P1, P2, P5 are cubes: all struck to the opponent's start area. P3, P4 are cylinders: only put into the centre circle, never struck.
 * The two cylinders stand side by side in the circle (diameter 30 cm), each CENTER_SLOT_MM beside its centre: 16 cm apart, so the claws (9 cm to each side
 * when open) do not touch the first one while the second is put down */
#define SPOT_CYLINDERS          "34"
#define CENTER_SLOT_MM          80.0
/* 2026-12-22: places in the circle (Robot 1 view, from its centre): 1st and 2nd cylinder side by side, then objects found by the last scan
 * 9 cm closer to our side (the robot can not reach over the midline). Circle radius 150, objects about 7 cm wide: at least 9 cm apart */
#define CENTER_SLOTS            { { CENTER_SLOT_MM, 0.0 }, { -CENTER_SLOT_MM, 0.0 }, { 0.0, -90.0 }, { 100.0, -90.0 }, { -100.0, -90.0 } }
#define SPOT_MIN_TIME_CENTER_MS 40000   /* like SPOT_MIN_TIME_MS, for a cylinder (shorter: no strike) */
/* 2026-12-21 (Felix): after all spots were visited: count the objects that were placed, go back to the spots of the missing ones and look around them, further to the sides */
#define OBJECTS_TOTAL           5
#define SPOT_AROUND_DEG         { 18.0, -18.0 }   /* 2026-12-22 (Felix: searching took too long): was 0, 12, -12, 24, -24 (0 was already tried in round 1). from the stand-off: 24 deg = about 13 cm beside the spot */
#define SPOT_AROUND_EXTRA_MM    60.0    /* look this much further than the spot (less if a fence is in the way) */
#define SPOT_AROUND_FENCE_MM    12.0    /* the open claws stay at least this far from the fences while doing that */
#define SPOT_AIM_DEG            10.0    /* not found: back to the stand-off, try again this much to the left and to the right */
#define SPOT_WALL_BACKOFF_MM    100.0   /* grabbed next to a fence (P2, P5): back off this much before turning */
#define SPOT_MIN_TIME_MS        55000   /* 2026-12-21: 45 -> 55 s. No new object when less time is left: P4 took 44 s until the club hit it, and carrying is slower now */
#define SEARCH_AVOID_MM         (ROBOT_HALF_WIDTH_MM + OBJ_RADIUS_MM + 50.0)   /* driving paths stay at least this far from known objects (incl. 5 cm position error) */
#define SEARCH_PHASE1_SCANS     10      /* first 10 scans of the game: only at observation points on the object side (opposite the start area) */
#define SEARCH_P1_POINTS        { { 600.0, 300.0 }, { 870.0, 250.0 }, { 870.0, 560.0 } }   /* 2026-12-19: 3 points, each within ~28 cm of the prior object positions (17 cm range). Was { 850, 280 }, { 820, 720 }. Old note: */ //   /* phase 1 observation points, each ≥ 27 cm from the starting positions of all 5 objects */
#define SEARCH_LANES            3       /* 2026-12-19: phase 2 searches along this many lanes parallel to the side walls (wall lane, middle, other wall lane) */
#define SEARCH_LANE_STEP_MM     240.0   /* 2026-12-19: stop and scan every this many mm along a lane (sees ~28 cm around the axle) */
#define SEARCH_STEP_MM          300.0   /* phase 2 zig-zag search over the whole field: spacing of observation points. For "one turn every 10 cm" change to 100 (much slower) */
#define SEARCH_SCAN_SPEED       60      /* wheel speed while scanning, count/s. 2026-12-21: 90 -> 60 (Felix: turned too fast to see anything), about 28 deg/s, one turn takes about 13 s. Only used after all known spots were visited */
#define SEARCH_MAX_RANGE_MM     170.0   /* 2026-12-19: 800 → 170 (floor echo at 189). Was 800. Original note: ultrasonic readings beyond this are not treated as objects (echoes from small 4 cm high things are unreliable that far) */
#define SEARCH_WALL_MARGIN_MM   50.0    /* 2026-12-19: 120 → 50 (Felix): objects 10 cm from the fence are only 7.5 cm closer than the wall. A reading must be this much closer
                                      * than the "expected wall distance" to count as an object; a wall mistaken for an object is caught by the approach confirmation */
#define SEARCH_EDGE_MARGIN_MM   20.0    /* estimated object centre closer than this to a wall → treated as a corner echo */
#define US_BEAM_HALF_DEG        12.0    /* TODO ultrasonic beam half-angle: put a cube 40 cm in front, turn slowly and measure "the angle range where it is seen" / 2 */
#define SEARCH_US_GHOST_LO_MM   318     /* 2026-12-13: readings in this range are not used when searching. The real robot keeps giving a fixed false reading of 326,
                                         * in the 2026-12-13 dump it formed a fake object (441, 465) on its own. To disable, set LO larger than HI */
#define SEARCH_US_GHOST_HI_MM   334
#define SEARCH_MIN_HITS         2       /* a stretch needs at least this many readings to count as an object (filters noise) */
#define SEARCH_MAX_OBJ_WIDTH_MM 150.0   /* estimated width (after removing the beam) larger than this → not a game object (opponent robot, etc.) */
#define OBJ_RADIUS_MM           25.0    /* cube / cylinder are both 5 cm wide: the ultrasonic hits the front, the centre is 2.5 cm further back */
#define SEARCH_STANDOFF_MM      270.0   /* 2026-12-19: 350 → 270 so the object face (270−110−25 = 135 mm) is inside the 170 mm range; still > claw turning radius ~25 cm. Was 350. Original note: once found, first drive to "axle 35 cm from the object" and scan again up close (must be more than the claw turning radius ~25 cm) */
#define SEARCH_REFINE_HALF_DEG  25.0    /* close-up scan ±25° */
#define SEARCH_REFINE_GATE_MM   150.0   /* close-up scan finds something further than this from the first estimate → treat as lost */
#define SEARCH_APPROACH_SPEED   250     /* drive slowly into the claws for the last part */
#define SEARCH_FEEDBACK_MM      90.0    /* 2026-12-19: last part of search_approach: stop this far (axle) before the final grab point, measure the ultrasonic, then drive the rest from the reading (not only odometry) */
#define SEARCH_FEEDBACK_TOL_MM  60      /* reading within this of the expected distance = the object is where we think, use the reading to correct the last drive */
#define SEARCH_FEEDBACK_LOST_MM 120     /* reading further than expected by this much (wall / nothing) = the object is not ahead: do not close the claws on air, return MOVE_ERROR */
#define SEARCH_CONFIRM_EXTRA_MM 120.0 /* 2026-12-19: search_approach drives at most this much past the expected grab point while confirming the object */
#define SEARCH_FAIL_RADIUS_MM   80.0    /* after 2 failed grabs at the same position, stop going there */

/* ---------- Command front: grab the object right in front (2026-12-13) ---------- */
#define FRONT_MAX_MM         170     /* 2026-12-19: 800 → 170 (floor echo at 189, see US_MAX_VALID_MM). Was: 800. Original note: only an ultrasonic reading within this distance counts as "an object in front" (further away it easily sees a wall or something else) */
#define FRONT_CONFIRM_MM     40.0    /* 2026-12-19: front confirms every reading by driving this far: a real object gets ~this much closer, a floor echo does not change */
#define FRONT_SEARCH_MAX_MM  600.0   /* 2026-12-19: front gives up after driving this far without a confirmed object */
#define FRONT_BACKOFF_MM     150.0   /* how far command front reverses after grabbing (frontcenter does not reverse) */

/* ---------- Wall alignment / grab check (2026-12-12) ---------- */
#define REAR_TOUCH           1       /* 1 = touch sensor at the back, reversing into the wall presses it; 0 = not fitted, watch for the wheels stopping (unreliable when slipping) */
#define REAR_TOUCH_TILT_DEG  5.0     /* 2026-12-21 (Felix): the touch sensor sits at the rear RIGHT and was not pressed fully when the whole rear hit the wall flat:
                                      * reverse with the front turned this much to the right, so the sensor corner hits first; then push until the rear is flat */
#define REAR_TOUCH_SIDE_MM   75.0    /* sensor this far right of the centre line (TODO measure; only used if the rear does not get flat) */
#define TOUCH_EXTRA_MM       200.0   /* 2026-12-21: same as ALIGN_EXTRA_MM, but with the rear touch sensor: it tells when the wall is reached, so look for it further */
#define ALIGN_EXTRA_MM       80.0    /* when reversing into a wall, reverse at most this much more than "the computed rear-to-wall distance" (so the wheels don't keep spinning when slipping) */
#define GRIP_VERIFY_BACK_MM  60.0    /* after grabbing, reverse this much and look at the ultrasonic again: a held object moves with the robot (reading unchanged), a wall doesn't (reading grows) */
#define GRIP_VERIFY_TOL_MM   30      /* ultrasonic readings (median) before and after reversing differ by more than this → not holding anything (it's a wall or something else in front) */

/* ---------- Timing ---------- */
#define GAME_DURATION_S      180     /* game is 3 minutes */
#define SENSOR_PERIOD_MS     10      /* sensor thread 100 Hz */
#define CONTROL_PERIOD_MS    10      /* motion control loop */
#define SAFETY_PERIOD_MS     10      /* middle-line monitoring */
#define US_READ_EVERY        5       /* read the ultrasonic every 5 periods (hardware about 10–15 Hz) */

/* ---------- Motion control ---------- */
#define DRIVE_MAX_SPEED      380     /* 2026-12-22 (Felix: faster): 300 -> 380 (450 slipped on 12-19). 2026-12-19: 700 → 450 → 300, right wheel slipped on the floor (spun in place; wheels in the air were equal). Was: tacho count/s (large motor max about 1050) */
#define DRIVE_MIN_SPEED      80
#define DRIVE_EMPTY_SPEED    DRIVE_MAX_SPEED   /* 2026-12-20 (Felix): legs with empty claws (back-offs, repositioning, approach to the standoff) at full speed, was DRIVE_MAX_SPEED / 2 */
#define DRIVE_ACCEL          300.0   /* 2026-12-19: 1500 → 600 → 300, gentler start so the wheels do not slip. Was: count/s^2, acceleration when starting */
#define DRIVE_DECEL          1200.0  /* count/s^2, deceleration before arriving */
#define STRAIGHT_TOL_MM      3.0
#define HEADING_KP           12.0    /* heading correction while driving straight: 12 count/s speed difference per 1° error */
#define HEADING_KD           40.0
#define HEADING_KI           20.0    /* 2026-12-19: integral term. With P only, a stronger motor leaves a constant heading error (~2°, drifted 35 mm right over 1 m); KI removes it */
#define HEADING_I_MAX        100.0   /* anti-windup: the integral term adds at most this many count/s of speed difference */
#define HEADING_CORR_FRAC    0.3     /* 2026-12-19: heading correction at most this fraction of the speed (was 0.5). When a wheel slips, a big correction only makes it spin more */
#define TURN_MAX_SPEED       200     /* 2026-12-21: 350 -> 200 (Felix: turn slower) */
#define TURN_HOLD_MAX_SPEED  120     /* 2026-12-19: 220 → 120, Felix: turning with the object is too fast. Was 220: */ //     /* 2026-12-19: turn speed while the claws hold an object (professor: the robot is a bit too fast); estimate, tune on the real robot */
#define TURN_MIN_SPEED       60
/* 2026-12-21: a standing cylinder fell over in the claws on the way to the strike. While something is held: slower, and starting / braking softly */
#define HOLD_CUBE_MAX_SPEED  300     /* 2026-12-22 (Felix: faster): a cube can not fall over, carried at 300 (a cylinder stays at HOLD_MAX_SPEED) */
#define HOLD_CUBE_ACCEL      200.0   /* count/s^2 with a cube */
#define HOLD_MAX_SPEED       200     /* count/s, straights (empty: DRIVE_MAX_SPEED) */
#define HOLD_ACCEL           100.0   /* count/s^2 (empty: DRIVE_ACCEL) */
#define HOLD_DECEL           200.0   /* count/s^2 (empty: DRIVE_DECEL) */
#define HOLD_HEADING_KD      0.0     /* 2026-12-21 (Felix: the cylinder fell while driving straight): the gyro counts in 1 deg steps, each step gave a 40 count/s kick to the wheels (HEADING_KD) */
#define HOLD_TURN_ACCEL      150.0   /* count/s^2, turns start softly (empty: at once) */
#define HOLD_WALL_SPEED      120     /* count/s, reversing into the wall (empty: 200) */
#define HOLD_WALL_PUSH       100     /* count/s, pushing the rear flat (empty: 150) */
#define TURN_KP              6.0
#define TURN_TOL_DEG         1.0
/* 2026-12-21: before a strike the robot pointed up to 2.6 deg wrong (it runs on after the turn). Over a slide of 50 - 60 cm that is 2 - 3 cm to the side, so two
 * cubes could still meet. Now it waits until it stands, looks at the heading again and turns the rest slowly */
#define TURN_FINE_SPEED      45      /* count/s */
#define TURN_FINE_TOL_DEG    1.3     /* 0.8 made it swing to and fro (-1.2, +0.8, -1.2 deg), each time the club nudged the cube */
#define TURN_FINE_WAIT_MS    120     /* standing still before the heading is read */
#define TURN_FINE_TRIES      3
#define STALL_TIMEOUT_MS     400     /* no progress for this long → considered stuck */

/* Heading fusion: dθ = w * dθ_gyro + (1-w) * dθ_encoder (falls back to encoders only when there is no gyro) */
#define GYRO_WEIGHT          0.98

/* ---------- Position correction ---------- */
#define US_MIN_VALID_MM      40
#define US_MAX_VALID_MM      175     /* 2026-12-19: was 2000. The sensor is 1 cm above the floor: its cone hits the floor ~19 cm ahead (fixed 189 mm echo, gone when the robot is lifted).
                                      * Anything ≥ 175 is "nothing seen within range"; Felix accepts a 17 cm range and more scanning */
#define US_GATE_MM           150.0   /* measured and expected differ too much → treated as seeing an object/opponent, not used */
#define AXIS_ALIGN_TOL_DEG   8.0     /* the front must be roughly aligned with a coordinate axis to use the ultrasonic correction */

/* 2026-12-13: USE_COLOR_MIDLINE changed to 0. With the colour sensor connected, it took the edge of the centre circle (or tape on the floor) for the middle line,
 * changed the axle y to ~900 → axle "too close to the middle line" → safety stopped the robot halfway / before the centre circle. Now we rely on odometry only. */
/* ---------- Safety: middle line ----------
 * Changed 2026-12-12: the rules only require "the axle centre must not cross the middle line", the claws may go over. So safety.c now only looks at the axle centre:
 *   Slow-down line: axle y > MIDLINE_Y_MM − MIDLINE_AXLE_WARN_MM = 850 start slowing down
 *   Stop line:      axle y > MIDLINE_Y_MM − MIDLINE_AXLE_STOP_MM = 920 → forced stop, reverse MIDLINE_BACKOFF_MM
 *   The 8 cm is left for odometry error (wheels slip). Can be made smaller once odometry is shown to be accurate. */
#define MIDLINE_AXLE_WARN_MM 90.0    /* 2026-12-19: now measured from the WHEEL EDGE, not the axle (Felix: the wheel edge must not touch the line). Slow down below 90 mm */
#define MIDLINE_AXLE_STOP_MM 20.0    /* 2026-12-19: wheel edge closer than 20 mm to the middle line → stop & back off. Facing the line that is axle y = 952; side-on axle y = 905.
                                      * Strike spot: axle y≈918 facing the line → wheel edge 54 mm from the line. Drop spot: axle y 875 side-on → wheel edge 50 mm */
#define WHEEL_OUTER_HALF_MM  75.0    /* robot centre → outer side of a wheel (tyres about 15 cm across the outside) — TODO check with a ruler */
/* The two below are "not" used by safety: search.c uses them when planning observation points and detour points, keeping the claw tips this far from the middle line (turning in place won't sweep over the middle line) */
#define MIDLINE_WARN_MM      50.0
#define MIDLINE_STOP_MM      20.0
#define MIDLINE_BACKOFF_MM   100.0
#define BACKOFF_SPEED        300
#define USE_COLOR_MIDLINE    0       /* colour sensor sees the middle line → use it to correct the axle y (the sensor is COLOR_OFFSET_MM in front of the axle, so it always reaches the middle line before the axle) */
#define MIDLINE_COLOR        1       /* COL-COLOR: 0 none 1 black 2 blue 3 green 4 yellow 5 red 6 white 7 brown */
#define COLOR_PLAUSIBLE_MM   300.0   /* only trust the colour reading when odometry says the colour sensor is this close to the middle line, to avoid mistaking other black lines on the field */

/* ---------- Gripper (changed on 2026-12-12 to hard-coded angles, no more "turn until stuck" calibration) ----------
 *   This gripper never gets stuck at the end of its travel (the gears slip and keep spinning), and forcing it fully closed bends the mechanism, so:
 *     - All angles are measured with "claws fully closed (closed gently by hand, not forced by the motor)" = 0, measured on the EV3 with ./grip_jog.sh.
 *     - When grabbing it only closes to GRIP_CLOSE_POS (just holding the object), it never turns to 0.
 *     - Rest position = GRIP_CLOSE_POS: before every ./robot run the claws must be here; the program turns them back here automatically before it ends.
 *       Exception: when game time runs out (motors locked) or the program crashes they are not turned back → adjust them back with ./grip_jog.sh before the next run.
 *   Whether something is held: use the ultrasonic sensor (the objects are hollow, the touch sensor may not get pressed; the touch sensor is no longer used for this). */
#define GRIP_OPEN_POS        2280    /* 2026-12-19 (2nd): at the mechanical stop (2370) the open claws block the ultrasonic (empty: 189 mm). 90° less = 2280: sensor clear (760–800 mm / far). Earlier: stop at 2370. Before: 2026-12-13 measured: fully open (motor degrees, counted from fully closed). 1800 was not fully open yet, needs 720° more → then the claws block the ultrasonic sensor */
#define GRIP_CLOSE_POS       240     /* 2026-12-19 (8th): 600 → 510 → 420 → 510 → 420 → 330 → 240 (Felix: close 90° more), Felix: close 90° more each time to hold firmly. Before: 600, 2026-12-19 (2nd): grab = 1770° in from the stop (2370) → 600; open 2280 → grab 600 = 1680°. Earlier: 2026-12-19 re-measured in one go with grip_jog.sh: fully open → just holding a game piece = 1820° → 2370 - 1820 = 550, then +10° (Felix: a bit more gap). Before: 2026-12-12 measured: position that holds the object (not fully closed, must not close tighter) */
/* 2026-12-13: when fully open the claws block the ultrasonic sensor (fully open reads a fixed 74 mm, claws at the rest position read 955 = can see ahead).
 *   1 = when looking for objects and measuring distance the claws stay at the rest position (GRIP_CLOSE_POS), open only just before reaching the object
 *   0 = old way: open the claws at the start */
#define GRIP_LOOK_CLOSED     0       /* 2026-12-13 changed back to 0: the claws will be made longer downward, and then the ultrasonic sees them at the rest position → open fully before measuring distance */
#define GRIP_RECAL           1       /* 2026-12-20: 1 = after an event that may have knocked the claws (blocked in front, a turn blocked, an open that got stuck), the next open first runs past the fully-open stop (the gears slip there) and re-zeroes. Not done routinely (wear) */
#define GRIP_STOP_POS        2370    /* the fully-open mechanical stop (measured 2026-12-19) */
#define GRIP_RECAL_OVERRUN   300     /* turn this much past the stop: corrects up to this much error. About 1 s extra per open at GRIP_RECAL_SPEED */
#define GRIP_RECAL_SPEED     300     /* slow, so the slipping gears are not hammered */
#define GRIP_RELEASE_FRAC    0.55    /* 2026-12-22: putting an object down opens only this part of the way before backing off, then opens on while driving */
#define GRIP_SPEED           750     /* 2026-12-22 (Felix: faster claws): 600 -> 750 (900 slipped on 12-13; check that the claws still follow). count/s. 2026-12-13: 900 slips (motor reaches the position, the claws don't follow), 400 is fine; trying 600. If it slips change back to 500 or 400 */
#define GRIP_START_OPEN      1       /* 2026-12-19: 1 = at the start position the claws are OPEN (they must be open to stay inside the square start area); 0 = closed at GRIP_CLOSE_POS */
#define GRIP_START_POS       (GRIP_OPEN_POS)   /* 2026-12-19: motor angle of the claws at the START pose (counted from fully closed = 0). It does NOT have to be fully open: if the start pose is
                                                * narrower than fully open (so the robot fits the square), put the measured angle here, e.g. #define GRIP_START_POS 2200.
                                                * Measure it with tools/grip_jog.sh: close by hand to 0, jog to the start pose, press o and read the number. Keep the start pose the same every run. */
#define GRIP_RANGE_DEG       ((GRIP_OPEN_POS) > (GRIP_CLOSE_POS) ? (GRIP_OPEN_POS) - (GRIP_CLOSE_POS) \
                                                                 : (GRIP_CLOSE_POS) - (GRIP_OPEN_POS))
/* After grabbing, look at several ultrasonic readings in a row (gripper_has_ball). One reading counts as "something there" when:
 *   ≤ GRIP_US_HAS_MM, or it falls inside GRIP_US_FLAT_LO_MM–GRIP_US_FLAT_HI_MM (false reading of a flat face pressed against it).
 *   Enough of them (≥ GRIP_US_HITS) = grabbed. How to measure: claws at GRIP_CLOSE_POS, run ./robot sensors and look at raw. */
#define GRIP_US_HAS_MM       90      /* 2026-12-13 measured (ultrasonic 1 cm higher than the object): cylinder in the claws, close to the sensor but not touching = 58;
                                      * nothing in the claws = 120 (sees the claws themselves); cylinder outside the claws = 185 → threshold taken between 58 and 120.
                                      * Old (2026-12-12) measured 2026-12-12 (object pressed against the ultrasonic): cylinder side 78–82, cylinder hollow bottom 82–86, cube hollow face 51, tilted 40;
                                      * standing cylinder or cube solid face fully pressed against it = 326 (false reading); empty claws = 2550 */
#define GRIP_US_FLAT_LO_MM   300     /* range of the false reading when a flat solid face is fully pressed against it (measured, always 326). Cost: when a grab fails, something 30–35 cm in front */
#define GRIP_US_FLAT_HI_MM   350     /* happens to be mistaken for a grab. Add a stop block inside the claws so objects can't touch the sensor, then these two lines can be removed */
#define GRIP_US_CHECK        0       /* 2026-12-13: 1 = after grabbing, use the ultrasonic to check whether something is held (+ reverse check); 0 = no check, claws closed = grabbed.
                                      * When the ultrasonic is higher than the object and readings are unstable, use 0 first (downside: can't tell an object from a wall in the claws) */
#define GRIP_US_SAMPLES      5       /* how many new ultrasonic readings to look at (about one every 50 ms) */
#define GRIP_US_HITS         3       /* how many of them must be close enough to count as grabbed */

/* ---------- Side golf club (launcher.c): changed back to the very first version on 2026-12-12, motor drives the club directly ----------
 *   Motor angle 0 = ready position: club pulled all the way back (needs a stop block behind; at start-up it turns slowly backwards until stuck to calibrate). Forward = swing forward.
 *   One strike: turn at LAUNCH_POWER_PCT speed to LAUNCH_ANGLE_DEG → BRAKE → turn slowly back to 0.
 *   After making the club longer: first test slowly with ./robot launch (lower LAUNCH_POWER_PCT first) to check the full swing does not hit the body or the floor. */
#define LAUNCH_AUTO_CAL      0       /* 2026-12-13 changed to 0: there is no stop block behind, so auto calibration keeps turning back a full turn and knocks the object away. Before start-up, put the club in the ready position by hand (LAUNCH_HIT_DEG degrees back from the strike point) */
#define LAUNCH_HOME_SPEED    150     /* reverse speed during calibration (count/s), slow so nothing breaks */
#define LAUNCH_CAL_TIMEOUT_MS 3000   /* reversed this long without getting stuck → calibration failed (check the stop block, LAUNCHER_DIR) */
#define LAUNCH_HIT_DEG       0       /* 2026-12-21: 90 -> 0 (Felix): the ready position IS the club perpendicular to the ground, there it touches the object. SWING_X/Y_MM are measured at this angle */
#define LAUNCH_STUCK_MS      200     /* no movement for this long during the swing = blocked, stop pushing */
#define LAUNCH_STUCK_PAST_MS 80      /* 2026-12-21: same, once the club is 20 deg past the object (already hit): stop sooner, saves the gears */
#define LAUNCH_FOLLOW_DEG    60      /* 2026-12-21 (Felix): the swing goes from the wind-up (-LAUNCH_WINDUP_DEG) through the vertical to at least this angle in front. Stuck before it: full power for LAUNCH_BOOST_MS */
#define LAUNCH_BOOST_MS      0       /* 2026-12-21: 300 -> 0: at 38 deg the club did not move at all with full power (hard stop), it only strains the gears. extra full-power push when the club gets stuck before LAUNCH_FOLLOW_DEG; still stuck after that = give up */
#define LAUNCH_ANGLE_DEG     170     /* TODO measure: where to brake in the swing (must be > LAUNCH_HIT_DEG, and must not hit the body or the floor) */
#define LAUNCH_POWER_PCT     83      /* 2026-12-22: 79 -> 83 (Felix: with the same settings as the good 17:35 run the cube went short 3 times, 83 right). 78 -> 79 (Felix: still a bit short). 2026-12-22: 76 -> 78 (Felix: 76 a bit short). 80 -> 76 (Felix: with the cube 25 mm out it goes straight but too far, out of the area). 2026-12-22: 80 -> 76 (Felix: with the cube 25 mm out it goes straight but too far, out of the area). 2026-12-21: 90 -> 80 again (Felix; the first cube had rubbed the left wheel, that slowed it down). 2026-12-21: 80 -> 90 (Felix: the first cube lay only 2 cm inside the opponent start area). 2026-12-21: 70 -> 80 (Felix: a bit more, the strike spot is now further from the midline). 2026-12-21: 100 (slides too far) -> 60 (a bit too short) -> 70 (Felix). swing speed, % of top speed. Force = club head speed: making the club longer works best */
/* 2026-12-21 (Felix): all cubes were struck from the same place, so the next one ran into the one before. 1st, 2nd, 3rd strike of a game:
 * SHOTn_SIDE_MM (n = field) = strike lane this much further from our side wall. A cube is 50 mm wide, the start area 300 mm: three lanes side by side */
#define SHOT1_SIDE_MM        { 0.0, 70.0, 130.0 }
#define SHOT2_SIDE_MM        { 0.0, 60.0, 115.0 }
#define LAUNCH_POWER2_PCT    91      /* 2026-12-22: 92 -> 91 (Felix). 2026-12-21: 85 -> 92 (Felix: the cube must slide about 4 cm further than on field 1). 2026-12-21: 78 -> 85 (Felix: a bit more on field 2, the way is longer there: diagonal). 2026-12-21: 75 -> 78, stopped at the near corner of the opponent start area. 2026-12-21: field 2 strike power, 80 slid a bit too far there (Felix); field 1 keeps LAUNCH_POWER_PCT */
#define LAUNCH_DIRECT        1       /* 2026-12-19: 1 = swing with raw motor power (LAUNCH_POWER_PCT % duty, no speed regulation): stronger hit. 0 = old regulated run to LAUNCH_ANGLE_DEG */
#define LAUNCH_WINDUP_DEG    90      /* 2026-12-20: 60 → 90 (Felix: object still slides too short). 2026-12-19: before a direct swing, pull the club this many degrees further back (slowly) for a longer run-up. Watch that it does not hit the body; 0 = off */
#define LAUNCH_DIRECT_BRAKE_DEG 50   /* 2026-12-21: 140 -> 50 (Felix: swinging to 60 deg in front is enough); it runs on ~10 deg after the brake. 2026-12-19: with LAUNCH_DIRECT, brake when the club passes this angle (it overshoots; check the log "stopped at" stays well clear of the body/floor) */
#define LAUNCH_RELOAD_TRIES  3       /* 2026-12-20: tries to bring the club back to the ready position after a swing */
#define LAUNCH_READY_TOL_DEG 8       /* 2026-12-20: club counts as "at the ready position" within this many degrees */
#define LAUNCH_RETURN_SPEED  200     /* speed back to the ready position (count/s) */


/* ---------- 2026-12-19: blocked for a long time → back off the other way; go back to the start at the end ---------- */
#define BLOCK_ESCAPE_MS        3000    /* 2026-12-20: 5000 → 3000. blocked this long (fence, object, opponent) -> back off the other way */
#define BLOCK_PROGRESS_MM      30.0    /* moving at least this far between two stalls restarts the blocked timer */
#define BLOCK_RETRY_PAUSE_MS   300     /* wait this long after a stall before pushing again */
#define ESCAPE_BACKOFF_MM      150.0   /* how far to go the other way */
#define ESCAPE_SIDESTEP_DEG    50.0    /* 2026-12-20: after backing off, turn this much toward the more open side ... */
#define ESCAPE_SIDESTEP_MM     200.0   /* ... and drive this far, so the next try passes beside the obstacle */
#define ESCAPE_ATTEMPTS        2       /* escapes per goal before giving it up (the caller picks another goal) */
#define RETURN_RESERVE_MS      30000   /* no new object when less than this is left: drive back to the start area */
#define HOME2_Y_ADD_MM         30.0    /* 2026-12-21: 40 -> 30, because START2_Y_MM is 10 more now: the robot goes to the same place (y 590) as before. 2026-12-21 (Felix): field 2 ended 4 cm too far from the midline. The last bit, reversing tilted into the side wall and pushing flat, moves the robot
                                        * away from the midline there (log: 25 mm, plus wheel slip), so it starts that this much closer to the midline. Field 1: moves the other way, only ~1 cm */
#define HOME_X_MM              240.0   /* 2026-12-21: 170 -> 240 (Felix: more room for the claws and the club). The robot turns here to the start heading: claws reach 219 mm, club 183 mm; then it reverses to the side wall */

#endif