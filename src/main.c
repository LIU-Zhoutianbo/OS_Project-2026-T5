/*
 * main.c — 啟動所有 thread、提供測試指令、比賽主流程
 *
 * Thread 一覽：
 *   main       : 策略 / 測試指令（呼叫阻塞式 move_* / gripper_* / launcher_*）
 *   sensors    : 100 Hz 讀感測器 → 共享 snapshot (mutex + cond)
 *   position   : 等 snapshot 更新 → 里程計 + 陀螺儀融合 → pose (mutex)
 *   midline    : 100 Hz 監控中線，必要時接管馬達
 *   gametimer  : 3 分鐘到 → 停掉所有馬達
 *   (sim)      : 只有模擬模式才有，1 kHz 物理模擬
 */
#include "common.h"
#include "config.h"
#include "hal.h"
#include "robot_state.h"
#include "sensors.h"
#include "position.h"
#include "movement.h"
#include "gripper.h"
#include "launcher.h"
#include "safety.h"

#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

static void on_signal(int sig) { (void)sig; system_request_shutdown(); }

static void print_pose(const char *label)
{
    pose_t p;
    position_get(&p);
    LOG("pose", "%-14s x=%7.1f  y=%7.1f  th=%7.1f", label, p.x, p.y, p.theta);
}

/* ------------------------------------------------------------------ */
/* Strategy building blocks for competition #1 (tests 1-5) and the demo game.
 *
 * "Send" = hockey-puck shot: carry the object north with the claw, put it down near the midline,
 * back off, turn RIGHT 90 deg so that the LEFT side (striker) faces the midline, creep so that the
 * strike plane crosses the object, strike. The object slides north into the opponent's starting area.
 */
typedef struct { double x, y; char kind; } field_object_t;
static const field_object_t our_objects[] = { OUR_OBJECTS_INIT };
#define N_OBJECTS        ((int)(sizeof our_objects / sizeof our_objects[0]))
#define SLOW_SPEED       350            /* count/s while the claw is around an object */
#define STANDOFF_MM      120.0          /* stop this far before the claw position and range the object */
#define CYCLE_MIN_MS     25000          /* do not start a new object with less time than this */

/* median of 5 ultrasonic readings (mm) or -1 */
static double us_median(void)
{
    double v[5];
    int n = 0, k = 0;
    uint32_t seq = 0;
    for (int i = 0; i < 160 && n < 5; i++) {
        sensor_snapshot_t s;
        if (!state_wait_sensors(seq, &s, 50)) continue;
        seq = s.seq;
        if (k++ % US_READ_EVERY) continue;
        if (s.us_mm > 0) v[n++] = s.us_mm;
    }
    if (n < 3) return -1;
    for (int i = 1; i < n; i++)                       /* insertion sort */
        for (int j = i; j > 0 && v[j] < v[j - 1]; j--) { double t = v[j]; v[j] = v[j - 1]; v[j - 1] = t; }
    return v[n / 2];
}

/* Test 1: an object is in front of the robot on its centre line. Range it with the ultrasonic sensor,
 * drive until it sits in the claw, close the claw. expected_ahead = axle->object distance if known
 * (used when the ultrasonic does not see the object), or -1. The front guard is switched off here. */
static int pickup_in_front(double expected_ahead)
{
    gripper_open();
    move_set_front_guard(false);

    double d = us_median(), ahead = -1;
    if (d > 0) ahead = US_OFFSET_MM + d + OBJ_HALF_MM;
    if (ahead > 0 && expected_ahead > 0 && fabs(ahead - expected_ahead) > 80.0) {
        LOG("main", "ultrasonic says %.0f mm but expected %.0f mm - not the object, using the expected value", ahead, expected_ahead);
        ahead = expected_ahead;
    }
    if (ahead < 0) ahead = expected_ahead;
    if (ahead > 700.0) { LOG("main", "nothing close in front (%.0f mm)", ahead); return -1; }
    if (ahead < 0) LOG("main", "ultrasonic blind (object closer than %d mm?) - closing the claw where we are", US_MIN_VALID_MM);
    else LOG("main", "object centre is %.0f mm ahead of the axle", ahead);

    double go = ahead > 0 ? ahead - HOLD_OBJ_AHEAD_MM : 0;
    if (go > 5.0 && move_straight(go, SLOW_SPEED) == MOVE_ABORT_GAMEOVER) return -1;
    for (int attempt = 0; attempt < 2; attempt++) {
        if (gripper_grab() == 0) return 0;
        if (move_straight(25, SLOW_SPEED) == MOVE_ABORT_GAMEOVER) return -1;   /* creep closer, retry */
    }
    return -1;
}

/* Tests 2 / 5: go to a known object, face it and pick it up. */
static int fetch_object(const field_object_t *o)
{
    move_set_front_guard(false);
    pose_t p;
    position_get(&p);
    double d = hypot(o->x - p.x, o->y - p.y);
    double ux = d > 1 ? (o->x - p.x) / d : 0, uy = d > 1 ? (o->y - p.y) / d : 1;
    double stand = HOLD_OBJ_AHEAD_MM + STANDOFF_MM;               /* axle -> object centre at the stand-off point */
    if (d > stand + 20.0) {
        move_result_t r = move_goto(o->x - ux * stand, o->y - uy * stand, DRIVE_MAX_SPEED, false);
        if (r != MOVE_OK) { LOG("main", "fetch: goto stand-off -> %s", move_result_str(r)); return -1; }
        position_get(&p);
        d = hypot(o->x - p.x, o->y - p.y);
    }
    double heading = RAD2DEG(atan2(o->y - p.y, o->x - p.x));
    if (move_turn_to(heading, TURN_MAX_SPEED) != MOVE_OK) return -1;
    return pickup_in_front(d);
}

/* Carry the held object so that it ends up centred on (obj_x, obj_y) with the robot facing north. */
static move_result_t carry_to(double obj_x, double obj_y)
{
    move_result_t r = move_goto(obj_x, obj_y - HOLD_OBJ_AHEAD_MM, DRIVE_MAX_SPEED, false);
    if (r != MOVE_OK) return r;
    return move_turn_to(90.0, TURN_MAX_SPEED);
}

/* The object has been carried to (obj_x, obj_y) facing north. Release, back off, turn right, creep, strike. */
static int release_and_strike(double obj_x, double obj_y, int power)
{
    pose_t p;
    gripper_open();                                              /* release the object */
    sleep_ms(150);

    /* 1. back off so that the striking face (STRIKER_CONTACT_LEFT_MM to the left of the axle line, once
     *    we face east) lines up with the object's near side */
    double axle_y = obj_y - STRIKER_CONTACT_LEFT_MM - OBJ_HALF_MM;
    position_get(&p);
    double back = p.y - axle_y;
    if (back > 3.0) {
        if (move_straight(-back, DRIVE_MAX_SPEED) == MOVE_ABORT_GAMEOVER) return -1;
    } else if (back < -3.0) {
        LOG("main", "strike: robot is %.0f mm too close to the object for the striker reach", -back);
    }

    /* 2. turn right: face east, the left side (striker) now faces the midline */
    if (move_turn_to(0.0, TURN_MAX_SPEED) == MOVE_ABORT_GAMEOVER) return -1;

    /* 3. creep so that the strike plane (STRIKER_PLANE_FORE_MM from the axle, negative = behind it) is on the object */
    double axle_x = obj_x - STRIKER_PLANE_FORE_MM;
    position_get(&p);
    double fwd = axle_x - p.x;
    if (fabs(fwd) > 3.0 && move_straight(fwd, SLOW_SPEED) == MOVE_ABORT_GAMEOVER) return -1;

    /* 4. strike */
    position_get(&p);
    LOG("main", "strike pose x=%.0f y=%.0f th=%.0f, object at (%.0f, %.0f), power %d%%", p.x, p.y, p.theta, obj_x, obj_y, power);
    return launcher_strike(power);
}

/* Test 3 / first object of the game: put the held object in the central target (our side of it). */
static int place_in_center(void)
{
    if (carry_to(CENTER_TARGET_X_MM, PLACE_Y_MM) != MOVE_OK) return -1;
    gripper_open();
    sleep_ms(150);
    move_straight(-150, DRIVE_MAX_SPEED);                         /* back off, claw clear of the object */
    return 0;
}

/* Tests 4 / 5: send the held object north into the opponent's starting area. power <= 0: use the table. */
static int send_north(int power)
{
    if (power <= 0) power = launcher_power_for_distance(SEND_TARGET_Y_MM - SEND_RELEASE_Y_MM);
    if (carry_to(SEND_COLUMN_X_MM, SEND_RELEASE_Y_MM) != MOVE_OK) return -1;
    return release_and_strike(SEND_COLUMN_X_MM, SEND_RELEASE_Y_MM, power);
}

/* Fix the pose against the west fence and the south fence (rear bumper) before the first move. */
static void align_start(void)
{
    if (position_align_wall(WALL_WEST) != 0)  LOG("main", "west align failed, trusting the start pose");
    if (position_align_wall(WALL_SOUTH) != 0) LOG("main", "south align failed, trusting the start pose");
    print_pose("after align");
}

/* Demo game: first object into the central target, every other object sent to the opponent's start area. */
static void strategy_run(void)
{
    print_pose("start");
    align_start();
    bool center_done = false;
    for (int i = 0; i < N_OBJECTS && !game_is_over() && system_running(); i++) {
        if (game_time_left_ms() < CYCLE_MIN_MS) { LOG("main", "not enough time for another object"); break; }
        LOG("main", "object %d (%c) at (%.0f, %.0f), %d s left", i, our_objects[i].kind,
            our_objects[i].x, our_objects[i].y, game_time_left_ms() / 1000);
        if (fetch_object(&our_objects[i]) != 0) { LOG("main", "pick-up failed"); gripper_open(); continue; }
        int rc = center_done ? send_north(0) : place_in_center();
        if (rc == 0 && !center_done) center_done = true;
        move_set_front_guard(true);
        print_pose("cycle done");
    }
}

static void usage(const char *prog)
{
    printf("usage: %s [-t sec] [-n] [-y] <command> [arg]\n"
           "  -t sec   game duration (default %d)\n"
           "  -n       disable midline safety (bench tests only!)\n"
           "  -y       don't wait for ENTER before starting\n"
           "commands:\n"
           "  run              full game (default)\n"
           "  sensors          print sensor values for 5 s\n"
           "  straight <mm>    drive straight (negative = backward)\n"
           "  turn <deg>       turn in place (positive = left / CCW)\n"
           "  square <mm>      drive a square, check odometry drift\n"
           "  wall             align against our back wall\n"
           "  us               ultrasonic position correction\n"
           "  grip             calibrate gripper, grab, release\n"
           "  launch [pct]     home the side striker, strike once (default 100 %%), print peak arm speed\n"
           "  pickup           test 1: pick up the object right in front of the robot\n"
           "  fetch <i>        test 2: drive to our object #i (see OUR_OBJECTS_INIT) and pick it up\n"
           "  place [i]        test 3: pick object #i (default 0) and put it in the central target\n"
           "  send [pct]       test 4: object in front -> pick up, carry north, strike into the opponent area\n"
           "  sendobj <i> [pct] test 5: fetch object #i and send it north\n"
           "  midline          drive toward the midline, safety must stop it\n"
           "  timer            idle until game timer stops everything\n",
           prog, GAME_DURATION_S);
}

int main(int argc, char **argv)
{
    int duration = GAME_DURATION_S;
    bool midline = true, wait_enter = true;
    int opt;
    while ((opt = getopt(argc, argv, "t:nyh")) != -1) {
        switch (opt) {
        case 't': duration = atoi(optarg); break;
        case 'n': midline = false; break;
        case 'y': wait_enter = false; break;
        default: usage(argv[0]); return 1;
        }
    }
    const char *cmd = optind < argc ? argv[optind] : "run";
    double arg  = optind + 1 < argc ? atof(argv[optind + 1]) : 0;
    double arg2 = optind + 2 < argc ? atof(argv[optind + 2]) : 0;

    common_init();
    state_init();
    struct sigaction sa = { .sa_handler = on_signal };
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);

    LOG("main", "backend: %s, command: %s", hal_backend_name(), cmd);
    if (hal_init() != 0) return 1;

    /* 機器人靜止時啟動：陀螺儀校正在 sensors_start 裡 */
    if (sensors_start() != 0) { hal_shutdown(); return 1; }
    position_start(START_X_MM, START_Y_MM, START_THETA_DEG);

    bool need_grip   = !strcmp(cmd, "run") || !strcmp(cmd, "grip") || !strcmp(cmd, "pickup") ||
                       !strcmp(cmd, "fetch") || !strcmp(cmd, "place") || !strcmp(cmd, "send") ||
                       !strcmp(cmd, "sendobj");
    bool need_launch = !strcmp(cmd, "run") || !strcmp(cmd, "launch") || !strcmp(cmd, "send") ||
                       !strcmp(cmd, "sendobj");
    if (need_grip) gripper_init();
    if (need_launch) launcher_init();

    if (wait_enter && !strcmp(cmd, "run")) {
        printf(">>> press ENTER to start the game <<<\n");
        getchar();
    }
    safety_start(midline);
    game_timer_start(duration);

    if (!strcmp(cmd, "run")) {
        strategy_run();
    } else if (!strcmp(cmd, "sensors")) {
        for (int i = 0; i < 10 && system_running(); i++) {
            sensor_snapshot_t s;
            state_get_sensors(&s);
            sensors_print(&s);
            sleep_ms(500);
        }
    } else if (!strcmp(cmd, "straight")) {
        move_result_t r = move_straight(arg ? arg : 500, DRIVE_MAX_SPEED);
        LOG("main", "straight -> %s", move_result_str(r));
    } else if (!strcmp(cmd, "turn")) {
        move_straight(150, DRIVE_MAX_SPEED);  /* 起始位置車尾貼牆，先離開才轉得動 */
        move_result_t r = move_turn(arg ? arg : 90, TURN_MAX_SPEED);
        LOG("main", "turn -> %s", move_result_str(r));
    } else if (!strcmp(cmd, "square")) {
        double side = arg ? arg : 300;
        move_straight(200, DRIVE_MAX_SPEED);  /* 先離開底線，回程才不會撞牆 */
        for (int i = 0; i < 4 && system_running(); i++) {
            move_straight(side, DRIVE_MAX_SPEED);
            move_turn(-90, TURN_MAX_SPEED);   /* 順時針繞，留在我方半場 */
        }
    } else if (!strcmp(cmd, "wall")) {
        move_straight(200, DRIVE_MAX_SPEED);
        move_turn(25, TURN_MAX_SPEED);        /* 故意歪一點，看撞牆能不能把航向校正回來 */
        position_align_wall(WALL_SOUTH);
    } else if (!strcmp(cmd, "us")) {
        move_straight(300, DRIVE_MAX_SPEED);
        move_turn_to(-90, TURN_MAX_SPEED);    /* 面向我方底線 */
        position_us_correct(1.0, NULL);
    } else if (!strcmp(cmd, "grip")) {
        gripper_grab();
        sleep_ms(500);
        gripper_open();
    } else if (!strcmp(cmd, "launch")) {
        launcher_strike(arg > 0 ? (int)arg : 100);
    } else if (!strcmp(cmd, "pickup")) {
        int rc = pickup_in_front(-1);
        LOG("main", "pickup -> %s", rc == 0 ? "OK, holding the object" : "FAILED");
        sleep_ms(2000);
    } else if (!strcmp(cmd, "fetch")) {
        int i = (int)arg;
        if (i < 0 || i >= N_OBJECTS) { LOG("main", "object index 0..%d", N_OBJECTS - 1); }
        else {
            move_straight(150, DRIVE_MAX_SPEED);            /* leave the starting area first */
            int rc = fetch_object(&our_objects[i]);
            LOG("main", "fetch %d -> %s", i, rc == 0 ? "OK, holding the object" : "FAILED");
            sleep_ms(2000);
        }
    } else if (!strcmp(cmd, "place")) {
        int i = (int)arg;
        if (i < 0 || i >= N_OBJECTS) i = 0;
        move_straight(150, DRIVE_MAX_SPEED);
        if (fetch_object(&our_objects[i]) == 0) LOG("main", "place -> %s", place_in_center() == 0 ? "OK" : "FAILED");
        else LOG("main", "place: pick-up failed");
    } else if (!strcmp(cmd, "send")) {
        int rc = pickup_in_front(-1);
        if (rc == 0) rc = send_north((int)arg);
        LOG("main", "send -> %s", rc == 0 ? "OK" : "FAILED");
        sleep_ms(1000);
    } else if (!strcmp(cmd, "sendobj")) {
        int i = (int)arg;
        if (i < 0 || i >= N_OBJECTS) { LOG("main", "object index 0..%d", N_OBJECTS - 1); }
        else {
            move_straight(150, DRIVE_MAX_SPEED);
            int rc = fetch_object(&our_objects[i]);
            if (rc == 0) rc = send_north((int)arg2);
            LOG("main", "sendobj %d -> %s", i, rc == 0 ? "OK" : "FAILED");
            sleep_ms(1000);
        }
    } else if (!strcmp(cmd, "midline")) {
        move_result_t r = move_straight(FIELD_LENGTH_MM, DRIVE_MAX_SPEED);   /* 故意開過頭 */
        LOG("main", "midline test -> %s (violations: %d)", move_result_str(r), safety_violation_count());
        print_pose("stopped");
        sleep_ms(1500);                        /* 讓 safety thread 退完 */
    } else if (!strcmp(cmd, "timer")) {
        drive_set(150, 150);                   /* 一直開，等計時器把它停掉 */
        while (system_running() && !game_is_over()) sleep_ms(100);
    } else {
        usage(argv[0]);
    }
    print_pose("end");

    /* ---- 收尾：順序很重要，先讓所有 thread 看到 shutdown，再 join ---- */
    system_request_shutdown();
    hal_stop_all(STOP_BRAKE);
    game_timer_stop();
    safety_stop();
    position_stop();
    sensors_stop();
    hal_shutdown();
    LOG("main", "bye");
    return 0;
}
