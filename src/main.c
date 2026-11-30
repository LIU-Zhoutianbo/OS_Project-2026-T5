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
/* 比賽主流程（示範）：階段 3 策略組在這裡改                              */
static void strategy_run(void)
{
    print_pose("start");
    if (position_align_wall(WALL_SOUTH) != 0) LOG("main", "wall align failed, trust start pose");
    print_pose("after align");

    for (int round = 0; round < 3 && !game_is_over() && system_running(); round++) {
        LOG("main", "round %d, %d s left", round + 1, game_time_left_ms() / 1000);
        gripper_open();

        /* 開到球的位置（示範座標，TODO 換成場地上球的實際位置） */
        move_result_t r = move_goto(START_X_MM, 700, DRIVE_MAX_SPEED, false);
        print_pose("at ball");
        if (r == MOVE_ABORT_GAMEOVER) break;

        if (gripper_grab() == 0) {
            move_turn_to(90.0, TURN_MAX_SPEED);       /* 面向對方場地 */
            position_us_correct(0.5, NULL);           /* 順便用超音波修正 y */
            launcher_shoot(100);
        }
        r = move_goto(START_X_MM, 300, DRIVE_MAX_SPEED, true);
        if (r == MOVE_ABORT_GAMEOVER) break;
        print_pose("back");
    }
}

/* ------------------------------------------------------------------ */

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
           "  launch           calibrate launcher, fire once\n"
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
    double arg = optind + 1 < argc ? atof(argv[optind + 1]) : 0;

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

    bool need_grip   = !strcmp(cmd, "run") || !strcmp(cmd, "grip") || !strcmp(cmd, "launch");
    bool need_launch = !strcmp(cmd, "run") || !strcmp(cmd, "launch");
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
        gripper_close();
        launcher_shoot(100);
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
