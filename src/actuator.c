#include "actuator.h"
#include "robot_state.h"
#include "common.h"

#include <stdlib.h>

int motor_run_until_stall(motor_id_t m, int speed, unsigned timeout_ms)
{
    if (hal_motor_run_forever(m, speed) != 0) return -1;
    int last = 0;
    hal_motor_get_pos(m, &last);
    uint64_t t0 = now_ms(), moved_t = t0;
    while (system_running() && !game_is_over()) {
        sleep_ms(20);
        int p;
        hal_motor_get_pos(m, &p);
        uint64_t now = now_ms();
        if (abs(p - last) > 2) { last = p; moved_t = now; }
        else if (now - t0 > 200 && now - moved_t > 150) {   /* 150 ms 沒動 → 卡住 */
            hal_motor_stop(m, STOP_BRAKE);
            return 0;
        }
        if (now - t0 > timeout_ms) break;
    }
    hal_motor_stop(m, STOP_BRAKE);
    return -1;
}

int motor_wait_done(motor_id_t m, int target, unsigned timeout_ms)
{
    uint64_t t0 = now_ms(), moved_t = t0;
    int last = 0;
    hal_motor_get_pos(m, &last);
    while (system_running()) {
        int p;
        hal_motor_get_pos(m, &p);
        uint64_t now = now_ms();
        if (abs(p - target) <= 3) return 0;
        if (abs(p - last) > 2) { last = p; moved_t = now; }
        else if (now - t0 > 150 && now - moved_t > 150) return 0;   /* 被擋住，停在中途 */
        if (!hal_motor_is_running(m) && now - t0 > 50) return 0;
        if (now - t0 > timeout_ms) return -1;
        sleep_ms(10);
    }
    return -1;
}
