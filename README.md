# OS Robot: Stage 2 Software Base Modules

## 1. Default Hardware Configuration (all parameters are in `include/config.h`)

| Port | Device | Purpose |
|---|---|---|
| Out A | Medium motor | Gripper (positive rotation = close) |
| Out B / C | Large motor ×2 | Left / right wheel (differential drive, rear caster ball) |
| Out D | Large motor | Launcher arm (catapult, positive rotation = swing out) |
| In 1 | Ultrasonic | Facing forward, measures wall distance for position correction |
| In 2 | Gyro | Mounted flat near the center of the chassis |
| In 3 | Color sensor | Facing down at the front, detects the midline |
| In 4 | Touch sensor | Inside the gripper, detects whether a ball is held |

Software environment: EV3 + ev3dev + [ev3dev-c](https://github.com/in4lio/ev3dev-c), wheel diameter 56 mm.

**Coordinate system**: the origin is our back-left corner, x runs along the baseline to the right, and y points toward the midline. θ is counter-clockwise positive; 90° means the robot faces the midline.

> Once the mechanics are built, measure and update the values marked TODO in `config.h`: field dimensions, `AXLE_TRACK_MM`, `ROBOT_FRONT/BACK_MM`, sensor positions, and each motor's `*_DIR`.

## 2. Thread Architecture

```
            ┌────────────┐ 100Hz  snapshot (mutex)  ┌────────────┐
  HW   ───► │  sensors   │ ───────────────────────► │  position  │ ← cond_wait for new data
            └────────────┘    cond_broadcast        └─────┬──────┘
                                                          │ pose (mutex)
            ┌────────────┐                                 ▼
            │  midline   │ ◄──── pose + color ─────  ┌────────────┐
            │ (prio 60)  │ ── drive_override ──────► │main/strategy│ move_* / gripper / launcher
            └────────────┘                           └────────────┘
            ┌────────────┐   cond_timedwait 180 s
            │ gametimer  │ ── game_over (atomic) ──► all modules + HAL reject motor commands
            └────────────┘
```

Design points relevant to the OS course:

- **Single writer**: only the sensors thread reads the hardware; other threads read the snapshot, so no two threads access sysfs at the same time.
- **Producer / consumer**: the position thread blocks on `pthread_cond_timedwait` waiting for new data instead of busy-waiting.
- **Motor arbitration**: safety sets an atomic flag first, then takes `drive_lock`. `drive_set()` re-checks the flag after acquiring the lock, so there is no race where "safety just stopped the motors and movement turns them back on".
- **Periodic threads**: use `clock_nanosleep(TIMER_ABSTIME)`, so the period does not accumulate drift.
- **Real-time scheduling**: tries to set `SCHED_FIFO` priorities (safety > timer > sensors > position). Without root permission it falls back to the default scheduler.
- **Double-safe shutdown**: when time is up, the atomic `game_over` flag takes effect, and the HAL also directly rejects all run commands.
- All test scenarios were run under **ThreadSanitizer** with 0 data races reported.

## 3. Files and Suggested Task Split (4 people)

| Person | Files |
|---|---|
| A | `movement.c`: drive straight, turn in place, goto, motor arbitration |
| B | `sensors.c`, `position.c`: sensor thread, odometry + gyro fusion, wall / ultrasonic correction |
| C | `gripper.c`, `launcher.c`, `actuator.c` |
| D | `safety.c` (midline thread, 3-minute timer), `main.c`, `hal_*.c` |

Shared: `config.h`, `common.c`, `robot_state.c`.

## 4. Build and Test

```bash
# Simulator on a laptop (tests threads and control logic without the robot)
make SIM=1
./robot_sim -n straight 800     # -n: disable midline guard, bench tests only
./robot_sim -n turn 90
./robot_sim -n square 400       # check odometry drift
./robot_sim -n wall             # wall alignment
./robot_sim -n us               # ultrasonic correction
./robot_sim grip | launch
./robot_sim midline             # drive at the midline on purpose; safety must stop it
./robot_sim -t 5 timer          # the timer must stop all motors after 5 s
./robot_sim -y -t 40 run        # full game flow (demo strategy)
./robot_sim -y search           # ultrasonic search: find one object, approach, grab
SEARCH_DUMP=1 ./robot_sim -y search   # also print every reading (angle, distance, expected wall, OBJ)

# Real EV3 (on the brick; ev3dev-c and os_robot in the same parent folder)
git clone https://github.com/in4lio/ev3dev-c   # already ships the EV3 library, no need to build it
cd os_robot && make
./robot sensors                                 # first check that every sensor is detected
```

In the simulator the right wheel is deliberately 1.5% larger than the left, and the gyro drifts. Driving 800 mm straight still keeps the heading within ±0.5°, and the estimated position is within 3 mm of the true position.

## 5. Tuning Order on the Real Robot

1. `./robot sensors`: check that `*_DIR` is correct. Tacho counts must increase when the wheels roll forward, and the gyro reading must increase when turning left.
2. `straight 1000`: measure the actual distance with a tape measure and correct `WHEEL_DIAMETER_MM`.
3. Unplug the gyro and run `turn 360` to correct `AXLE_TRACK_MM`. This value determines the fallback accuracy without the gyro.
4. Tune `HEADING_KP/KD` (lower them if the robot wobbles while driving straight) and `TURN_KP`.
5. `midline`: on the real field, check the stopping distance and the color number the sensor reads for the midline.

## 6. Notes for Stage 3

- All `move_*` functions are blocking. When one returns `MOVE_ABORT_SAFETY`, the strategy must decide what to do next.
- For consecutive turns, use `move_turn_to()` with absolute angles instead of chaining `move_turn()`, otherwise the ±1° error of each turn accumulates.
- At the start position the robot's back touches the wall; drive forward at least 50 mm before turning in place, or the rear corners will hit the wall.
- The ball coordinates in `strategy_run()` are only examples; replace them with the real positions on the field.

## 7. Added by Zhoutianbo (2026-12-19): Test #4 / #5 commands and front-first search

Only `src/main.c` was changed (no changes to `search.c`, `movement.c`, `config.h`).

| Test | Command | What it does |
|---|---|---|
| #1 | `front` | grab an object placed right in front of the claws |
| #2 | `search` | find an object from the start position and grab it |
| #3 | `center` / `frontcenter` | put an object on the centre target |
| #4 | `test4` | object placed in front of the robot → grab it → drop it at the start position → strike it into the opponent's start area (the robot must be placed on the start pose, no wall alignment) |
| #5 | `test5` | start alignment → search → grab → drop → strike (does **not** put the first object on the centre target, unlike `run`); gives up after 3 failed attempts |

**Front-first search** (`find_object()` in `main.c`, used by `run`, `place`, `center`, `test5`). At one spot the robot turns in place and
scans the sectors in this order and stops at the first sector that contains an object (it returns the nearest one):
front −45°…+45° → left +45°…+135° → right −45°…−135° → rear −135°…−225°. "Front" is the start heading
(`FTH(START_THETA_DEG)`), not the current heading. A sector is only scanned as far as the whole body (claws included) stays
clear of the fences and the stop line. If nothing is seen from one spot, the robot drives to the next observation point
(`SEARCH_P1_POINTS` first, then a serpentine grid) and scans again. `USE_FRONT_FIRST` = 0 in `main.c` switches back to the
360° scan of `search_find()`. The false ultrasonic reading 326 mm (`SEARCH_US_GHOST_*`) is ignored.

`STRIKE_TRIM_MM` (top of `main.c`, or the environment variable `STRIKE_TRIM` when running the simulator): moves the strike spot
forward (+) or backward (−) by a few mm. Measure the range in which the club still hits the object and set the middle of it.

## 8. Task split

| Person | Files |
|---|---|
| Tsai ling | `movement.c`, `search.c` |
| Jiahong | `sensors.c`, `position.c` |
| Mayavan | `gripper.c`, `launcher.c` |
| Zhoutianbo | `safety.c`, `main.c`, `hal_*.c` |

## 9. Added on 2026-12-19 (Zhoutianbo branch only)

Professor's remark on competition #1: "the robot is a bit too fast, increase reliability".

| Change | Where | Details |
|---|---|---|
| Slower turns while holding an object | `config.h`, `movement.c` | new `TURN_HOLD_MAX_SPEED` = 220 (normal `TURN_MAX_SPEED` stays 350); `move_turn()` uses it whenever the claws are closed (`gripper_is_closed()`: carrying an object, or at the rest position). Driving speeds and accelerations are unchanged. **Estimate**, tune on the real robot |
| Blocked > 5 s → back off the other way | `movement.c`: `move_straight_escape()`, used by `move_goto()` | pushes again after each stall; if blocked for `BLOCK_ESCAPE_MS` (5 s) without progress, drives `ESCAPE_BACKOFF_MM` (150 mm) the other way and returns `MOVE_BLOCKED`. Test: `./robot -y -- escape -1500` against a fence |
| Go home at the end | `main.c`: `return_home()` | `run` stops taking new objects when less than `RETURN_RESERVE_MS` (30 s) is left, then drives back into the start area (`HOME_X_MM`, `START_Y_MM`) and turns to the start heading. Command: `home` |
| Start without a keyboard | `main.c`: `-d sec` | counts down `sec` seconds, then starts; started from the brick menu (no terminal) it counts down 10 s by itself |
| Claws start OPEN | `config.h`, `gripper.c` | `GRIP_START_OPEN 1`: at the start position the claws are open (needed to stay inside the square start area). `gripper_init()` takes the open angle as the start angle, `gripper_park()` returns to open at the end. Set it to 0 for the old "closed at start" rule |
| Ultrasonic feedback in `search_approach` | `config.h`, `search.c` | stops `SEARCH_FEEDBACK_MM` (90) before the grab point, reads the sensor, drives the rest from the reading; reading ≈ expected (±60) → corrects the last drive; reading much further (+120) → `MOVE_ERROR` (object not ahead, no grabbing air); ghost/no reading → odometry as before |
