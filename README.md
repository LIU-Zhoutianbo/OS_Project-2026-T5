# OS Robot "Curling" — Group 5 (EURECOM OS, Fall 2026)

EV3 + ev3dev + [ev3dev-c](https://github.com/in4lio/ev3dev-c), written in C with POSIX threads.
The robot pushes game objects (cube 5×5×4.8 cm, cylinder Ø5×4.9 cm) with its front claw to the middle of the
field and then **strikes them with a side-mounted arm so that they slide like a hockey puck** into the
opponent's starting area. All tunable values are in `include/config.h`.

> **AI assistance:** parts of the code (field/striker update, strategy helpers, fence-aware turning, simulator
> changes, this README) were written with the help of Claude (Anthropic), then reviewed and tested by the team.
> Hardware behaviour is only confirmed for what is listed under "Status" below.

## 1. Hardware

| Port | Device | Purpose |
|---|---|---|
| Out A | Medium motor | Front claw (positive rotation = close) |
| Out B / C | Large motor ×2 | Left / right wheel (differential drive, rear caster ball) |
| Out D | Motor | **Striker arm on the robot's LEFT side** (see below) |
| In 1 | Ultrasonic | Facing forward: wall distance, object distance, front stop guard |
| In 2 | Gyro | Mounted flat near the centre of the chassis |
| In 3 | Colour sensor | Facing down at the front, detects the midline |
| In 4 | Touch sensor | **Rear bumper**, detects the back touching a fence while reversing |

Striker geometry (top view, measured by the team): arm 9 cm; pivot 8.5 cm left of the EV3 left edge; strike
plane 8 cm behind the EV3 front edge; claw tip 14.5 cm ahead of the EV3 front edge; strike height 2.5 cm.
A mechanical stop holds the arm 30° above horizontal (= home / zero), and it sweeps 90° horizontally.
Values that are only estimates are marked `MEASURE` in `config.h`.

Software: wheel diameter 56 mm; wheels' axle midpoint is the robot position.

## 2. Field and coordinates

Field 2.0 m × 1.2 m, midline at y = 1000 mm, central target Ø30 cm, starting areas 30×30 cm touching the
long fence (field drawing of the course). We start in the **starting area for Robot 1**.

- Origin: lower-left corner of the field, x to the right (0..1200), y toward the opponent (0..2000).
- θ is counter-clockwise positive; 0° = +x, 90° = facing the midline.
- Start pose: `START_X_MM`, `START_Y_MM`, θ = 90° (computed from the starting-area macros).
- **No object coordinates are stored in the robot code.** Objects are found with the ultrasonic sensor
  while driving (section 4). The drawing positions (`OUR_OBJECTS_INIT_XY`) are used by the simulator only.
- **Open point:** the drawing says 40 cm in the text but the arrow shows 35 cm from the short fence to the
  opponent's starting area; `START_AREA_Y_MIN_MM` is currently 350 mm. Re-measure on the real field.

## 3. Thread architecture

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

- **Single writer**: only the sensors thread reads the hardware; others read the snapshot.
- **Producer / consumer**: the position thread blocks on `pthread_cond_timedwait`.
- **Motor arbitration**: safety sets an atomic flag, then takes `drive_lock`; `drive_set()` re-checks the flag
  after acquiring the lock, so movement cannot turn the motors back on after safety stopped them.
- **Periodic threads** use `clock_nanosleep(TIMER_ABSTIME)`; `SCHED_FIFO` priorities with fallback.
- **Double-safe shutdown**: atomic `game_over` flag plus the HAL rejecting all run commands.
- The 180 s timer starts after ENTER in `run`, not at program start.
- Earlier versions of the test scenarios were run under ThreadSanitizer with 0 reported races; re-run after
  the striker/strategy changes if time allows.

## 4. Key behaviours

**Midline safety.** A wheel over the midline is a penalty. The guard is deliberately conservative: it uses the
whole robot outline (`ROBOT_OUTLINE_INIT`, a T shape because of the left striker), not only the wheels. The
colour sensor acts as a second line of defence.

**Real-time object detection (`objects.c`).** The robot turns in place (up to 360°, only in the direction in
which the T-shaped outline stays clear of the fences) and compares every ultrasonic reading with the distance
the fence alone would give from the current pose. A reading clearly shorter (`SCAN_MIN_GAP_MM`) means an
object. Echoes close together are grouped, and the object centre is computed from the robot pose, the
bearing and the range. Strategy (`main.c`, `fetch_nearest`): scan → drive to 375 mm in front of the nearest
object → scan again narrowly and close (the object may have been pushed, the first estimate is rough) →
pick it up. If nothing is visible, it drives to the next scan post and looks again. Objects already
delivered or parked in the centre are put on an ignore list. Limits: the sonar cannot tell a cube from a
cylinder, a far object behind a near one is hidden (the beam is a cone of ±12°, so the nearest object is
found first and the others after it is gone), reliable range about 75 cm, two objects closer than 9 cm merge.
`SCAN_DUMP=/tmp/scan.csv ./robot scan` writes every reading to a file for tuning.

**Blocked / boundary awareness.** `move_straight_escape()` (used by `move_goto` and the carry/back-off
moves): if the robot cannot make progress (fence, object or opponent in the way) it keeps pushing gently for
`BLOCK_ESCAPE_MS` (5 s), then decides whether it is a fence or an obstacle, backs off `ESCAPE_BACKOFF_MM` in
the opposite direction and returns `MOVE_BLOCKED` so that the strategy can plan something else (a blocked
object is ignored). Reversing is also stopped immediately by the rear bumper, driving forward by the
ultrasonic front guard.

**Front / rear protection.** Driving forward stops when the ultrasonic reads below `FRONT_STOP_MM`
(disable with `move_set_front_guard(false)` when approaching an object on purpose). Reversing stops on the
rear touch bumper.

**Fence-aware turning.** The robot sticks out ~20 cm on the left, so turning in place near a fence could swing
a corner through it. `move_turn_to()` / `move_goto()` simulate the swept outline and take the other way round
(e.g. 252° instead of −108°) if the short way would hit a fence.

**Striker (`launcher.c`).**
- Open-loop `RUN_DIRECT` duty (fastest acceleration) instead of a speed-regulated move; it brakes
  `LAUNCH_BRAKE_LEAD_DEG` before the end of the sweep.
- Slow return and HOLD at home (gravity pulls the arm away from the 30° block).
- Gentle low-duty homing with a travel limit, so a wrong `LAUNCHER_DIR` does not smash the arm.
- Logs the peak arm speed and the tip speed of every strike.
- `LAUNCH_CAL_INIT` maps power → slide distance (placeholder formula until measured).

**"Send" strategy (`main.c`).** (The object is first found with the sonar, see above.) Push the object with the claw to the column `SEND_COLUMN_X_MM` at y ≈ 850 mm,
release, reverse until the strike plane is behind the object, turn to 0° (right turn), creep forward so the
strike plane is on the object (axle x = object x + 65 mm), and strike north. The target is the centre of the
opponent's starting area (aim y ≈ 1475–1500 mm, inside both the 35 cm and 40 cm interpretations).

## 5. Files and task split (4 people)

| Person | Files |
|---|---|
| A | `movement.c`: straight, turn in place, goto, fence-aware turning, motor arbitration |
| B | `sensors.c`, `position.c`: sensor thread, gyro bias, odometry + gyro fusion, wall alignment |
| C | `gripper.c`, `launcher.c`: claw and side striker |
| D | `safety.c` (midline thread, timer), `main.c` (commands, strategy), `hal_*.c` |

Shared: `config.h`, `outline.h` (robot outline), `objects.c/.h` (sonar object detection), `common.c`, `robot_state.c`.
`hal_ev3.c` is the real hardware backend, `hal_sim.c` the laptop simulator. The Makefile lists the sources
explicitly: `src/objects.c` must be in `SRC`.

## 6. Build and run

**Cross-compile on a Mac (Apple silicon) and run on the EV3** with `build.sh` (Docker image `ev3cc`,
ev3dev-c as a submodule):

```bash
export EV3_HOST=169.254.49.247        # robot IP over USB (or its Wi-Fi IP)
./build.sh sensors                    # check that every sensor is detected
./build.sh launch 20                  # striker test, robot LIFTED, low power first
./build.sh run                        # full game flow
```

`build.sh` builds in Docker, copies `robot` to the brick with `scp`, then runs it over `ssh -t`.
Robot password: `maker`. Wi-Fi: eduroam / Uranus do not work; use the hotspot or USB.

**Simulator on a laptop** (tests the threads and control logic without the robot):

```bash
make SIM=1
./robot_sim -n straight 800     # -n: disable midline guard, bench tests only
./robot_sim -n turn 90
./robot_sim -n square 400       # odometry drift
./robot_sim -n wall             # wall alignment with the rear bumper
./robot_sim -n us               # ultrasonic correction
./robot_sim grip
./robot_sim launch 100          # striker; prints the peak arm speed
./robot_sim midline             # drives at the midline on purpose; safety must stop it
./robot_sim -t 5 timer          # the timer must stop all motors after 5 s
./robot_sim -n scan             # turn in place, list the objects the sonar sees
./robot_sim -n -- escape -1500  # reverse into the fence: after 5 s it backs off the other way
./robot_sim -y fetch            # find the nearest object, drive to it, pick it up
./robot_sim -y sendobj          # ... and send it north (table power; or: sendobj 80)
./robot_sim -y -t 40 run        # full game flow (demo strategy)
```

Commands: `sensors straight turn square wall us grip launch [pct] scan escape <mm> pickup fetch place
send [pct] sendobj [pct] midline timer run`. In the simulator the objects are placed with a deliberate error
(30-40 mm) relative to the drawing, so the robot has to find them. In the simulator the right wheel is 1.5 % larger than the left and the
gyro drifts on purpose; `send` needs an object in the claw and reports "nothing close in front" otherwise.

## 6b. Running the whole game automatically

`./build.sh run` (or `./robot run` on the brick) is fully autonomous: it aligns against the fences, then repeats
*find the nearest object with the sonar → first one into the centre, the others hit towards the opponent's
start area → next*, and when less than `CYCLE_MIN_MS` (40 s) is left it **drives back to the start pose** and
stops. The midline guard stays on the whole time. Starting without a keyboard:

```bash
./robot -d 10 run      # 10 s countdown, then it plays alone (hands off the robot)
```
If `run` is started without a terminal (for example from the brick's file browser) it uses a 10 s countdown
automatically. `home` drives back to the start pose at any time. Put the robot in its starting area, facing the
midline, rear against the fence, **before** the countdown ends: the gyro is calibrated at the start and must be still.

## 7. Tuning order on the real robot

1. `./build.sh sensors`: check every `*_DIR`. Tacho counts must increase when the wheels roll forward and the
   gyro must increase when turning left.
2. `straight 1000`: measure with a tape measure and correct `WHEEL_DIAMETER_MM`.
3. Unplug the gyro, run `turn 360` and correct `AXLE_TRACK_MM`.
4. Tune `HEADING_KP/KD` and `TURN_KP`.
5. `scan` with one object in front of the robot, then with several: compare the printed x/y with a tape
   measure. Tune `SCAN_MIN_GAP_MM`, `SCAN_MAX_RANGE_MM`, `US_CONE_HALF_DEG`, `US_OFFSET_MM` (use `SCAN_DUMP`).
   Check that the open claw does not sit inside the sonar beam. `escape -500` against a fence: it must back
   off after 5 s.
6. Measure and update the `MEASURE` values: `ROBOT_BACK_MM`, `ROBOT_LEFT_MM`, `EV3_FRONT_AHEAD_OF_AXLE_MM`,
   `HOLD_OBJ_AHEAD_MM`, `STRIKER_CONTACT_LEFT_MM`, `STRIKER_PLANE_FORE_MM`, sensor offsets, real object
   positions, `START_AREA_Y_MIN_MM`. The whole robot (with the striker) must fit in 30×30 cm at the start.
7. Striker, **robot lifted first**: `launch 20` (direction? travel? returns home?). If the arm turns the wrong
   way, flip `LAUNCHER_DIR`. Tune `LAUNCH_BRAKE_LEAD_DEG` so the arm does not slam, then `launch 100`.
8. Put the robot on the floor, strike with several powers, measure the slide distance and fill `LAUNCH_CAL_INIT`.
9. `midline`: check the stopping distance and the colour value of the midline on the real field.

## 8. Notes

- All `move_*` functions block; `MOVE_ABORT_SAFETY` means safety took over and the strategy must decide.
- For consecutive turns use `move_turn_to()` with absolute angles so the ±1° error does not accumulate.
- At the start the robot's back is close to the fence line; drive forward before turning in place. Because
  of the striker wing, the turning clearance near the left fence is larger than before.
- Objects on the opponent's half cannot be reached (midline rule). Starting areas are the opponent's targets.
- Round length 180 s. Competition #1 is on 14 Dec 2026; final on 11 Jan 2027.

## Status

- Tested: compiles for both backends; the simulator runs `scan`, `escape`, `fetch`, `place`, `sendobj` and a
  full 150 s `run` (objects found without stored coordinates).
- Not yet tested on hardware: sonar object detection, 5 s blocked-escape, striker direction/limits,
  slide-distance calibration, fence-aware turns.
