# OS Robot: Additional Competition Rules and Strategy Analysis

> Additional rules added on 2026-12-07. Coordinates follow `robot-stage2-software-design.md`: the origin is our back-left corner, the field is 1200 × 2000 mm, and the midline is at y = 1000.

## 1. Rules Summary

**Scoring zones (two)**
- The circle on the midline (center zone)
- The opponent's starting area

**Center zone scoring**
- All objects that both teams put in the circle are compared; **the one closest to the center scores 5 points**.
- Every other object inside the circle scores 1 point (regardless of team).

**Opponent starting area scoring**
- The first object we put in scores 5 points; each additional one adds +1 point.
- It is not about who gets there first, only how many: n objects = n + 5 points (1 object = 5 points, 2 = 6 points, 3 = 7 points).

**Interaction rules**
- We may remove objects the opponent has put in **our starting area** and in the **center circle**.
- We may block the opponent robot's movement, but we may not damage it.
- **Midline: the robot's wheels must never cross the midline; the gripper may.**

**Objects**

| Object | Size | Notes |
|---|---|---|
| cube | 5 cm long × 5 cm wide × 4 cm high | Diagonal about 7.1 cm |
| cylinder | 5 cm diameter × 5 cm high | 1:1 height-to-width ratio, tips over easily when hit |

- Each team has 5 objects.
- The two teams' objects are different colors: one team red, one team black (our color is still to be confirmed).

## 2. Opportunities from "the Gripper May Cross the Midline"

Because only the wheels are restricted, the front of the robot and the gripper can reach past the midline. So **we can use the gripper to "place" an object directly at the center of the center circle**, instead of hitting it there.

- Front edge of the wheels = axle y + wheel radius (28 mm), so the axle can go at most to about y ≈ 1000 − 28 − safety margin.
- The gripper center is `GRAB_REACH_MM` in front of the axle. As long as this distance is long enough, an object can be placed at y = 1000 or even further.
- The same method can be used to grab or push away opponent objects in the center circle.

**Strategy version 1 (proposed by the user)**: fixed launch position A(600, 870), hitting point B(750, 870); hit 4 objects into the opponent's starting area and 1 into the center, at maximum power.
**Evaluation points**:
- Objects 2–4 in the opponent's area only add 3 more points, while the center circle offers a chance to take 5 points every time. Suggest changing to "place into the center, hit into the opponent's area", and keep 1 object in reserve.
- Hitting point B must be calculated from the target direction; it cannot be fixed.
- Power should be adjusted by distance. Hitting the wall with maximum power only works if the opponent's starting area is against a wall.

## 3. Impact on the Mechanism

**Gripper**
- Opening width at least about 18 cm: a cube may come in at an angle.
- Closing the gripper does not necessarily straighten the cube. The golf arm should be made wider.

**Golf swing arm**
- The contact point should be low, about 1–1.5 cm above the ground, below the center of gravity of both objects (cube 2 cm, cylinder 2.5 cm), so the object slides away instead of tipping over.
- The club face should be flat, at least 7 cm wide, with its bottom about 3–5 mm above the ground.
- Hitting the center circle and hitting the opponent's area need very different power. Suggest making a "distance → motor speed" table, measured separately for the cube and the cylinder.

**Sensors (suggested changes)**

| Port | Current | Suggestion |
|---|---|---|
| In 1 | Ultrasonic (facing forward) | Unchanged, but mount it low so the sound reaches 4 cm high objects; also use it for searching for objects |
| In 3 | Color (facing down, midline) | Unchanged |
| In 4 | Touch (on the tail, **currently unused**) | - |

## 4. Object Search (Replacing Fixed Coordinates)

**Limitations**
- The ultrasonic beam is wide and its angular resolution is poor. The bearing can only be estimated from "the middle of a run of readings", so a second close-range scan is important.
- The opponent robot will also be detected. Width can be used to tell them apart: an object is only 5 cm wide, while a robot is much wider.

**Program structure**: add `search.c`. During a scan, movement turns the robot slowly, and search reads the sensors thread's snapshot (gyro + ultrasonic in the same record, with consistent timing) instead of reading the hardware directly, which follows the original "single writer" design.
