#!/bin/bash
# grip_jog.sh — turn the gripper bit by bit with the keyboard: measure how many degrees "fully open" and "grab position" are, or move the claws back to the rest position
#
# Run it directly on the EV3, no compiling needed. Don't run it at the same time as ./robot.
#
# Before starting: close the claws "gently" by hand all the way (fully closed), that position = 0°. Don't force them closed with the motor, it bends the mechanism.
#
# Two uses:
#   Measure angles: move to fully open and press o, move to just holding the object and press c, press q → prints GRIP_OPEN_POS / GRIP_CLOSE_POS
#   Move back to the rest position (after the game time ran out or the program crashed): press r → turns to REST (= GRIP_CLOSE_POS in config.h), press q
#
# Keys (no need to press ENTER):
#   d / a     motor forward / backward one step
#   D / A     forward / backward five steps (capital letters, press Shift)
#   1 2 3 4   one step = 10° / 30° / 90° / 300°
#   f         release the motor, so it can be turned by hand (the position is still recorded)
#   o         record: this is "fully open"
#   c         record: this is the "grab position" (just holding the object, not fully closed)
#   r         turn to the rest position REST
#   q         quit (if c was recorded, turn back there, otherwise stay where it is)

PORT="outA"        # which Output the gripper motor is plugged into
SPEED=400          # turning speed (count/s; for the medium motor 1 count = 1°)
STEP=30            # step size at the start
REST=2520          # 2026-12-19: 'r' goes to the START pose = GRIP_START_POS (= GRIP_OPEN_POS by default) in config.h; the old rule was 690 (GRIP_CLOSE_POS). Keep in sync with config.h

M="${MOTOR_DIR:-}"
if [ -z "$M" ]; then
    for d in /sys/class/tacho-motor/motor*; do
        [ -e "$d/address" ] || continue
        read -r a < "$d/address"
        if [[ "$a" == *"$PORT" ]]; then M="$d"; break; fi
    done
fi
[ -n "$M" ] || { echo "No motor found on $PORT, check that the cable is plugged in"; exit 1; }

w() { echo "$2" > "$M/$1"; }
pos() { local p; read -r p < "$M/position"; echo "$p"; }

trap 'w command reset; echo; echo "Stopped, motor released"; exit 130' INT TERM

# turn to absolute position $1, HOLD when it gets there; wait at most 5 seconds
goto() {
    local st i
    w speed_sp "$SPEED"
    w stop_action hold
    w position_sp "$1"
    w command run-to-abs-pos
    for (( i = 0; i < 50; i++ )); do
        sleep 0.1
        read -r st < "$M/state"
        [[ "$st" != *running* ]] && return 0
    done
    w stop_action coast; w command stop
    echo "  (not there after 5 seconds, stopping for now: it may be blocked)"
}

w command reset                     # reset the position: 0 = the current position (should be fully closed)
OPEN=""; CLOSE=""
echo "Motor: $M ($PORT). The current position (should be fully closed) is taken as 0°."
echo "Keys: d/a one step, D/A five steps, 1-4 change step size, f release, o record fully open, c record grab position, r back to rest position (${REST}°), q quit"
echo "Position 0°   step ${STEP}°"

while :; do
    read -rsn1 k
    case "$k" in
        d) goto $(( $(pos) + STEP )) ;;
        a) goto $(( $(pos) - STEP )) ;;
        D) goto $(( $(pos) + STEP * 5 )) ;;
        A) goto $(( $(pos) - STEP * 5 )) ;;
        1) STEP=10 ;;
        2) STEP=30 ;;
        3) STEP=90 ;;
        4) STEP=300 ;;
        f) w stop_action coast; w command stop; echo "  Motor released, it can be turned by hand" ;;
        o) OPEN=$(pos);  echo "  ★ Recorded fully open: $OPEN°" ;;
        c) CLOSE=$(pos); echo "  ★ Recorded grab position: $CLOSE°" ;;
        r) goto "$REST"; echo "  Turned to the rest position ${REST}°, you can press q to quit" ;;
        q) break ;;
        *) continue ;;
    esac
    echo "Position $(pos)°   step ${STEP}°"
done

if [ -z "$OPEN" ] || [ -z "$CLOSE" ]; then
    w stop_action coast; w command stop
    echo "Done (o and c were not both recorded, so the config values are not printed). The claws are at $(pos)°."
    exit 0
fi
echo "========================================"
echo "Fully open: $OPEN°   grab position: $CLOSE° (both counted from fully closed = 0)"
echo
echo "Write into include/config.h:"
echo "  #define GRIP_OPEN_POS   $OPEN"
echo "  #define GRIP_CLOSE_POS  $CLOSE"
echo "(also change REST in this script to $CLOSE)"
echo "========================================"
echo "Turning the claws to the grab position (${CLOSE}°) = rest position, so the next ./robot run is correct..."
goto "$CLOSE"
w stop_action coast; w command stop
echo "Done (motor released)"