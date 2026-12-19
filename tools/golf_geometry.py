#!/usr/bin/env python3
"""
golf_geometry.py — geometry calculation for the side golf club (blocker + pin + rubber band)

Coordinates (unit cm): side view, seen from the robot's left side, with the front pointing right.
  Origin T = the floor right below the lowest point of the club head when the club is vertical; x forward (front direction), y up.
  Pivot P = (0, pivot height), the pin is --pin right below P, motor shaft centre M = (--motor X Y).
  Seen from this side the blocker turns "clockwise" (it can't push forward, it can push backward).

Usage (in the project folder):
  python3 tools/golf_geometry.py                       # defaults = the 2026-12-11 design
  python3 tools/golf_geometry.py --pivot-h 13 --club 12 --pin 8 --blocker 5 --motor -2.5 6.5
  python3 tools/golf_geometry.py --search              # keep the other sizes fixed, find where the motor shaft can go
  python3 tools/golf_geometry.py --search --pull 60 80 # want the club pulled back 60~80 degrees

Output:
  - whether it catches, how many degrees back the club is pulled when released, how many degrees the motor turns for that
  - maximum lever ratio dθ/dφ: motor torque ≈ rubber band torque on the pivot × this (EV3 large motor about 20 N·cm continuous)
  - how far the blocker's circle is from the pivot axle and from the floor
  - estimated LAUNCH_RELEASE_DEG (counted from the calibration point). After putting it in config.h, always measure it again with ./robot launchcal
"""
import argparse
import math


def evaluate(H, L, a, mx, my, r, beam_w=0.8, pin_d=0.48, step_deg=0.1):
    """returns a dict; when ok=False, reason explains why"""
    out = {"ok": False}
    P = (0.0, H)
    S = (0.0, H - a)
    rho = math.hypot(S[0] - mx, S[1] - my)
    out["tip_height"] = H - L
    out["pivot_clear"] = math.hypot(P[0] - mx, P[1] - my) - r
    out["ground_clear"] = my - r
    out["catch_margin"] = r - rho
    if a >= L:
        out["reason"] = "the pin is longer than the club"
        return out
    if rho >= r:
        out["reason"] = "can't catch: the pin's rest position S is outside the blocker's circle (blocker too short, or motor too far from the pin)"
        return out
    phiS = math.atan2(S[1] - my, S[0] - mx)

    out["push_back"] = -math.sin(phiS)   # 1 = pushes fully backward; 0 = only pushes up/down; < 0 = pushes forward (wrong)
    if out["push_back"] < 0.2:
        out["reason"] = "almost no backward push at S (put the motor behind the pin, a bit above/below, so the blocker sweeps the pin from front to back)"
        return out
    prev = phiS
    th = 0.0
    d = math.radians(step_deg)
    max_ratio = 0.0
    while True:
        th += d
        if th > math.radians(150):
            out["reason"] = "the pin never leaves the blocker's circle: blocker too long, the club is lowered slowly all the way instead of springing"
            return out
        q = (-a * math.sin(th), H - a * math.cos(th))
        if math.hypot(q[0] - mx, q[1] - my) > r:
            break
        phi = math.atan2(q[1] - my, q[0] - mx)
        dp = (prev - phi + math.pi) % (2 * math.pi) - math.pi     # clockwise positive
        if dp <= 1e-6:
            out["reason"] = ("jammed: before releasing, the blocker becomes parallel to the pin's path (when pulled to %.0f°), the motor can't push"
                             % math.degrees(th))
            return out
        max_ratio = max(max_ratio, d / dp)
        prev = phi
    push = math.degrees((phiS - prev) % (2 * math.pi))
    e = (beam_w + pin_d) / 2.0
    eps_s = math.degrees(math.asin(min(1.0, e / rho)))
    eps_r = math.degrees(math.asin(min(1.0, e / r)))
    out.update(ok=True, pull=math.degrees(th), push=push, max_ratio=max_ratio,
               release_deg=round(360 + push - eps_s - eps_r), contact_from_cal=round(360 - 2 * eps_s))
    return out


def report(args, res):
    H, L, a = args.pivot_h, args.club, args.pin
    print("Design: pivot height %.1f, club length %.1f (club head %.1f above the floor), pin %.1f below the pivot, blocker length %.1f, motor shaft centre (%.1f, %.1f) cm"
          % (H, L, H - L, a, args.blocker, args.motor[0], args.motor[1]))
    if not res["ok"]:
        print("Not possible: " + res["reason"])
        return
    print("  club pulled back when released   %5.1f°" % res["pull"])
    print("  motor turn during the push       %5.1f° (%.0f° turning freely)" % (res["push"], 360 - res["push"]))
    print("  maximum lever ratio dθ/dφ        %5.2f   motor torque ≈ rubber band torque × this" % res["max_ratio"])
    print("  margin of S inside blocker circle %5.2f cm (recommended ≥ 0.5)" % res["catch_margin"])
    print("  blocker circle to pivot axle     %5.2f cm (recommended ≥ 1)" % res["pivot_clear"])
    print("  blocker circle to floor          %5.2f cm (recommended ≥ 0.5)" % res["ground_clear"])
    print("  backward push ratio at S         %5.2f (1 is best)" % res["push_back"])
    print("  calibration point → start of push  about %d°" % res["contact_from_cal"])
    print("  #define LAUNCH_RELEASE_DEG  %d   ← estimate, measure it with ./robot launchcal after building" % res["release_deg"])
    warn = []
    if res["catch_margin"] < 0.5: warn.append("S is too close to the edge of the blocker circle, it may not catch")
    if res["pivot_clear"] < 1.0: warn.append("the blocker may hit the pivot axle")
    if res["ground_clear"] < 0.5: warn.append("the blocker may scrape the floor")
    if res["max_ratio"] > 1.5: warn.append("lever ratio is high, the motor may not manage to pull when the rubber band is tight")
    for w in warn:
        print("  Note: " + w)


def search(args):
    H, L, a, r = args.pivot_h, args.club, args.pin, args.blocker
    lo, hi = args.pull
    found = []
    y_min = r + 0.5
    x = -10.0
    while x <= 6.0 + 1e-9:
        y = y_min
        while y <= H + 1e-9:
            res = evaluate(H, L, a, x, y, r, args.beam_w, args.pin_d, step_deg=0.25)
            if (res["ok"] and lo <= res["pull"] <= hi and res["catch_margin"] >= 0.5
                    and res["pivot_clear"] >= 1.0 and res["push_back"] >= 0.3 and res["max_ratio"] <= 1.5):
                found.append((res["max_ratio"], x, y, res))
            y += 0.25
        x += 0.25
    if not found:
        print("No possible motor position found. Try: change the blocker length (--blocker), the pin position (--pin), or widen the --pull range")
        return
    found.sort(key=lambda f: f[0])
    print("Blocker length %.1f cm, pin %.1f cm below the pivot, want the club pulled back %.0f~%.0f°: found %d positions, the 8 with the smallest lever ratio:"
          % (r, a, lo, hi, len(found)))
    print("  motor x  motor y  pulled back  push angle  lever ratio  to pivot  to floor  RELEASE_DEG")
    for ratio, x, y, res in found[:8]:
        print("  %6.2f   %6.2f   %6.1f°   %6.1f°    %5.2f   %5.2f   %5.2f   %d"
              % (x, y, res["pull"], res["push"], ratio, res["pivot_clear"], res["ground_clear"], res["release_deg"]))


def main():
    ap = argparse.ArgumentParser(description="side golf club blocker geometry calculation (unit cm)")
    ap.add_argument("--pivot-h", type=float, default=12.0, help="pivot height above the floor")
    ap.add_argument("--club", type=float, default=11.0, help="pivot to the lowest point of the club head")
    ap.add_argument("--pin", type=float, default=7.5, help="how far below the pivot the pin is")
    ap.add_argument("--blocker", type=float, default=5.0, help="motor shaft centre to the tip of the blocker")
    ap.add_argument("--motor", type=float, nargs=2, default=[-2.5, 6.5], metavar=("X", "Y"),
                    help="motor shaft centre position: X in front of T (negative if behind), Y above the floor")
    ap.add_argument("--beam-w", type=float, default=0.8, help="blocker thickness (a Technic beam is about 0.8)")
    ap.add_argument("--pin-d", type=float, default=0.48, help="pin diameter (a cross axle is about 0.48)")
    ap.add_argument("--search", action="store_true", help="keep the other sizes fixed, find where the motor shaft can go")
    ap.add_argument("--pull", type=float, nargs=2, default=[50.0, 80.0], metavar=("MIN", "MAX"),
                    help="with --search: range of angles the club should be pulled back")
    args = ap.parse_args()
    if args.search:
        search(args)
    else:
        report(args, evaluate(args.pivot_h, args.club, args.pin, args.motor[0], args.motor[1],
                              args.blocker, args.beam_w, args.pin_d))


if __name__ == "__main__":
    main()