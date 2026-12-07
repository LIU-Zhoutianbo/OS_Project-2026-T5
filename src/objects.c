#include "objects.h"
#include "common.h"
#include "config.h"
#include "robot_state.h"
#include "position.h"
#include "movement.h"
#include "hal.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ---------- ignore zones (only the strategy thread uses them) ---------- */
typedef struct { double x, y, r; } zone_t;
static zone_t zones[16];
static int    n_zones;

void objects_ignore_add(double x, double y, double r)
{
    if (n_zones < (int)(sizeof zones / sizeof zones[0])) zones[n_zones++] = (zone_t){ x, y, r };
}
void objects_ignore_clear(void) { n_zones = 0; }

static bool ignored(double x, double y)
{
    for (int i = 0; i < n_zones; i++)
        if (hypot(x - zones[i].x, y - zones[i].y) < zones[i].r) return true;
    return false;
}

/* ---------- what would the sonar read if there were only the fence? ---------- */
static double fence_ray(double ox, double oy, double a)
{
    double c = cos(a), s = sin(a), best = 1e9;
    if (c >  1e-9) best = fmin(best, (FIELD_WIDTH_MM  - ox) /  c);
    if (c < -1e-9) best = fmin(best, -ox / c);
    if (s >  1e-9) best = fmin(best, (FIELD_LENGTH_MM - oy) /  s);
    if (s < -1e-9) best = fmin(best, -oy / s);
    return best;
}

/* the beam is a cone: the nearest echo inside it wins (same model as the simulator) */
static double expected_range(double ox, double oy, double th_deg)
{
    double best = 1e9;
    for (int k = -2; k <= 2; k++)
        best = fmin(best, fence_ray(ox, oy, DEG2RAD(th_deg + k * US_CONE_HALF_DEG / 2.0)));
    return best;
}

/* ---------- sweeping ---------- */
typedef struct { double th, d, ox, oy; } smp_t;
#define MAX_SAMPLES 1500

static int sweep_pass(double span_deg, bool ccw, smp_t *buf, int *n, bool record)
{
    const double sgn = ccw ? 1.0 : -1.0;
    const double w = DEG2RAD(SCAN_RATE_DPS);                              /* rad/s */
    const double v = clampd(w * AXLE_TRACK_MM / 2.0 / MM_PER_COUNT, DRIVE_MIN_SPEED, 400);
    const double h0 = position_heading_cont();
    const uint64_t t0 = now_ms();
    const uint64_t timeout = (uint64_t)(span_deg / SCAN_RATE_DPS * 1000.0 * 2.0) + 1500;
    uint32_t seq = 0;
    int k = 0;

    if (drive_set((int)(-sgn * v), (int)(sgn * v)) != 0) return -1;
    for (;;) {
        sensor_snapshot_t s;
        if (game_is_over() || !system_running() || drive_override_active()) { drive_stop(STOP_BRAKE); return -1; }
        double done = sgn * (position_heading_cont() - h0);
        if (done >= span_deg || now_ms() - t0 > timeout) break;
        if (!state_wait_sensors(seq, &s, 50)) continue;
        seq = s.seq;
        if (!record || k++ % US_READ_EVERY || s.us_mm <= 0 || *n >= MAX_SAMPLES) continue;
        pose_t p;
        position_get(&p);
        double th = DEG2RAD(p.theta);
        buf[*n] = (smp_t){ p.theta, s.us_mm, p.x + US_OFFSET_MM * cos(th), p.y + US_OFFSET_MM * sin(th) };
        (*n)++;
    }
    drive_stop(STOP_BRAKE);
    sleep_ms(120);
    return 0;
}

/* how far can we turn in this direction (up to max_deg) without the outline touching a fence? */
static double clear_span(bool ccw, double max_deg)
{
    double a = 0;
    for (double t = 5.0; t <= max_deg + 1e-6; t += 5.0) {
        if (!move_turn_clear(ccw ? t : -t)) break;
        a = t;
    }
    return a;
}

/* ---------- detection ---------- */
typedef struct { double x, y, d, th; bool used; } echo_t;

static int detect(const smp_t *buf, int n, detected_obj_t *out, int max_out)
{
    echo_t *e = malloc(sizeof(echo_t) * (size_t)(n > 0 ? n : 1));
    if (!e) return 0;
    int ne = 0;
    for (int i = 0; i < n; i++) {
        const smp_t *q = &buf[i];
        if (q->d < US_MIN_VALID_MM || q->d > SCAN_MAX_RANGE_MM) continue;
        double exp_d = expected_range(q->ox, q->oy, q->th);
        if (q->d > exp_d - SCAN_MIN_GAP_MM) continue;                    /* just the fence */
        double a = DEG2RAD(q->th);
        double hx = q->ox + q->d * cos(a), hy = q->oy + q->d * sin(a);
        if (hx < SCAN_FENCE_MARGIN_MM || hx > FIELD_WIDTH_MM - SCAN_FENCE_MARGIN_MM ||
            hy < SCAN_FENCE_MARGIN_MM || hy > FIELD_LENGTH_MM - SCAN_FENCE_MARGIN_MM) continue;
        if (hy > MIDLINE_Y_MM - SCAN_MIDLINE_MARGIN_MM) continue;        /* opponent half / too close to the midline */
        e[ne++] = (echo_t){ hx, hy, q->d, q->th, false };
    }

    int found = 0;
    for (int i = 0; i < ne && found < max_out; i++) {
        if (e[i].used) continue;
        /* single-linkage clustering by hit point */
        int *stack = malloc(sizeof(int) * (size_t)ne), sp = 0, cnt = 0;
        int *members = malloc(sizeof(int) * (size_t)ne);
        if (!stack || !members) { free(stack); free(members); break; }
        stack[sp++] = i; e[i].used = true;
        while (sp) {
            int a = stack[--sp];
            members[cnt++] = a;
            for (int j = 0; j < ne; j++)
                if (!e[j].used && hypot(e[a].x - e[j].x, e[a].y - e[j].y) < SCAN_CLUSTER_MM) { e[j].used = true; stack[sp++] = j; }
        }
        if (cnt >= SCAN_MIN_SAMPLES) {
            double dmin = 1e9;
            for (int m = 0; m < cnt; m++) dmin = fmin(dmin, e[members[m]].d);
            /* bearing = mean direction of the echoes that are (nearly) the closest ones; origin = last sample's origin */
            double sx = 0, sy = 0, ox = 0, oy = 0;
            int nn = 0;
            for (int m = 0; m < cnt; m++) {
                const echo_t *q = &e[members[m]];
                if (q->d <= dmin + 25.0) { sx += cos(DEG2RAD(q->th)); sy += sin(DEG2RAD(q->th)); nn++; }
            }
            double bearing = RAD2DEG(atan2(sy, sx));
            /* sonar origin: average over the cluster (the robot turns about its axle, origin moves a little) */
            int no = 0;
            for (int i2 = 0; i2 < n; i2++)
                if (fabs(wrap_deg(buf[i2].th - bearing)) < 25.0) { ox += buf[i2].ox; oy += buf[i2].oy; no++; }
            if (no) { ox /= no; oy /= no; } else { ox = buf[n - 1].ox; oy = buf[n - 1].oy; }
            double range = dmin + OBJ_HALF_MM;                           /* echo is the near surface */
            double cx = ox + range * cos(DEG2RAD(bearing)), cy = oy + range * sin(DEG2RAD(bearing));
            if (!ignored(cx, cy) && cy < MIDLINE_Y_MM - SCAN_MIDLINE_MARGIN_MM) {
                out[found++] = (detected_obj_t){ cx, cy, range, bearing, cnt };
            }
        }
        free(stack);
        free(members);
    }
    free(e);

    for (int i = 1; i < found; i++)                                      /* nearest first */
        for (int j = i; j > 0 && out[j].range < out[j - 1].range; j--) { detected_obj_t t = out[j]; out[j] = out[j - 1]; out[j - 1] = t; }
    return found;
}

int objects_scan(bool full_circle, double half_deg, detected_obj_t *out, int max_out)
{
    smp_t *buf = malloc(sizeof(smp_t) * MAX_SAMPLES);
    if (!buf) return -1;
    int n = 0, rc = 0;
    pose_t p0;
    position_get(&p0);

    if (full_circle) {
        double ccw = clear_span(true, 360.0), cw = clear_span(false, 360.0);
        bool use_ccw = ccw >= cw;
        double span = use_ccw ? ccw : cw;
        LOG("scan", "full sweep %s over %.0f deg from heading %.0f (clear: ccw %.0f, cw %.0f)",
            use_ccw ? "ccw" : "cw", span, p0.theta, ccw, cw);
        if (span >= 10.0) rc = sweep_pass(span, use_ccw, buf, &n, true);
    } else {
        double a_ccw = clear_span(true, half_deg), a_cw = clear_span(false, half_deg);
        LOG("scan", "narrow sweep +-%.0f deg around heading %.0f (clear: ccw %.0f, cw %.0f)", half_deg, p0.theta, a_ccw, a_cw);
        if (a_ccw >= 5.0) rc = sweep_pass(a_ccw, true, buf, &n, true);                 /* out */
        if (rc == 0 && a_ccw + a_cw >= 5.0) rc = sweep_pass(a_ccw + a_cw, false, buf, &n, true);   /* across */
        if (rc == 0 && a_cw >= 5.0) rc = sweep_pass(a_cw, true, buf, &n, false);       /* back to the start heading */
    }
    if (rc != 0) { free(buf); return -1; }

    const char *dump = getenv("SCAN_DUMP");          /* debugging: SCAN_DUMP=/tmp/scan.csv ./robot scan */
    if (dump) {
        FILE *f = fopen(dump, "w");
        if (f) {
            fprintf(f, "heading_deg,range_mm,expected_fence_mm,origin_x,origin_y\n");
            for (int i = 0; i < n; i++)
                fprintf(f, "%.1f,%.0f,%.0f,%.0f,%.0f\n", buf[i].th, buf[i].d, expected_range(buf[i].ox, buf[i].oy, buf[i].th), buf[i].ox, buf[i].oy);
            fclose(f);
        }
    }
    int found = detect(buf, n, out, max_out);
    LOG("scan", "%d echoes, %d object(s) found", n, found);
    for (int i = 0; i < found; i++)
        LOG("scan", "  #%d at x=%.0f y=%.0f (range %.0f mm, bearing %.0f deg, %d echoes)",
            i, out[i].x, out[i].y, out[i].range, out[i].bearing, out[i].samples);
    free(buf);
    return found;
}
