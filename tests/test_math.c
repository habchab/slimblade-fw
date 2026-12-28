/*
 * test_math.c - Host-side unit tests for rotation.c, motion.c and
 *               frame_sync.c.
 *
 *     make test
 *
 * The expected sensor readings are derived by hand (see comments), not
 * by calling the code under test, so the two act as independent checks.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "frame_sync.h"
#include "motion.h"
#include "notch_click.h"
#include "rotation.h"

static int failures = 0;

#define CHECK(cond, ...)                                        \
    do {                                                        \
        if (!(cond)) {                                          \
            printf("FAIL %s:%d: ", __FILE__, __LINE__);         \
            printf(__VA_ARGS__);                                \
            printf("\n");                                       \
            failures++;                                         \
        }                                                       \
    } while (0)

#define DEG 0.017453292519943295
static const float R = 27.5f, CPI = 2000.0f;

static void geometry(sensor_geometry_t g[2], float elevation)
{
    sensor_geometry_t a = {90.0f, elevation, 0.0f, false, 1.0f};
    sensor_geometry_t b = {180.0f, elevation, 0.0f, false, 1.0f};
    g[0] = a;
    g[1] = b;
}

/*
 * Hand-derived forward model for sensor A at azimuth 90 and B at azimuth
 * 180, both at elevation e, roll 0, no mirror (c = cos e, s = sin e):
 *
 *   n_A = (0, c, s)    ax_A = (-1, 0, 0)   ay_A = (0, -s, c)
 *   n_B = (-c, 0, s)   ax_B = (0, -1, 0)   ay_B = (s, 0, c)
 *
 *   A_x = k (n_A x ax_A) . theta = k (-s theta_y + c theta_z)
 *   A_y = k (n_A x ay_A) . theta = k theta_x
 *   B_x = k (n_B x ax_B) . theta = k ( s theta_x + c theta_z)
 *   B_y = k (n_B x ay_B) . theta = k theta_y
 */
static void forward(double e_deg, const double theta[3], int16_t counts[4])
{
    double k = R * CPI / 25.4;
    double c = cos(e_deg * DEG), s = sin(e_deg * DEG);
    double v[4] = {
        k * (-s * theta[1] + c * theta[2]),
        k * theta[0],
        k * (s * theta[0] + c * theta[2]),
        k * theta[1],
    };
    for (int i = 0; i < 4; i++) {
        counts[i] = (int16_t)lround(v[i]);
    }
}

static void test_recovers_rotation(double elevation)
{
    sensor_geometry_t g[2];
    geometry(g, (float)elevation);
    rotation_estimator_t est;
    CHECK(rotation_init(&est, g, R, CPI), "init failed at elevation %.0f", elevation);

    const double cases[][3] = {
        {1 * DEG, 0, 0}, {0, 1 * DEG, 0}, {0, 0, 1 * DEG},
        {0.3 * DEG, -0.7 * DEG, 0.5 * DEG}, {-2 * DEG, 1 * DEG, -3 * DEG},
    };
    for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
        int16_t counts[4];
        forward(elevation, cases[i], counts);
        float theta[3], residual;
        rotation_estimate(&est, counts, theta, &residual);
        for (int axis = 0; axis < 3; axis++) {
            /* Rounding to whole counts allows ~1/37.8 deg of error. */
            double err = fabs(theta[axis] - cases[i][axis]) / DEG;
            CHECK(err < 0.03, "elev %.0f case %u axis %d: error %.4f deg",
                  elevation, i, axis, err);
        }
        CHECK(fabsf(residual) < 1.5f, "elev %.0f case %u: residual %.2f for a rigid rotation",
              elevation, i, residual);
    }
}

static void test_residual_flags_inconsistency(void)
{
    sensor_geometry_t g[2];
    geometry(g, -45.0f);
    rotation_estimator_t est;
    rotation_init(&est, g, R, CPI);

    /* Only sensor A's x channel moves: no rigid rotation does that. */
    int16_t counts[4] = {100, 0, 0, 0};
    float theta[3], residual;
    rotation_estimate(&est, counts, theta, &residual);
    CHECK(fabsf(residual) > 20.0f, "residual %.2f should be large", residual);
}

static void test_rejects_degenerate_geometry(void)
{
    /* Two sensors at the same spot cannot see rotation about their axis. */
    sensor_geometry_t g[2] = {
        {90.0f, -45.0f, 0.0f, false, 1.0f},
        {90.0f, -45.0f, 0.0f, false, 1.0f},
    };
    rotation_estimator_t est;
    CHECK(!rotation_init(&est, g, R, CPI), "degenerate geometry accepted");
}

static motion_config_t default_motion(bool gating)
{
    motion_config_t cfg = {
        .ball_radius_mm = R, .pointer_cpi = 1000.0f, .scroll_deg_per_notch = 15.0f,
        .gating_enabled = gating, .pointer_first = false,
        .decide_angle_deg = 0.6f, .scroll_ratio = 1.0f,
        .release_ms = 120, .still_deg_per_ms = 0.005f,
        .invert_x = false, .invert_y = false, .invert_scroll = false,
    };
    return cfg;
}

/* Feed `ms` samples of a constant rotation rate; return the summed output. */
static motion_output_t run(motion_processor_t *mp, const float per_ms[3], int ms)
{
    motion_output_t total = {0, 0, 0};
    for (int i = 0; i < ms; i++) {
        motion_output_t out;
        motion_update(mp, per_ms, 1, &out);
        total.dx += out.dx;
        total.dy += out.dy;
        total.wheel_hires += out.wheel_hires;
    }
    return total;
}

static void test_twist_scrolls_one_notch_per_15_degrees(void)
{
    motion_config_t cfg = default_motion(true);
    motion_processor_t mp;
    motion_init(&mp, &cfg);

    /* 30 deg counter-clockwise twist with 10 % roll: 2 notches up. */
    float per_ms[3] = {(float)(0.003 * DEG), 0.0f, (float)(0.03 * DEG)};
    motion_output_t total = run(&mp, per_ms, 1000);
    CHECK(mp.mode == MOTION_SCROLL, "mode %d, expected scroll", mp.mode);
    CHECK(abs(total.wheel_hires - 240) <= 1, "wheel %d, expected 240", (int)total.wheel_hires);
    CHECK(total.dx == 0 && total.dy == 0, "pointer moved while scrolling");
}

static void test_roll_points_and_does_not_scroll(void)
{
    motion_config_t cfg = default_motion(true);
    motion_processor_t mp;
    motion_init(&mp, &cfg);

    /* Rolling about +y moves the top of the ball right: dx > 0.
     * 10 deg = 0.1745 rad * 27.5 mm = 4.80 mm = 0.189 in -> 189 counts. */
    float per_ms[3] = {0.0f, (float)(0.01 * DEG), (float)(0.001 * DEG)};
    motion_output_t total = run(&mp, per_ms, 1000);
    CHECK(mp.mode == MOTION_POINTER, "mode %d, expected pointer", mp.mode);
    CHECK(abs(total.dx - 189) <= 1, "dx %d, expected 189", (int)total.dx);
    CHECK(total.dy == 0, "dy %d", (int)total.dy);
    CHECK(total.wheel_hires == 0, "scrolled while pointing");

    /* After the ball is still for release_ms, the gesture ends. */
    float still[3] = {0.0f, 0.0f, 0.0f};
    run(&mp, still, 200);
    CHECK(mp.mode == MOTION_IDLE, "did not return to idle");
}

static void test_slow_motion_is_not_lost(void)
{
    motion_config_t cfg = default_motion(false);
    motion_processor_t mp;
    motion_init(&mp, &cfg);

    /* 0.1 output counts per sample: rounding each sample would give 0. */
    float per_ms[3] = {0.0f, (float)(0.1 / (R * 1000.0 / 25.4)), 0.0f};
    motion_output_t total = run(&mp, per_ms, 1000);
    CHECK(abs(total.dx - 100) <= 1, "dx %d, expected 100", (int)total.dx);
}

/*
 * pointer_first: a slow roll of 0.01 deg/ms needs 60 ms to reach the
 * 0.6 deg decision angle.  Without pointer_first the cursor does not move
 * for those 60 ms; with it, it moves from the start.
 * After 30 ms: 0.3 deg = 5.236e-3 rad * 27.5 mm / 25.4 * 1000 = 5.67 -> 5.
 */
static void test_pointer_first_has_no_start_delay(void)
{
    float per_ms[3] = {0.0f, (float)(0.01 * DEG), 0.0f};
    for (int first = 0; first <= 1; first++) {
        motion_config_t cfg = default_motion(true);
        cfg.pointer_first = first;
        motion_processor_t mp;
        motion_init(&mp, &cfg);

        motion_output_t early = run(&mp, per_ms, 30);
        int expected = first ? 5 : 0;
        CHECK(early.dx == expected, "pointer_first=%d: dx %d after 30 ms, expected %d",
              first, (int)early.dx, expected);

        /* Either way the whole 10 deg arrives in the end: 189 counts. */
        motion_output_t rest = run(&mp, per_ms, 970);
        CHECK(abs(early.dx + rest.dx - 189) <= 1, "pointer_first=%d: total dx %d, expected 189",
              first, (int)(early.dx + rest.dx));
    }
}

/* pointer_first must not let a twist move the pointer. */
static void test_pointer_first_twist_does_not_point(void)
{
    motion_config_t cfg = default_motion(true);
    cfg.pointer_first = true;
    motion_processor_t mp;
    motion_init(&mp, &cfg);

    float per_ms[3] = {(float)(0.003 * DEG), 0.0f, (float)(0.03 * DEG)};
    motion_output_t total = run(&mp, per_ms, 1000);
    CHECK(abs(total.wheel_hires - 240) <= 1, "wheel %d, expected 240", (int)total.wheel_hires);
    CHECK(total.dx == 0 && total.dy == 0, "pointer moved during a twist (%d, %d)",
          (int)total.dx, (int)total.dy);
}

static const frame_sync_config_t sync_cfg = {
    .guard_min_us = 20, .guard_max_us = 300, .guard_step_up_us = 25, .guard_relax_frames = 500,
};

static void test_frame_sync_schedule(void)
{
    frame_sync_t fs;
    frame_sync_init(&fs, &sync_cfg);
    CHECK(frame_sync_start_us(&fs) == 0, "unknown phase should start at the SOF");
    CHECK(fs.guard_us == 150, "initial guard %u, expected 150", (unsigned)fs.guard_us);

    /* Host polls 300 us into the frame, work takes 60 us:
     * start = 300 - 60 - 150 = 90 us after the SOF. */
    frame_sync_work_done(&fs, 60);
    frame_sync_report_collected(&fs, 300, 0);
    CHECK(frame_sync_start_us(&fs) == 90, "start %u, expected 90", (unsigned)frame_sync_start_us(&fs));
    CHECK(frame_sync_expected_age_us(&fs) == 210, "age %u, expected 210",
          (unsigned)frame_sync_expected_age_us(&fs));

    /* An earlier poll is adopted at once: 50 - 60 - 150 = -160, i.e.
     * 840 us after the previous SOF. */
    frame_sync_report_collected(&fs, 50, 150);
    CHECK(frame_sync_start_us(&fs) == 840, "start %u, expected 840", (unsigned)frame_sync_start_us(&fs));

    /* A later poll is followed only slowly (1/64 per report). */
    frame_sync_report_collected(&fs, 690, 150);
    CHECK(fs.poll_phase_q4 >> 4 == 60, "phase %u, expected 60", (unsigned)(fs.poll_phase_q4 >> 4));
}

static void test_frame_sync_guard_adapts(void)
{
    frame_sync_t fs;
    frame_sync_init(&fs, &sync_cfg);
    frame_sync_report_collected(&fs, 400, 0);           /* learn the phase */

    /* A report that waited a whole extra frame missed its poll. */
    frame_sync_report_collected(&fs, 400, 150 + 1000);
    CHECK(fs.misses == 1 && fs.guard_us == 175, "miss: guard %u, expected 175", (unsigned)fs.guard_us);
    for (int i = 0; i < 20; i++) {
        frame_sync_report_collected(&fs, 400, 1200);
    }
    CHECK(fs.guard_us == 300, "guard %u, expected the 300 maximum", (unsigned)fs.guard_us);

    /* 500 hits in a row shrink it by 1 us. */
    for (int i = 0; i < 500; i++) {
        frame_sync_report_collected(&fs, 400, 300);
    }
    CHECK(fs.guard_us == 299, "guard %u, expected 299", (unsigned)fs.guard_us);
    for (int i = 0; i < 500 * 400; i++) {
        frame_sync_report_collected(&fs, 400, 30);
    }
    CHECK(fs.guard_us == 20, "guard %u, expected the 20 minimum", (unsigned)fs.guard_us);

    /* Work time follows the slowest run at once and decays slowly. */
    frame_sync_work_done(&fs, 80);
    frame_sync_work_done(&fs, 10);
    CHECK(frame_sync_expected_age_us(&fs) == 80 + 20, "age %u, expected 100",
          (unsigned)frame_sync_expected_age_us(&fs));
}

/* Clicks: one per full notch away from the last click, either way. */
static void test_notch_clicks(void)
{
    notch_click_t n;
    notch_click_init(&n);
    uint32_t clicks = 0;
    for (int i = 0; i < 119; i++) {             /* 119/120 notch: no click */
        clicks += notch_click_update(&n, 1);
    }
    CHECK(clicks == 0, "clicked before a full notch (%u)", (unsigned)clicks);
    clicks = notch_click_update(&n, 1);         /* the 120th step */
    CHECK(clicks == 1, "no click at a full notch (%u)", (unsigned)clicks);

    /* Wobble +-60 around the click point: never a full notch away. */
    clicks = 0;
    for (int i = 0; i < 20; i++) {
        clicks += notch_click_update(&n, (i % 2) ? -120 : 60);
        clicks += notch_click_update(&n, (i % 2) ? 60 : 0);
    }
    CHECK(clicks == 0, "wobble chattered (%u clicks)", (unsigned)clicks);

    /* Reversing: one notch back from the last click clicks. */
    notch_click_init(&n);
    notch_click_update(&n, 130);                /* click, 10 past */
    clicks = notch_click_update(&n, -129);      /* 119 back from the click */
    CHECK(clicks == 0, "clicked early on reversal (%u)", (unsigned)clicks);
    clicks = notch_click_update(&n, -1);        /* 120 back */
    CHECK(clicks == 1, "no click one notch back (%u)", (unsigned)clicks);

    /* A big step counts every notch in it. */
    notch_click_init(&n);
    clicks = notch_click_update(&n, -3 * 120 - 5);
    CHECK(clicks == 3, "fast scroll: %u clicks, expected 3", (unsigned)clicks);
}

int main(void)
{
    test_recovers_rotation(0.0);
    test_recovers_rotation(-45.0);
    test_recovers_rotation(-30.0);
    test_residual_flags_inconsistency();
    test_rejects_degenerate_geometry();
    test_twist_scrolls_one_notch_per_15_degrees();
    test_roll_points_and_does_not_scroll();
    test_slow_motion_is_not_lost();
    test_pointer_first_has_no_start_delay();
    test_pointer_first_twist_does_not_point();
    test_frame_sync_schedule();
    test_frame_sync_guard_adapts();
    test_notch_clicks();

    if (failures) {
        printf("%d check(s) failed\n", failures);
        return EXIT_FAILURE;
    }
    printf("all tests passed\n");
    return EXIT_SUCCESS;
}
