/*
 * frame_sync.h - Read the sensors just before the host collects the report.
 *
 * Plain C99, no hardware access (also compiled by `make test`).
 *
 * Full-speed USB divides time into 1 ms frames, each starting with a SOF
 * (start-of-frame) packet.  The host polls our interrupt endpoint once per
 * frame, always at about the same moment within the frame (its "poll
 * phase"), but which moment depends on the host controller and on what
 * else is on the bus.
 *
 * Data is freshest if the sensors are read, the report built and the
 * endpoint armed just before that poll.  This module learns the poll
 * phase and returns when, after each SOF, to start that work:
 *
 *     start = poll_phase - work_time - guard        (modulo 1 ms)
 *
 *   poll_phase  measured from the moment the host collects each report;
 *               follows the earliest recent poll (drops at once, rises
 *               slowly).
 *   work_time   measured time from starting the sensor read to arming
 *               the endpoint; follows the slowest recent run.
 *   guard       safety margin.  Grows quickly whenever a report misses
 *               its poll (it is then collected one frame later), shrinks
 *               slowly while every report makes it.
 *
 * If the host polls very early in the frame, `start` falls before the SOF;
 * the work is then done at the end of the previous frame instead.
 *
 * Until the first report has been collected the phase is unknown, and the
 * work starts right at the SOF.
 */
#ifndef FRAME_SYNC_H
#define FRAME_SYNC_H

#include <stdbool.h>
#include <stdint.h>

#define FRAME_US 1000u

typedef struct {
    uint32_t guard_min_us;
    uint32_t guard_max_us;
    uint32_t guard_step_up_us;      /* added after a miss                     */
    uint32_t guard_relax_frames;    /* hits in a row before shrinking 1 us    */
} frame_sync_config_t;

typedef struct {
    frame_sync_config_t cfg;
    bool phase_known;
    uint32_t poll_phase_q4;         /* poll phase, us * 16 (fixed point)      */
    uint32_t work_q4;               /* work time,  us * 16                    */
    uint32_t guard_us;
    uint32_t hit_streak;
    uint32_t hits, misses;          /* statistics                             */
} frame_sync_t;

void frame_sync_init(frame_sync_t *fs, const frame_sync_config_t *cfg);

/* The work (sensor read .. endpoint armed) took `us` microseconds. */
void frame_sync_work_done(frame_sync_t *fs, uint32_t us);

/* The host collected a report.  phase_us: time from the latest SOF to the
 * collection.  wait_us: time from arming the endpoint to the collection. */
void frame_sync_report_collected(frame_sync_t *fs, uint32_t phase_us, uint32_t wait_us);

/* When to start the work, in microseconds after a SOF (0 .. FRAME_US-1). */
uint32_t frame_sync_start_us(const frame_sync_t *fs);

/* Expected time from starting the work to the host collecting the report
 * (the age of the sensor data when it leaves the device). */
uint32_t frame_sync_expected_age_us(const frame_sync_t *fs);

#endif /* FRAME_SYNC_H */
