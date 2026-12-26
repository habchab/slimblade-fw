/*
 * frame_sync.c - Learn the host's poll phase.  See frame_sync.h.
 */
#include "frame_sync.h"

#define Q4(us)  ((uint32_t)(us) << 4)       /* microseconds -> us * 16 */

void frame_sync_init(frame_sync_t *fs, const frame_sync_config_t *cfg)
{
    fs->cfg = *cfg;
    fs->phase_known = false;
    fs->poll_phase_q4 = 0;
    fs->work_q4 = 0;
    fs->guard_us = cfg->guard_max_us / 2;   /* start cautious, then tighten */
    if (fs->guard_us < cfg->guard_min_us) {
        fs->guard_us = cfg->guard_min_us;
    }
    fs->hit_streak = 0;
    fs->hits = 0;
    fs->misses = 0;
}

void frame_sync_work_done(frame_sync_t *fs, uint32_t us)
{
    uint32_t sample = Q4(us);
    if (sample > fs->work_q4) {
        fs->work_q4 = sample;                           /* slower: follow at once */
    } else {
        fs->work_q4 -= (fs->work_q4 - sample) >> 8;     /* faster: follow slowly  */
    }
}

void frame_sync_report_collected(frame_sync_t *fs, uint32_t phase_us, uint32_t wait_us)
{
    if (phase_us >= FRAME_US) {
        return;             /* SOF missing (bus trouble): no useful phase */
    }

    /* Hit or miss?  A report that made its poll waited about `guard`; one
     * that missed waited a whole frame longer. */
    if (fs->phase_known) {
        if (wait_us > fs->guard_us + FRAME_US / 2) {
            fs->misses++;
            fs->hit_streak = 0;
            fs->guard_us += fs->cfg.guard_step_up_us;
            if (fs->guard_us > fs->cfg.guard_max_us) {
                fs->guard_us = fs->cfg.guard_max_us;
            }
        } else {
            fs->hits++;
            if (++fs->hit_streak >= fs->cfg.guard_relax_frames) {
                fs->hit_streak = 0;
                if (fs->guard_us > fs->cfg.guard_min_us) {
                    fs->guard_us--;
                }
            }
        }
    }

    /* Track the earliest recent poll: drop at once, rise slowly. */
    uint32_t sample = Q4(phase_us);
    if (!fs->phase_known || sample < fs->poll_phase_q4) {
        fs->poll_phase_q4 = sample;
        fs->phase_known = true;
    } else {
        fs->poll_phase_q4 += (sample - fs->poll_phase_q4) >> 6;
    }
}

uint32_t frame_sync_start_us(const frame_sync_t *fs)
{
    if (!fs->phase_known) {
        return 0;
    }
    int32_t start = (int32_t)(fs->poll_phase_q4 >> 4)
                  - (int32_t)((fs->work_q4 + 15) >> 4)
                  - (int32_t)fs->guard_us;
    while (start < 0) {
        start += (int32_t)FRAME_US;     /* do it at the end of the previous frame */
    }
    return (uint32_t)start % FRAME_US;
}

uint32_t frame_sync_expected_age_us(const frame_sync_t *fs)
{
    return ((fs->work_q4 + 15) >> 4) + fs->guard_us;
}
