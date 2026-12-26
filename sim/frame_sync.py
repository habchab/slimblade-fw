"""
frame_sync.py - Learns when the host polls, so the sensors can be read
just before it.

Reference implementation of `src/frame_sync.c`; keep the two in step
(same fixed-point arithmetic, so the numbers match exactly).

    start = poll_phase - work_time - guard        (modulo 1 ms)

poll_phase follows the earliest recent poll, work_time the slowest recent
sensor-read-to-armed time, and guard grows on every missed poll and
shrinks slowly while reports make it.  See frame_sync.h for the details.
"""

FRAME_US = 1000


class FrameSyncConfig:
    def __init__(self, guard_min_us=20, guard_max_us=300, guard_step_up_us=25,
                 guard_relax_frames=50):
        self.guard_min_us = guard_min_us
        self.guard_max_us = guard_max_us
        self.guard_step_up_us = guard_step_up_us
        self.guard_relax_frames = guard_relax_frames


class FrameSync:
    def __init__(self, cfg):
        self.cfg = cfg
        self.phase_known = False
        self.poll_phase_q4 = 0          # us * 16
        self.work_q4 = 0                # us * 16
        self.guard_us = max(cfg.guard_max_us // 2, cfg.guard_min_us)
        self.hit_streak = 0
        self.hits = 0
        self.misses = 0

    def work_done(self, us):
        sample = int(us) << 4
        if sample > self.work_q4:
            self.work_q4 = sample
        else:
            self.work_q4 -= (self.work_q4 - sample) >> 8

    def report_collected(self, phase_us, wait_us):
        phase_us, wait_us = int(phase_us), int(wait_us)
        if phase_us >= FRAME_US:
            return
        if self.phase_known:
            if wait_us > self.guard_us + FRAME_US // 2:
                self.misses += 1
                self.hit_streak = 0
                self.guard_us = min(self.guard_us + self.cfg.guard_step_up_us,
                                    self.cfg.guard_max_us)
            else:
                self.hits += 1
                self.hit_streak += 1
                if self.hit_streak >= self.cfg.guard_relax_frames:
                    self.hit_streak = 0
                    if self.guard_us > self.cfg.guard_min_us:
                        self.guard_us -= 1
        sample = phase_us << 4
        if not self.phase_known or sample < self.poll_phase_q4:
            self.poll_phase_q4 = sample
            self.phase_known = True
        else:
            self.poll_phase_q4 += (sample - self.poll_phase_q4) >> 6

    def start_us(self):
        if not self.phase_known:
            return 0
        start = (self.poll_phase_q4 >> 4) - ((self.work_q4 + 15) >> 4) - self.guard_us
        return start % FRAME_US         # negative: end of the previous frame

    def expected_age_us(self):
        return ((self.work_q4 + 15) >> 4) + self.guard_us
