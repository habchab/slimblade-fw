"""
motion.py - Turns estimated ball rotation into pointer and scroll output.

Reference implementation of `src/motion.c`; keep the two in step.

Two jobs:

1. Unit conversion with "carry".  The estimator produces fractions of a
   count every millisecond.  Rounding each sample would throw that
   fraction away (slow motion would never move at all), so the remainder
   is kept and added to the next sample.

2. Intent gating.  A human never twists the ball perfectly about the
   vertical axis, nor rolls it with zero twist.  Gating decides, at the
   start of each movement, whether the user means to POINT or to SCROLL
   and then outputs only that until the ball has been still for a while.
   GATING_FREE disables this and outputs everything (for comparison).

   pointer_first: while undecided, motion that so far looks like pointing
   is output at once instead of being held back (no start-up delay for
   the pointer).  Motion that looks like a twist is still held back.
"""

import math

IDLE, POINTER, SCROLL = "idle", "pointer", "scroll"
GATING_LOCK, GATING_FREE = "lock", "free"

WHEEL_HIRES_PER_DETENT = 120   # HID "Resolution Multiplier" convention


class MotionConfig:
    def __init__(self,
                 ball_radius_mm=27.5,
                 pointer_cpi=1000.0,          # output counts per inch of ball surface
                 scroll_deg_per_detent=15.0,  # twist needed for one wheel notch
                 gating=GATING_LOCK,
                 pointer_first=True,          # output pointer motion before deciding
                 decide_angle_deg=0.6,        # motion collected before deciding
                 scroll_ratio=1.0,            # |twist| must exceed ratio * |roll|
                 release_ms=120,              # stillness that ends a gesture
                 still_deg_per_ms=0.005):     # below this, the ball counts as still
        self.pointer_per_rad = ball_radius_mm * pointer_cpi / 25.4
        self.wheel_per_rad = WHEEL_HIRES_PER_DETENT / math.radians(scroll_deg_per_detent)
        self.gating = gating
        self.pointer_first = pointer_first
        self.decide_angle = math.radians(decide_angle_deg)
        self.scroll_ratio = scroll_ratio
        self.release_ms = release_ms
        self.still_rad = math.radians(still_deg_per_ms)


class Carry:
    """Integer output with the fractional remainder kept for next time."""

    def __init__(self):
        self.remainder = 0.0

    def take(self, value):
        total = self.remainder + value
        whole = int(total)            # truncates toward zero
        self.remainder = total - whole
        return whole


class MotionProcessor:
    def __init__(self, cfg):
        self.cfg = cfg
        self.mode = IDLE
        self.pending = [0.0, 0.0, 0.0]   # rotation collected while deciding
        self.sent = [0.0, 0.0]           # of which already output (pointer_first)
        self.still_ms = 0
        self.cx, self.cy, self.cw = Carry(), Carry(), Carry()

    def update(self, theta, dt_ms=1):
        """theta: rotation vector for this sample (rad).
        Returns (dx, dy, wheel_hires) as integers."""
        cfg = self.cfg
        magnitude = math.sqrt(sum(t * t for t in theta))
        self.still_ms = self.still_ms + dt_ms if magnitude < cfg.still_rad * dt_ms else 0

        point = [0.0, 0.0, 0.0]      # rotation routed to the pointer
        twist = 0.0                  # rotation routed to the wheel

        if cfg.gating == GATING_FREE:
            point, twist = theta, theta[2]

        elif self.mode == IDLE:
            self.pending = [p + t for p, t in zip(self.pending, theta)]
            roll = math.hypot(self.pending[0], self.pending[1])
            spin = abs(self.pending[2])
            looks_like_scroll = spin > cfg.scroll_ratio * roll
            unsent = [self.pending[0] - self.sent[0], self.pending[1] - self.sent[1], 0.0]
            if math.hypot(roll, spin) >= cfg.decide_angle:
                # Decide, then release the collected (unsent) motion so none is lost.
                if looks_like_scroll:
                    self.mode, twist = SCROLL, self.pending[2]
                else:
                    self.mode, point = POINTER, unsent
                self.pending = [0.0, 0.0, 0.0]
                self.sent = [0.0, 0.0]
            elif cfg.pointer_first and not looks_like_scroll:
                point = unsent                           # probably pointing: send now
                self.sent = self.pending[:2]
            elif self.still_ms >= cfg.release_ms:
                self.pending = [0.0, 0.0, 0.0]          # tiny jitter: discard
                self.sent = [0.0, 0.0]

        else:
            if self.mode == POINTER:
                point = theta
            else:
                twist = theta[2]
            if self.still_ms >= cfg.release_ms:
                self.mode = IDLE

        # Ball-top surface motion -> screen motion (HID: +x right, +y down).
        dx = self.cx.take(point[1] * cfg.pointer_per_rad)
        dy = self.cy.take(point[0] * cfg.pointer_per_rad)
        wheel = self.cw.take(twist * cfg.wheel_per_rad)
        return dx, dy, wheel
