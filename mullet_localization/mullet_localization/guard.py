"""Stops the bridge from feeding PX4 an estimator that has diverged.

EKF2's gates do not protect against this: when external vision keeps failing them, EKF2 resets its
position and velocity to the vision data (without limit on the ground, 5 times per start in the
air, and every restart refills the count), even while GNSS is fused. The only safe answer is to stop
sending: EKF2 then drops all vision fusion ("vision data stopped") and carries on with what it has.

A trip latches until the bridge restarts: FAST-LIO does not recover from a divergence on its own,
it needs `docker compose restart` with the drone still. No ROS imports, so the tests run anywhere.
"""

from __future__ import annotations

import math


class DivergenceGuard:
    """Feed each converted sample (base_link, world FRD) to check(); False = do not send it.

    max_speed      no faster than this, m/s (the drone's envelope plus margin)
    max_lag        sample stamp vs. now, s: larger means a clock jump or a stalled estimator
    gps_speed_tol  allowed |horizontal speed| difference to GNSS, m/s, when GNSS is good
    gps_speed_acc  GNSS speed accuracy (1 sigma, m/s) below which GNSS counts as good
    gps_hold       the difference must last this long, s, before it trips
    """

    def __init__(self, max_speed=10.0, max_lag=1.0, gps_speed_tol=1.5, gps_speed_acc=0.5,
                 gps_hold=1.0, step_margin=0.5):
        self.max_speed, self.max_lag, self.step_margin = max_speed, max_lag, step_margin
        self.gps_speed_tol, self.gps_speed_acc, self.gps_hold = gps_speed_tol, gps_speed_acc, gps_hold
        self.reason = None  # set on the first trip, never cleared
        self._prev = None  # (t, p) of the last accepted sample
        self._gps = None  # (t, horizontal speed, accuracy)
        self._gps_bad_since = None

    def gps(self, t, vel_n, vel_e, speed_acc, valid) -> None:
        """GNSS velocity (vehicle_gps_position), t on the same clock as check()'s now."""
        self._gps = (t, math.hypot(vel_n, vel_e), speed_acc) if valid else None

    def check(self, now, t_sample, p, v) -> bool:
        if self.reason is None:
            self.reason = self._fault(now, t_sample, p, v)
        if self.reason is None:
            self._prev = (t_sample, p)
        return self.reason is None

    def _fault(self, now, t, p, v):
        if not all(math.isfinite(x) for x in (*p, *v)):
            return 'non-finite pose or velocity'
        speed = math.sqrt(sum(x * x for x in v))
        if speed > self.max_speed:
            return f'speed {speed:.1f} m/s > {self.max_speed:g}'
        if abs(now - t) > self.max_lag:
            return f'sample stamp {now - t:+.2f} s from now (clock jump or stalled estimator)'
        if self._prev is not None:
            dt = t - self._prev[0]
            if dt <= 0:
                return f'sample stamp went back {-dt:.3f} s'
            step = math.dist(p, self._prev[1])
            if step > self.max_speed * dt + self.step_margin:
                return f'position jumped {step:.2f} m in {dt:.2f} s'
        return self._gps_fault(now, math.hypot(v[0], v[1]))

    def _gps_fault(self, now, speed_h):
        # Horizontal speed only: it does not depend on the estimator's arbitrary heading.
        g = self._gps
        if g is None or now - g[0] > 0.5 or g[2] > self.gps_speed_acc:
            self._gps_bad_since = None  # no usable GNSS (under trees): nothing to compare
            return None
        diff = abs(speed_h - g[1])
        if diff <= self.gps_speed_tol:
            self._gps_bad_since = None
            return None
        if self._gps_bad_since is None:
            self._gps_bad_since = now
        if now - self._gps_bad_since >= self.gps_hold:
            return f'horizontal speed {speed_h:.1f} m/s vs GNSS {g[1]:.1f} m/s for {self.gps_hold:g} s'
        return None
