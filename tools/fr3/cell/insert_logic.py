"""Force-sensitive peg-in-hole insertion: the decisions, as pure functions of
the measured pose and force (INSERTION_PLAN.md). No ROS; grip_node runs
Inserter / Extractor at 50 Hz and publishes the equilibrium they return.

Geometry is in the hole's frame, built once at the approach: `top` is the
hole's top centre and `axis` points INTO the hole (down the tool Z the peg
approaches along); `depth` is how far the peg tip is below the top face
along the axis (negative above it), `lateral` its offset in the plane.

Force: grip_node passes F_ext - F_ext at the start of the run. On the FR3
that estimate is the force the ARM applies to the world, not the reaction:
at every PLACE AT B set-down (tool Z down) it changed by about -5.8 N in
base z (runs 2026-09-30). So `axial` = dF . axis is positive when pressing
into the block.

The push is bounded by construction: the equilibrium never leads the
measured tip by more than lead_m along the axis, so the axial spring force
is at most k_z x lead_m (8 N at 800 N/m and 10 mm), whatever the plan does.
Every outcome ends with the equilibrium AT the measured tip, so nothing is
left pushing when the operator's gains come back.

Friction: the arm's Cartesian breakaway is ~6.5 N (tracking_law), more than
the lateral spring a 4 mm spiral makes at 400 N/m (1.6 N). The search
therefore drives the MEASURED tip round the spiral: a lead integrator on the
tip's error (as move_to beats friction) and a spiral that advances only
while the tip keeps within search_follow_m - offline, against a 0-6.5 N
friction deadband, it found every reachable hole (the gains were chosen so);
and a push that stalls short of contact_n (friction holding part of it)
counts as contact once the equilibrium is at its full lead and nothing moves.

Depth is judged against the hole's top found by touch where it can be: a
first contact within top_tol_m of the vision top is the top face (or the
chamfer) - the search starts there and the depths that follow are measured
from it, so vision's height error does not turn a touch into a jam.
"""

from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class InsertParams:
    approach_m: float = 0.030       # start this far above the hole's top face
    descend_mps: float = 0.005      # equilibrium speed along the axis (force judged <= 5 mm/s)
    lead_m: float = 0.010           # max equilibrium lead along the axis: push <= k_z * lead_m
    contact_n: float = 6.0          # axial force that is contact (noise p95 0.9 N at 2-8 mm/s)
    stall_frac: float = 0.95        # ... or the equilibrium at its full lead (saturated)
    stall_s: float = 0.5            # ... with no progress for this long (friction holds the rest)
    top_tol_m: float = 0.004        # vision's height tolerance: blocked this far above it -> abort
    entry_m: float = 0.007          # a FIRST block shallower than this (tol + chamfer) -> search
    drop_m: float = 0.001           # deeper than the contact by this during a search -> dropped in
    seat_margin_m: float = 0.004    # seated within this of the hole depth (from the top touched)
    overshoot_m: float = 0.004      # deeper than the hole by this: not in the hole at all -> abort
    jam_s: float = 1.0              # inside the hole, blocked with no progress this long -> jam
    jam_progress_m: float = 0.0005  # what counts as progress
    settle_s: float = 1.0           # at full depth without the bottoming force: wait this long
    spiral_pitch_m: float = 0.001   # distance between spiral turns
    spiral_radius_m: float = 0.004  # search out to this radius around the contact point
    search_mps: float = 0.005       # speed along the spiral (and of the lateral re-centring)
    search_follow_m: float = 0.001  # the spiral advances only while the tip is this close
    search_stuck_s: float = 4.0     # the tip not following for this long -> miss
    search_timeout_s: float = 40.0  # the whole search (stick-slip creeping round it) -> miss
    # The tip faster than fast_mps: no contact/snag judged that tick (the
    # force noise grows with speed), and the search's lead bleeds.
    fast_mps: float = 0.010
    search_bleed_mps: float = 0.025  # how fast the search's lead bleeds on a lurch
    search_ki: float = 20.0         # 1/s the search's lead integrator on the tip's error
    search_lead_max_m: float = 0.020  # the lead's cap: 8 N at 400 N/m
    snag_n: float = 10.0            # lateral force that is a snag (backstop: search leads <= 8 N)
    abort_n: float = 20.0           # any |dF| above this stops (controller cap 30 N, reflex 40 N)
    timeout_s: float = 90.0         # the whole insertion
    extract_mps: float = 0.005      # pulling out
    extract_lead_m: float = 0.010   # max equilibrium lead when pulling out
    extract_stall_s: float = 2.0    # no progress this long at full pull -> stuck
    extract_timeout_s: float = 30.0  # the whole extraction


SEATED, SEATED_NO_FORCE, MISS, JAM, SNAG, ABORT = (
    'seated', 'seated (depth only)', 'miss', 'jam', 'snag', 'abort')


def hole_frame(axis):
    """Unit axis and two unit vectors spanning the plane across it."""
    a = np.asarray(axis, float)
    a = a / np.linalg.norm(a)
    ref = np.array([1.0, 0.0, 0.0]) if abs(a[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    u = np.cross(a, ref)
    u /= np.linalg.norm(u)
    return a, u, np.cross(a, u)


def tool_rotation(axis, R_now):
    """The tool rotation for the stroke: Z along the hole axis, the yaw the
    nearest to R_now's (a round peg has no keying, so the wrist turns least)."""
    z = np.asarray(axis, float) / np.linalg.norm(axis)
    y = R_now[:, 1] - z * float(R_now[:, 1] @ z)
    if np.linalg.norm(y) < 1e-6:                         # tool y along the axis: use x
        y = np.cross(z, R_now[:, 0])
    y /= np.linalg.norm(y)
    return np.column_stack([np.cross(y, z), y, z])


def tool_rotation_facing(axis, R_now, toward, max_dev_deg=60.0):
    """Z along the hole axis, the tool's +X (the camera's side of the hand)
    within max_dev_deg of `toward` (projected across the axis) - the marker
    then stays in view beside the peg - at the yaw nearest R_now's within
    that range, so the wrist turns least."""
    z = np.asarray(axis, float) / np.linalg.norm(axis)
    t = np.asarray(toward, float) - z * float(np.asarray(toward, float) @ z)
    if np.linalg.norm(t) < 1e-9:
        return tool_rotation(axis, R_now)
    e1 = t / np.linalg.norm(t)
    e2 = np.cross(z, e1)
    x_now = R_now[:, 0] - z * float(R_now[:, 0] @ z)
    dev = math.atan2(float(x_now @ e2), float(x_now @ e1)) if np.linalg.norm(x_now) > 1e-9 else 0.0
    lim = math.radians(max_dev_deg)
    dev = max(-lim, min(lim, dev))
    x = math.cos(dev) * e1 + math.sin(dev) * e2
    return np.column_stack([x, np.cross(z, x), z])


def axial_lateral(dF, axis):
    """(axial, lateral) of a force change: axial along `axis` (positive =
    pressing into the hole), lateral = the magnitude across it."""
    dF = np.asarray(dF, float)
    a = float(dF @ axis)
    return a, float(np.linalg.norm(dF - a * np.asarray(axis, float)))


def spiral_length(pitch, radius):
    """Path length of an Archimedean spiral r = pitch * theta / 2pi out to radius."""
    b = pitch / (2.0 * math.pi)
    t = radius / b
    return 0.5 * b * (t * math.sqrt(1 + t * t) + math.asinh(t))


def spiral_point(s, pitch, radius):
    """(du, dv) at path length s along the spiral (clamped to its end)."""
    b = pitch / (2.0 * math.pi)
    s = min(max(s, 0.0), spiral_length(pitch, radius))
    lo, hi = 0.0, radius / b                     # theta, by bisection on the length
    for _ in range(60):
        mid = 0.5 * (lo + hi)
        if 0.5 * b * (mid * math.sqrt(1 + mid * mid) + math.asinh(mid)) < s:
            lo = mid
        else:
            hi = mid
    th = 0.5 * (lo + hi)
    return b * th * math.cos(th), b * th * math.sin(th)


@dataclass
class Command:
    eq: np.ndarray          # equilibrium position for the tip, base frame
    phase: str
    outcome: str = ''       # set once the run has ended
    note: str = ''


class Inserter:
    """APPROACH is grip_node's (a glide to `top - axis * approach_m`).
    From there: DESCEND -> (SEARCH -> DESCEND)* -> an outcome."""

    def __init__(self, top, axis, depth_m, params=InsertParams()):
        self.p = params
        self.top = np.asarray(top, float)
        self.a, self.u, self.v = hole_frame(axis)
        self.depth = float(depth_m)
        self.phase = 'descend'
        self.t0 = self.t_prev = None
        self.eq_d = None                        # equilibrium depth along the axis
        self.lat = None                         # equilibrium lateral (u, v), lead included
        self.goal = np.zeros(2)                 # where DESCEND re-centres the tip laterally
        self.top_ref = 0.0                      # the top face's depth (re-referenced by touch)
        self.contact_d = None                   # where the search started
        self.centre = None
        self.lead = np.zeros(2)                 # the search's lead (friction), m
        self.rot = 0.0                          # the spiral's rotation
        self.s = 0.0
        self.s_t = None                         # when the spiral last advanced
        self.searched = False
        self.prog_t = self.prog_d = None        # last progress along the axis
        self.full_t = None
        self.tip = None
        self.search_t0 = None
        self.events = []

    def tip_coords(self, tip):
        r = np.asarray(tip, float) - self.top
        return float(r @ self.a), np.array([r @ self.u, r @ self.v])

    def _eq(self):
        return self.top + self.a * self.eq_d + self.u * self.lat[0] + self.v * self.lat[1]

    def _spiral(self):
        """The tip's target on the (rotated) spiral, and its polar (r, theta)."""
        du, dv = spiral_point(self.s, self.p.spiral_pitch_m, self.p.spiral_radius_m)
        r, th = math.hypot(du, dv), math.atan2(dv, du) + self.rot
        if r < 1e-9:
            th = self.rot
        return self.centre + r * np.array([math.cos(th), math.sin(th)]), r, th

    def _end(self, outcome, note, tip):
        """Stop, with the equilibrium AT the tip: no spring left loaded."""
        self.phase = 'done'
        self.events.append((outcome, note))
        return Command(np.asarray(tip, float), 'done', outcome, note)

    def update(self, now, tip, dF):
        """One tick: the measured tip position (base frame) and the force
        change since the start. Returns the equilibrium to publish."""
        p = self.p
        if self.phase == 'done':
            raise RuntimeError('the insertion has ended')
        d, lat = self.tip_coords(tip)
        prev_tip, self.tip = self.tip, np.asarray(tip, float)
        if self.t0 is None:                     # start where the tip is: no jump
            self.t0 = self.t_prev = self.prog_t = now
            self.eq_d, self.lat, self.prog_d = d, lat.copy(), d
            self.lat_base, self.dlead = lat.copy(), np.zeros(2)
        dt = max(0.0, now - self.t_prev)
        self.t_prev = now
        speed = (float(np.linalg.norm(self.tip - prev_tip)) / dt
                 if prev_tip is not None and dt > 0 else 0.0)
        fast = speed > p.fast_mps               # force is not judged on a lurch
        axial, lateral = axial_lateral(dF, self.a)
        total = float(np.linalg.norm(dF))
        if total >= p.abort_n:
            return self._end(ABORT, f'{total:.1f} N (limit {p.abort_n:g} N)', tip)
        if lateral >= p.snag_n and not fast:
            return self._end(SNAG, f'{lateral:.1f} N sideways at {d*1000:.1f} mm deep', tip)
        if now - self.t0 > p.timeout_s:
            return self._end(ABORT, f'timeout after {p.timeout_s:g} s', tip)
        seat_d = self.top_ref + self.depth - p.seat_margin_m
        if d > self.top_ref + self.depth + p.overshoot_m:
            return self._end(ABORT, f'{d*1000:.0f} mm deep, deeper than the '
                                    f'{self.depth*1000:.0f} mm hole - the peg is not in it '
                                    '(is the block\'s marker turned? or the peg higher in the '
                                    'fingers than insert_grip_from_tip_m?)', tip)
        if d - self.prog_d > p.jam_progress_m:
            self.prog_t, self.prog_d = now, d
        still = now - self.prog_t
        stalled = still >= p.stall_s and self.eq_d - d >= p.stall_frac * p.lead_m
        blocked = (axial >= p.contact_n or stalled) and not fast
        how = f'{axial:.1f} N' + ('' if axial >= p.contact_n else ', stalled')
        if blocked and not self.searched and d < self.top_ref - p.top_tol_m:
            return self._end(ABORT, f'blocked {-d*1000:.0f} mm above the hole\'s top ({how}) - '
                                    'something in the way, or the block is higher than seen',
                             tip)

        if self.phase == 'descend':
            if blocked and d >= seat_d:
                return self._end(SEATED, f'{(d - self.top_ref)*1000:.1f} mm deep, {how}', tip)
            if blocked and not self.searched and d < self.top_ref + p.entry_m:
                # the top face or the chamfer (vision's height +-tol): search
                self.phase, self.contact_d = 'search', d
                self.search_t0 = now
                self.top_ref = d                # the top face, found by touch
                self.centre, self.s, self.searched = lat.copy(), 0.0, True
                self.s_t = now
                off = self.lat - lat                    # the friction offset so far: no jump
                self.lead = off.copy()
                self.events.append(('contact', f'on the top face at {d*1000:.1f} mm ({how})'))
            elif blocked and still >= p.jam_s:
                return self._end(JAM, f'stuck at {(d - self.top_ref)*1000:.1f} of '
                                      f'{self.depth*1000:.0f} mm, {how}', tip)
            if self.phase == 'descend':
                bottom = self.top_ref + self.depth + p.overshoot_m + p.lead_m
                self.eq_d = min(self.eq_d + p.descend_mps * dt, d + p.lead_m, bottom)
                step = self.goal - self.lat_base        # re-centre at search speed
                n = float(np.linalg.norm(step))
                if n > p.search_mps * dt:
                    step *= p.search_mps * dt / n
                self.lat_base = self.lat_base + step
                # Above the block, before any touch, drive the TIP onto the axis
                # (the approach leaves it up to grip_tol_m off, and the spring
                # alone cannot beat friction); from 1 mm above the top on, bleed
                # that lead out so it never fights the chamfer's guidance.
                if not self.searched and d < self.top_ref - p.drop_m and not fast:
                    err = self.goal - lat
                    if float(np.linalg.norm(err)) > 0.0002:
                        self.dlead = self.dlead + err * p.search_ki * dt
                    n = float(np.linalg.norm(self.dlead))
                    if n > p.search_lead_max_m:
                        self.dlead *= p.search_lead_max_m / n
                else:
                    n = float(np.linalg.norm(self.dlead))
                    if n > 0.0:
                        self.dlead *= max(0.0, n - p.search_bleed_mps * dt) / n
                self.lat = self.lat_base + self.dlead
                if d >= seat_d and self.eq_d >= bottom - 1e-6:   # full push, no bottom force
                    self.full_t = self.full_t if self.full_t is not None else now
                    if now - self.full_t >= p.settle_s:
                        return self._end(SEATED_NO_FORCE,
                                         f'{(d - self.top_ref)*1000:.1f} mm deep without '
                                         f'{p.contact_n:g} N - check the peg is in', tip)
                else:
                    self.full_t = None
                return Command(self._eq(), 'descend')

        # search: push lightly and drive the TIP round the spiral
        if d > self.contact_d + p.drop_m:
            self.phase = 'descend'
            self.lat = lat.copy()                       # no lateral lead left: follow the bore
            self.goal = lat.copy()
            self.lat_base, self.dlead = lat.copy(), np.zeros(2)
            self.prog_t, self.prog_d = now, d
            self.events.append(('drop-in', f'after {self.s*1000:.0f} mm of spiral'))
            self.eq_d = min(d + p.lead_m, self.top_ref + self.depth + p.overshoot_m + p.lead_m)
            return Command(self._eq(), 'descend')
        if now - self.search_t0 > p.search_timeout_s:
            return self._end(MISS, f'no drop-in after {p.search_timeout_s:g} s of search '
                                   f'({self.s*1000:.0f} mm of spiral) - stick-slip?', tip)
        target, r, th = self._spiral()
        if fast:                                # a lurch: bleed the lead (at a bounded rate)
            n = float(np.linalg.norm(self.lead))
            if n > 0.0:
                self.lead *= max(0.0, n - p.search_bleed_mps * dt) / n
        if float(np.linalg.norm(target - lat)) < p.search_follow_m:     # the tip keeps up
            self.s += p.search_mps * dt
            self.s_t = now
            if self.s >= spiral_length(p.spiral_pitch_m, p.spiral_radius_m):
                return self._end(MISS, f'no drop-in within {p.spiral_radius_m*1000:.0f} mm',
                                 tip)
            target, r, th = self._spiral()
        elif now - self.s_t > p.search_stuck_s:
            return self._end(MISS, f'the tip does not follow the search ({self.s*1000:.0f} mm '
                                   f'of spiral, lead {np.linalg.norm(self.lead)*1000:.0f} mm) - '
                                   'friction or a snag', tip)
        err = target - lat
        if float(np.linalg.norm(err)) > 0.0002 and not fast:
            self.lead = self.lead + err * p.search_ki * dt
        n = float(np.linalg.norm(self.lead))
        if n > p.search_lead_max_m:
            self.lead *= p.search_lead_max_m / n
        self.lat = target + self.lead
        self.eq_d = min(self.contact_d, d) + p.lead_m
        return Command(self._eq(), 'search')


class Extractor:
    """Pull the peg back out along the axis to the approach height, the pull
    bounded like the push (lead), ended (relaxed) if it stalls, times out or
    goes over abort_n."""

    def __init__(self, top, axis, params=InsertParams()):
        self.p = params
        self.top = np.asarray(top, float)
        self.a, _, _ = hole_frame(axis)
        self.eq_d = None
        self.t0 = self.t_prev = self.prog_t = self.prog_d = None
        self.done = False

    def update(self, now, tip, dF):
        p = self.p
        r = np.asarray(tip, float) - self.top
        d = float(r @ self.a)
        lat = r - self.a * d
        if self.eq_d is None:
            self.eq_d = d
            self.t0 = self.t_prev = self.prog_t = now
            self.prog_d = d
        dt = max(0.0, now - self.t_prev)
        self.t_prev = now
        total = float(np.linalg.norm(dF))
        if total >= p.abort_n:
            self.done = True
            return Command(np.asarray(tip, float), 'done', ABORT,
                           f'{total:.1f} N pulling out (limit {p.abort_n:g} N)')
        if d <= -p.approach_m + 0.002:
            self.done = True
            return Command(self.top + lat - self.a * p.approach_m, 'done', 'out', '')
        if self.prog_d - d > p.jam_progress_m:
            self.prog_t, self.prog_d = now, d
        pulling = d - self.eq_d >= p.stall_frac * p.extract_lead_m
        if ((pulling and now - self.prog_t >= p.extract_stall_s)
                or now - self.t0 > p.extract_timeout_s):
            self.done = True
            return Command(np.asarray(tip, float), 'done', 'stuck',
                           f'the peg does not come out ({d*1000:.1f} mm deep) - relaxed')
        # The goal is the approach height; the equilibrium may run up to the
        # lead past it, so friction (which keeps the tip F/k short) cannot
        # strand the tip just below it.
        self.eq_d = max(self.eq_d - p.extract_mps * dt, d - p.extract_lead_m,
                        -p.approach_m - p.extract_lead_m)
        return Command(self.top + lat + self.a * self.eq_d, 'extract')
