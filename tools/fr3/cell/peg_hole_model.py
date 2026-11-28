"""A quasi-static peg-in-hole contact model for the tests and the mock cell.

The peg tip follows the impedance equilibrium like a spring (k_lat across,
k_ax along the hole axis) except where the block stops it. The block, in the
hole's frame (depth positive INTO the hole, lateral offset r from the axis):

    r >= r_out          the flat top face: depth <= 0
    r_in < r < r_out    the entry chamfer (45 deg, hole and tip chamfers
                        together): depth <= r_out - r
    r <= r_in           inside: depth <= hole depth (the bottom)

with r_in = clearance / 2 (the peg's axis may wander that far) and r_out =
r_in + hole chamfer + tip chamfer. Frictionless, and path-dependent like
the real thing: on the flat top face nothing pushes the peg sideways (it
stays under the equilibrium); on the chamfer the cone slides it toward the
axis as far as the lateral spring lets it; once in the bore the wall holds
it there.

Joint friction (friction_n, the arm's Cartesian breakaway): the arm only
moves once the spring pulls harder than that, so its free position lags the
equilibrium by up to friction_n / k per axis. The block then constrains that
free position, and the returned force is only the block's reaction - what
the FR3 reports (the ARM's force on the world, see insert_logic): its
link-side torque sensors see the contact, not the friction inside the joints.
"""

import numpy as np


class PegHole:
    def __init__(self, top, axis, clearance_m, depth_m, chamfer_m=0.002,
                 tip_chamfer_m=0.001, centre_offset=(0.0, 0.0)):
        from insert_logic import hole_frame
        self.top = np.asarray(top, float)
        self.a, self.u, self.v = hole_frame(axis)
        self.r_in = clearance_m / 2.0
        self.r_out = self.r_in + chamfer_m + tip_chamfer_m
        self.depth = depth_m
        # where the hole really is, against where the robot thinks (vision error)
        self.c = np.asarray(centre_offset, float)
        self.prev_d = -1.0                                     # the tip's last depth
        self.free = None                                       # (d, lateral): friction-lagged

    def allowed(self, r):
        if r >= self.r_out:
            return 0.0
        if r > self.r_in:
            return self.r_out - r
        return self.depth

    def settle(self, eq, k_lat, k_ax, friction_n=0.0, n=400):
        """The tip position and the force for an equilibrium (base frame)."""
        q = np.asarray(eq, float) - self.top
        d_eq = float(q @ self.a)
        e = np.array([q @ self.u, q @ self.v]) - self.c        # from the real hole axis
        if self.free is None:
            self.free = [d_eq, e.copy()]
        fd, fl = self.free                                     # the friction deadband
        if abs(d_eq - fd) * k_ax > friction_n:
            fd = d_eq - np.sign(d_eq - fd) * friction_n / k_ax
        gap = float(np.linalg.norm(e - fl))
        if gap * k_lat > friction_n:
            fl = e - (e - fl) / gap * friction_n / k_lat
        self.free = [fd, fl]
        d_eq, e = fd, fl.copy()                               # the block acts on the free pose
        dist = float(np.linalg.norm(e))
        best = None
        # The minimum lies on the segment from the hole axis to the
        # equilibrium's lateral position (the constraint is radial).
        direction = e / dist if dist > 1e-12 else np.array([1.0, 0.0])
        for r in np.linspace(0.0, dist, n) if dist > 1e-12 else [0.0]:
            d = min(d_eq, self.allowed(r))
            E = k_lat * (dist - r) ** 2 + k_ax * (d_eq - d) ** 2
            if best is None or E < best[0]:
                best = (E, r, d)
        _, r, d = best
        if self.prev_d > self.r_out - self.r_in + 1e-6:        # in the bore: the wall
            r, d = min(dist, self.r_in), min(d_eq, self.depth)
        elif dist >= self.r_out:                               # over the flat top
            r, d = dist, min(d_eq, 0.0)
        self.prev_d = d
        lat = self.c + direction * r
        tip = self.top + self.a * d + self.u * lat[0] + self.v * lat[1]
        force = (self.top + self.a * d_eq + self.u * (e[0] + self.c[0])
                 + self.v * (e[1] + self.c[1])) - tip            # the block's reaction only
        force = (self.a * (force @ self.a) * k_ax
                 + (force - self.a * (force @ self.a)) * k_lat)
        return tip, force
