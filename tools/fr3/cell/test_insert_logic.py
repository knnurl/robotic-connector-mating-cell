"""insert_logic against the quasi-static peg_hole_model: every outcome, the
push bound, the spiral, and the force sign measured on the arm."""

import math

import numpy as np
import pytest

import insert_logic as IL
from peg_hole_model import PegHole

K_LAT, K_AX = 400.0, 800.0              # the plan's insert gain profile
TOP = np.array([0.45, 0.05, 0.20])      # the hole's top centre, base frame
AXIS = np.array([0.0, 0.0, -1.0])       # straight down
DEPTH = 0.025
P = IL.InsertParams()


FRICTION_N = 6.5                        # tracking_law's Cartesian breakaway


def run(model, params=P, noise_n=0.5, inject=None, depth=DEPTH, seed=0, max_s=200.0,
        friction_n=0.0):
    """Drive the Inserter at 50 Hz from the approach pose; return the final
    Command, the inserter and the largest axial force seen."""
    rng = np.random.default_rng(seed)
    ins = IL.Inserter(TOP, AXIS, depth, params)
    eq = TOP - ins.a * params.approach_m
    t, peak = 0.0, 0.0
    while t < max_s:
        tip, force = model.settle(eq, K_LAT, K_AX, friction_n)
        dF = force + rng.normal(0.0, noise_n, 3)
        if inject is not None:
            dF = dF + inject(t, tip)
        peak = max(peak, float(force @ ins.a))
        cmd = ins.update(t, tip, dF)
        if cmd.outcome:
            return cmd, ins, peak
        eq = cmd.eq
        t += 0.02
    raise AssertionError('no outcome')


def hole(offset_mm=(0.0, 0.0), clearance=0.0005, depth=DEPTH, top_mm=0.0):
    """The real hole: offset across the axis (vision's lateral error) and its
    top top_mm deeper along the axis than the robot thinks (height error)."""
    return PegHole(TOP + AXIS * top_mm / 1000.0, AXIS, clearance, depth,
                   centre_offset=np.array(offset_mm) / 1000.0)


def test_the_force_sign_measured_on_the_arm():
    """PLACE AT B, 2026-09-30: tool Z down, contact changed F_ext by
    (1.4, -1.0, -5.8) N - the arm's push on B, so axial is positive."""
    axial, lateral = IL.axial_lateral(np.array([1.4, -1.0, -5.8]), AXIS)
    assert axial == pytest.approx(5.8) and lateral == pytest.approx(math.hypot(1.4, 1.0))


def test_the_spiral():
    L = IL.spiral_length(P.spiral_pitch_m, P.spiral_radius_m)
    pts = np.array([IL.spiral_point(s, P.spiral_pitch_m, P.spiral_radius_m)
                    for s in np.linspace(0.0, L, 4000)])
    steps = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    assert steps.sum() == pytest.approx(L, rel=1e-3)               # the length is the path's
    assert np.linalg.norm(pts[-1]) == pytest.approx(P.spiral_radius_m, rel=1e-6)
    assert np.linalg.norm(pts, axis=1).max() <= P.spiral_radius_m + 1e-9
    r = np.linalg.norm(pts, axis=1)                                # turns pitch apart
    th = np.unwrap(np.arctan2(pts[:, 1], pts[:, 0]))
    assert np.allclose(r[1:], th[1:] * P.spiral_pitch_m / (2 * math.pi), atol=1e-6)


@pytest.mark.parametrize('offset', [(0.0, 0.0), (1.0, 0.0), (0.0, -2.0), (1.5, 1.5)])
def test_seats_straight_in_or_off_the_chamfer(offset):
    cmd, ins, peak = run(hole(offset))
    assert cmd.outcome == IL.SEATED, (cmd.note, ins.events)
    assert not any(e[0] == 'contact' for e in ins.events)        # no search needed


@pytest.mark.parametrize('offset', [(3.8, 0.0), (0.0, 5.0), (-3.0, -3.0)])
def test_a_miss_on_the_top_face_is_found_by_the_spiral(offset):
    cmd, ins, peak = run(hole(offset))
    assert cmd.outcome == IL.SEATED, (cmd.note, ins.events)
    names = [e[0] for e in ins.events]
    assert names.index('contact') < names.index('drop-in')


def test_beyond_the_search_radius_is_a_miss_and_relaxes():
    cmd, ins, peak = run(hole((9.0, 0.0)))
    assert cmd.outcome == IL.MISS
    tip, _ = hole((9.0, 0.0)).settle(cmd.eq, K_LAT, K_AX)
    assert np.allclose(cmd.eq, tip, atol=1e-6)                    # the spring is relaxed


def test_blocked_inside_the_hole_is_a_jam():
    cmd, ins, _ = run(hole(depth=0.010))                         # stops 15 mm short
    assert cmd.outcome == IL.JAM and '10.' in cmd.note


def test_deeper_than_the_hole_is_not_in_the_hole():
    """A marker stuck on turned 180 deg sends the peg down beside the block,
    onto the box 35 mm below the top: abort, never a seat."""
    cmd, ins, _ = run(hole(clearance=0.05, depth=0.035))
    assert cmd.outcome == IL.ABORT and 'deeper than' in cmd.note


def test_a_sideways_load_is_a_snag_and_a_big_one_aborts():
    cmd, _, _ = run(hole(), inject=lambda t, tip: np.array([12.0, 0, 0]) * (t > 1.0))
    assert cmd.outcome == IL.SNAG
    cmd, _, _ = run(hole(), inject=lambda t, tip: np.array([0, 0, -25.0]) * (t > 1.0))
    assert cmd.outcome == IL.ABORT


@pytest.mark.parametrize('offset', [(0.0, 0.0), (3.8, 0.0), (9.0, 0.0)])
def test_the_push_never_exceeds_the_lead_bound(offset):
    _, _, peak = run(hole(offset), noise_n=0.0)
    assert peak <= K_AX * P.lead_m + 1e-6                          # 8 N at 800 N/m


def test_free_descent_noise_is_not_contact():
    """The measured worst free-motion window (4.6 N) stays under 6 N; at a
    normal 0.9 N p95 nothing is called before the block is reached."""
    cmd, ins, _ = run(hole(), noise_n=0.9, seed=3)
    assert cmd.outcome == IL.SEATED and not any(e[0] == 'contact' for e in ins.events)


def test_the_equilibrium_moves_no_faster_than_asked():
    ins = IL.Inserter(TOP, AXIS, DEPTH)
    model = hole()
    eq, prev, t = TOP - ins.a * P.approach_m, None, 0.0
    for _ in range(300):
        tip, force = model.settle(eq, K_LAT, K_AX)
        cmd = ins.update(t, tip, force)
        if cmd.outcome:
            break
        if prev is not None:
            assert np.linalg.norm(cmd.eq - prev) <= max(P.descend_mps, P.search_mps) * 0.02 + 1e-9
        prev, eq, t = cmd.eq, cmd.eq, t + 0.02


def test_extract_pulls_out_to_the_approach_height():
    model = hole()
    cmd, ins, _ = run(model)
    ex = IL.Extractor(TOP, AXIS)
    eq, t = cmd.eq, 0.0
    for _ in range(5000):
        tip, force = model.settle(eq, K_LAT, K_AX)
        c = ex.update(t, tip, force)
        if c.outcome:
            break
        eq, t = c.eq, t + 0.02
    assert c.outcome == 'out'
    assert float((c.eq - TOP) @ ins.a) == pytest.approx(-P.approach_m)


def test_the_kit_the_params_and_the_mock_agree():
    """One geometry: the CAD's kit_frames.yaml, fr3_params.yaml, grip_node's
    defaults and the mock cell; the thresholds against the controller."""
    import pathlib
    import yaml
    src = pathlib.Path(__file__).resolve().parents[3]
    kit = yaml.safe_load((src / 'hardware/insertion_kit/out/kit_frames.yaml').read_text())
    prm = yaml.safe_load((src / 'tools/fr3/fr3_params.yaml').read_text())['/**']['ros__parameters']
    holes = [v / 1000.0 for h in kit['holes'] for v in h['T_marker_hole']['xyz_mm']]
    assert prm['insert_holes_marker_m'] == pytest.approx(holes)
    assert prm['insert_hole_depth_m'] == pytest.approx(kit['holes'][0]['depth_mm'] / 1000.0)
    assert prm['insert_peg_diameter_m'] == pytest.approx(kit['peg']['diameter_mm'] / 1000.0)
    import logic
    assert logic.INSERT_TARGET_MAX_AGE_S == pytest.approx(prm['insert_target_max_age_s'])
    import grip_node                              # (the mock reads fr3_params itself)
    for k, v in grip_node.DEFAULTS.items():
        if k.startswith('insert_'):
            assert prm[k] == pytest.approx(v), k
    ctrl = yaml.safe_load((src / 'fr3_mating_controllers/config/cartesian_impedance_stroke.yaml')
                          .read_text())['cartesian_impedance_stroke_controller']['ros__parameters']
    k_ax = prm['insert_k_pos_tool'][2]
    assert prm['insert_abort_n'] < ctrl['max_force_n']           # stop before the cap
    assert prm['insert_contact_n'] > 4.6                         # the worst free-motion window
    assert prm['insert_contact_n'] < k_ax * prm['insert_lead_m'] < prm['insert_abort_n']


def test_every_outcome_relaxes_the_spring():
    """The seat included: the operator's gains come back on an equilibrium AT
    the tip, never on one still pushing into the bottom."""
    for model, kw in ((hole(), {}), (hole((9.0, 0.0)), {}), (hole(depth=0.010), {}),
                      (hole(), {'inject': lambda t, tip: np.array([0, 0, -25.0]) * (t > 1)})):
        cmd, ins, _ = run(model, **kw)
        assert np.allclose(cmd.eq, ins.tip), cmd.outcome


@pytest.mark.parametrize('offset', [(0.0, 0.0), (3.8, 0.0), (-2.5, 3.0)])
def test_with_the_arms_friction(offset):
    """6.5 N breakaway: the descent stalls short of 6 N on the top face (the
    stall counts as contact) and the spiral still moves the tip (its lead)."""
    cmd, ins, _ = run(hole(offset), friction_n=FRICTION_N)
    assert cmd.outcome == IL.SEATED, (cmd.note, ins.events)


def test_without_the_search_lead_friction_defeats_the_spiral():
    import dataclasses
    weak = dataclasses.replace(P, search_ki=0.0)
    cmd, ins, _ = run(hole((3.8, 0.0)), params=weak, friction_n=FRICTION_N)
    assert cmd.outcome == IL.MISS and 'does not follow' in cmd.note


@pytest.mark.parametrize('top_mm', [-2.5, 2.5])
def test_vision_height_error_does_not_make_a_jam(top_mm):
    for offset in ((0.0, 0.0), (3.8, 0.0)):
        cmd, ins, _ = run(hole(offset, top_mm=top_mm), friction_n=FRICTION_N)
        assert cmd.outcome == IL.SEATED, (top_mm, offset, cmd.note, ins.events)


def test_extract_that_cannot_pull_the_peg_out_stops_relaxed():
    model = hole()
    cmd, ins, _ = run(model)
    ex = IL.Extractor(TOP, AXIS)
    eq, t = cmd.eq, 0.0
    for _ in range(5000):
        tip, force = model.settle(eq, K_LAT, K_AX, friction_n=30.0)   # stuck fast
        c = ex.update(t, tip, force)
        if c.outcome:
            break
        eq, t = c.eq, t + 0.02
    assert c.outcome == 'stuck' and np.allclose(c.eq, tip)
    assert t < P.extract_stall_s + 2.0


def test_the_search_lead_grows_no_faster_than_its_integrator():
    """The spiral's friction lead: the equilibrium moves sideways no faster
    than the integrator on a ~1-3 mm error plus the spiral's own speed."""
    ins = IL.Inserter(TOP, AXIS, DEPTH)
    model = hole((3.8, 0.0))
    eq, prev, t, worst = TOP - ins.a * P.approach_m, None, 0.0, 0.0
    for _ in range(20000):
        tip, force = model.settle(eq, K_LAT, K_AX, FRICTION_N)
        cmd = ins.update(t, tip, force)
        if cmd.outcome:
            break
        if prev is not None and cmd.phase == 'search':
            worst = max(worst, float(np.linalg.norm(cmd.eq - prev)) / 0.02)
        prev, eq, t = cmd.eq, cmd.eq, t + 0.02
    bound = max(P.search_ki * (P.search_follow_m + 0.002), P.search_bleed_mps) + P.search_mps
    assert cmd.outcome == IL.SEATED and 0.0 < worst <= bound, (worst, bound)


@pytest.mark.parametrize('start_mm', [(2.8, 0.0), (0.0, -2.5), (2.0, 2.0), (-4.0, 3.0)])
def test_the_descent_centres_the_tip_before_the_block(start_mm):
    """The approach stops up to insert_approach_tol_m (3 mm, plus a refine shift
    below it) off the axis, and the spring alone does not beat 6.5 N of
    friction: the descent drives the tip onto the axis above the block, so a
    centred hole is entered straight, no search."""
    model = hole()
    ins = IL.Inserter(TOP, AXIS, DEPTH)
    eq = TOP - ins.a * P.approach_m + (ins.u * start_mm[0] + ins.v * start_mm[1]) / 1000.0
    t = 0.0
    while t < 200:
        tip, force = model.settle(eq, K_LAT, K_AX, FRICTION_N)
        cmd = ins.update(t, tip, force)
        if cmd.outcome:
            break
        eq, t = cmd.eq, t + 0.02
    assert cmd.outcome == IL.SEATED and not any(e[0] == 'contact' for e in ins.events), \
        (cmd.note, ins.events)
