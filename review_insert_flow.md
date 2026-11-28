# Review (in progress): INSERT control flow, state, operator path

Status: PAUSED partway by the coordinator. No code was edited, and no processes
were started (insert_smoke.py and pytest were NOT run).

## Findings so far

1. **BLOCKER: after SEATED, the push is held at the operator's stiffness.**
   Where: grip_node.py:632-636 with insert_logic.py:142.
   Scenario: on SEATED, `_end` returns `eq = self._eq()`. That is the
   descend equilibrium, up to `lead_m` = 10 mm below the measured tip, and
   seating requires axial >= 6 N, so the offset is at least ~7.5 mm at
   800 N/m. run_peg publishes that equilibrium, then `finally:
   restore_gains(snapshot)` puts back the operator's k_z, which can be up to
   3000 N/m (GAIN_LIMITS). On success `_run` does not call hold(). So the arm
   keeps pressing the peg into the hole bottom at k_z_op x 7.5-10 mm, which
   is 22-30 N at 3000 N/m (the controller caps at 30 N; reflex at 40 N). It
   stays that way indefinitely while "inserted": during RELEASE PEG, during
   operator idle time, and so on.
   Knock-on: EXTRACT sets the insert gains and samples `f0` right after
   (grip_node.py:646, 700). If f0 still holds the old push and the
   Extractor then relaxes it (eq_d = d), |dF| can reach 20 N, which is a
   spurious ABORT.
   The smoke test cannot see this: the mock's default k_z (800) equals the
   insert k_z (800).
   Fix: on SEATED, publish a relaxed equilibrium (the tip plus a small
   preload, or the measured pose) BEFORE restoring the gains, and make the
   smoke test's operator k_z differ from 800 and check |F| after INSERT.

2. **BLOCKER: PAUSE and "stop after current move" do not stop INSERT/EXTRACT, and both say they did.**
   Where: actions.py:519 (pause), actions.py:563 (stop_after).
   Scenario: both check `self.busy in ('grip', 'place', 'place_b')`, but the
   peg actions run with busy = 'insert' / 'extract' / 'grasp_peg' /
   'release_peg' (cell.py:129-131 via `c.run(name, ...)`).
   - PAUSE during INSERT falls through to `pin()`. It publishes the
     equilibrium at the arm and says "equilibrium pinned where the arm is".
     grip_node overwrites that within 20 ms and the insertion continues.
   - stop_after sets abort, cancels MoveIt and says "STOP (graceful)...",
     while grip_node keeps going.
   Fix: include the four peg names in both tuples, or better test
   `s.grip.get('state') == 'busy'` / a GRIP_SEQUENCES constant. Add a test
   that PAUSE during busy='insert' calls grip_stop.

3. **SHOULD: the order on STOP mid-descend/search: gains are restored before hold().**
   Where: grip_node.py:632-633 vs 377-378.
   Scenario: Stopped is raised in run_peg while the last published
   equilibrium is up to 10 mm into the block. The `finally` restores the
   operator's (possibly stiff) gains first. Only afterwards does `_run`'s
   `except Stopped` call hold(). For the set_gains round trip (up to 2 s on a
   timeout) plus the slew time (50 mm/s), the stiff spring acts on the deep
   equilibrium.
   On the race: the panel's stop_now pin (actions.py ~503) is published from
   a thread after the fire-and-forget grip_stop. One more run_peg publish
   can land after the panel's pin, because the loop checks `_stop` before
   it publishes. grip_node's hold() is the last publish, after
   restore_gains. Both go "where the arm is", so the final state is right,
   but the transient is not.
   Fix: in insert/extract, catch Stopped/Failed around run_peg, call
   `self.hold()` first, then restore the gains (or hold() at the top of the
   finally).

4. **SHOULD: a gain restore that fails is not visible to the operator, and it strands the state.**
   Where: grip_node.py:685-692, 632-636.
   Scenarios:
   - (a) If restore_gains raises inside the `finally` after a SEATED, the
     Failed replaces the success. `self.inserted` is never set, so EXTRACT is
     disabled and INSERT is re-enabled with the peg in the hole (see 6).
   - (b) The panel message reads "insert refused/failed: the controller
     refused the gains: no answer". It does not say that the soft insert
     gains (400/400/800) are STILL IN FORCE; that appears only in the node
     log.
   - (c) set_gains has a 2 s timeout. A late success makes the node think
     the gains were not applied (start of insert: no restore attempted,
     because set_gains is outside the try).
   Fix: set `inserted` before the restore. Put "INSERT GAINS STILL ACTIVE -
   APPLY GAINS" in the result message and the status. Move set_gains inside
   the try so a timed-out apply is still followed by a restore.

5. **SHOULD: no motion is gated on peg/inserted except GRIP.**
   Where: logic.py:424 (track), 400 (hold_here), setpoint +/-, 460
   (release -> arm controller, then GOTO/ALIGN under position control).
   Scenario: with the peg seated or jammed in the clamped block, TRACK,
   SETPOINT +/- or RELEASE + GOTO home stay enabled and would drag the
   constrained peg sideways or upward. Under position control that runs
   into the collision reflex, and the printed block or peg would break
   first.
   Fix: refuse TRACK, SETPOINT and GOTO/ALIGN (and warn on RELEASE) while
   `inserted == 'true'`, or while a "peg in the block" flag is set (see 6).

6. **SHOULD: a non-seated end leaves the peg possibly in the hole, with no EXTRACT and INSERT re-enabled.**
   Where: grip_node.py:634-638.
   Scenario: JAM (stuck 5-23 mm deep), SNAG or ABORT mid-hole, or a STOP
   during the descend, leaves `inserted = None`. EXTRACT is disabled. INSERT
   is enabled again (peg true, not inserted). A second INSERT's approach is a
   `move_to` at grip_travel_mps (40 mm/s) from the measured pose straight to
   30 mm above the selected hole. If the operator changed the hole combo,
   that is a diagonal move with the peg in the hole, guarded only by the
   10 N 'hold' contact check.
   Fix: set `self.inserted` (or a `peg_in_block` state with top/axis)
   whenever the tip depth at the end is > 0. Allow EXTRACT then, and refuse
   INSERT until EXTRACT succeeds or RELEASE PEG.

7. **SHOULD: EXTRACT has no timeout or no-progress end.**
   Where: insert_logic.py:225-243.
   Scenario: a peg held by friction plus the arm's ~6.5 N breakaway does not
   move under k_z x extract_lead = 8 N. The Extractor loops forever below
   abort_n. grip_node stays busy with the soft gains in force. The panel
   times out after 240 s (INSERT_CALL_TIMEOUT_S) with "may still be moving
   the arm; press STOP NOW".
   Fix: give the Extractor `timeout_s` and a no-progress (jam-like) end
   that relaxes.

8. **SHOULD: state lost on a grip_node restart, or on STOP during GRASP PEG.**
   Where: grip_node.py:166-167, 539-546.
   Scenarios:
   - (a) A restart leaves peg = False / inserted = None while the Hand still
     holds the peg. GRIP is then enabled and its first step opens the Hand,
     dropping the peg. With the peg in a hole, GRIP's approach is a straight
     move_to with contact=None from fingers straddling the protruding peg.
     RELEASE PEG is disabled, so the only way to open the Hand from the
     panel is GRASP PEG then RELEASE PEG, or GRIP.
   - (b) A STOP or a gripper timeout during grasp_peg cancels the grasp
     mid-close. The Hand may be on the peg, yet peg = False. grip() handles
     this by assuming "holding" before the grasp; grasp_peg does not.
   - (c) After a restart with the peg seated, GRASP PEG gives peg = True
     with inserted = None, so INSERT is enabled with the peg in the hole
     (see 6).
   The direction is safe for INSERT (it needs peg), but it is unsafe for
   GRIP.
   Fix: set peg = True (or 'unknown') before the grasp step, as grip() does.
   At startup, read /franka_gripper/joint_states: a width within 20 mm +/-
   epsilon means peg 'unknown', so refuse GRIP/INSERT and enable RELEASE
   PEG.

9. **SHOULD: run_peg's equilibrium is not checked against the Z floor or the box.**
   Where: grip_node.py:715, 620-621.
   Scenario: check_target covers only 'approach' and 'seated'. The descend
   equilibrium goes to depth + lead_m, 10 mm below 'seated', and the spiral
   goes +/-4 mm. run_peg publishes without `G.clamp_to_limits` (move_to
   clamps; run_peg does not). A Z floor set within 10 mm under the seated
   pose is crossed by the commanded equilibrium.
   Fix: check_target on seated - axis * lead_m and the spiral extents, or
   clamp in run_peg.

10. **SHOULD: the move_to friction lead is dropped at the handoff to run_peg.**
    Where: grip_node.py:629-631, 700.
    Scenario: at insert gains (400 N/m lateral) move_to's lead cap is
    15/400 = 37 mm and the friction deadband is 16 mm. The Inserter starts
    with eq = the approach point with no lead, while f0 is sampled at that
    instant. The friction-held tip can sit several mm off the equilibrium,
    which shifts the spiral centre against the real tip. The change in
    friction direction can also show up as lateral dF; snag is 10 N.
    INCOMPLETE: not checked against data. Verify on the arm in step 4a
    ("search in the air").
    Fix: settle (or wait for the arm to be still) at the approach with the
    lead released before sampling f0.

11. **SHOULD: GRASP PEG and RELEASE PEG enable rules.**
    Where: logic.py:446, 456.
    Scenario: no `idle` / `state` / `not trk` rules. GRASP PEG (the operator's
    hand at the fingers) is enabled while TRACK or a setpoint glide moves the
    arm. RELEASE PEG is enabled while INSERT runs (grip_node refuses with
    "a grip or place is already running", which is the wrong wording at
    grip_node.py:351).
    Also, grip_node's release_peg (grip_node.py:548) has no checks. A direct
    call while holding a cube opens the Hand and leaves `holding` set.
    Fix: GRASP PEG requires idle and not trk, and the grip state not busy.
    release_peg refuses when `self.holding`. Generalise the busy message.

12. **NIT: operator messages.**
    - actions.py:1460 gives "INSERT hole 1 (0.5 mm)... STOP NOW holds where
      the arm is", with no separator.
    - view.py:1584 `_render_grip` never shows "holding the peg" or "peg in
      hole N". It also says "B at (...) seen" when the target is the hole
      block.
    - Nothing tells the operator whether the target marker is id 3. If the
      cell was launched with B's id, INSERT goes to B plus the hole offsets.
      That ends bounded (MISS), but confusingly.

13. **Test gaps (insert_smoke.py).**
    - "STOP NOW mid-insert" fires at a fixed 4.0 s, probably during the
      approach glide, not during descend/search. It does not check the last
      equilibrium or force after the stop.
    - No MISS, SNAG or JAM end-to-end, although the plan's Verification 2
      lists them.
    - No gain-restore-failure path.
    - The push check uses axial only, sampled every 5th tick.
    - The panel path is not exercised. The smoke uses SetParameters
      directly, not Cell.peg's set_grip_params with `insert_hole` and the
      box.
    - The mock grasp always succeeds (grasp_peg failure is untested), and
      the mock is frictionless (finding 10 is untestable there).
    - The mock operator k_z equals the insert k_z (this hides finding 1).

## Checked and sound
- `_run` lock and STOP grace: `_busy` is non-blocking, the grace refuses a
  start within 1 s of ~/stop, `_stop` is cleared only after the grace check,
  and the log is closed in every path.
- STOP during set_gains at the start of insert: the next step() raises
  Stopped, and the finally restores the gains. refine_hole checks `_stop`
  in its wait loop.
- Non-seated outcomes publish eq = the measured tip (relax) BEFORE the
  restore, then `_run` holds. The order is right there; only SEATED and
  Stopped are wrong.
- `insert_hole` is a double end to end: the yaml says 1.0, DEFAULTS say 1.0,
  the panel sends `float(...)`, and the combo default matches the Params
  default (not persisted, so no mismatch).
- The INSERT enable rule includes torque (idle, fresh state, no robot error,
  impedance active, not floating, not tracking, grip_node not busy) plus
  MOVE mode, so FLOAT, TRACK, position control, stale state and reflex all
  disable it. The panel's hole-age rule matches insert_target_max_age_s
  (120 s).
- GRIP refuses with the peg held (node and panel). PLACE and PLACE AT B need
  `holding`, and grasp_peg refuses while holding, so cube and peg exclude
  each other.
- The smoke test does verify that the search ran ('contact' and 'drop-in'
  events) and that the k_pos_tool + damping_ratio gains came back (the mock's
  operator xy 150 differs from the insert xy 400).

## Not yet checked
- Running pytest (test_cell_logic, test_insert_logic) and insert_smoke.py.
- Whether test_cell_logic/test_cell_pins cover the four new enable rules.
  The grep found no 'insert'/'peg' in either file (to confirm).
- The INSERT_TARGET_MAX_AGE_S pin test claimed in logic.py:41.
- The panel's watchdogs during a grip_node sequence (reflex or user-stop
  mid-INSERT, driver restart: state() goes stale, so hold() silently
  publishes nothing).
- Whether franka_gripper homes on restart (it would drop the peg).
- view.py button wiring and the busy-pending rendering for the new names.

## Round 2 (after fixes)

Tests run (2026-10-21):
- `pytest -q` on test_cell_logic, test_insert_logic, test_cell_pins, test_cell_gate and test_grip_logic: 211 passed.
- insert_smoke.py: 32/32 passed. Afterwards no mock_cell or grip_node process was left running.

### Verdicts on the round-1 findings

| # | Verdict | Evidence |
|---|---|---|
| 1 SEATED push held at operator k | **FIXED** | `finish_peg` (grip_node.py:723) runs relax(), then mark, then the gain restore on every exit. Smoke, with operator k_z 1500: "seated: the spring relaxed (equilibrium at the arm) 0.00 mm". |
| 2 PAUSE / stop-after ignore the peg sequences | **FIXED** | `GRIP_SEQUENCES` is used at actions.py:524 and 568. Tested by test_pause_and_stop_after_know_the_peg_sequences. |
| 3 gains restored before hold on STOP | **FIXED** | relax() comes before set_gains. Smoke: "stopped mid-search: spring relaxed 0.00 mm, gains back". The last publish by grip_node and the panel's pin are both "at the arm". |
| 4 restore failure hidden / state stranded | **FIXED** (NIT left, see N6) | mark_peg_in_block runs before the restore; set_gains is inside the try; the result says "THE INSERT GAINS ARE STILL IN FORCE ... APPLY GAINS". |
| 5 no in-block gate on other motions | **FIXED** | `in_block` is on ALIGN, GOTO, SETPOINT +/-, TRACK and GRIP. RELEASE to the arm controller stays open, but every MoveIt motion after it is gated. Tested. |
| 6 non-seated end: no EXTRACT, INSERT re-enabled | **PARTLY** | mark_peg_in_block sets `inserted` for a jam, a stop half-way and so on. Smoke: "after a JAM the peg is in the block: EXTRACT, not INSERT". But the depth is measured from the VISION top, not the touched one (see N1). |
| 7 EXTRACT never ends | **FIXED** | The Extractor now ends on stall (extract_stall_s 2 s at full pull) or after extract_timeout_s (30 s) as 'stuck', and relaxes. |
| 8 state lost on restart / STOP in GRASP PEG | **PARTLY** | (a) peg_unknown from /franka_gripper/joint_states at startup: fixed. I confirmed the topic name in franka_gripper, and nothing in the cell's launch homes the Hand. The mock does not publish that topic, so this path is untested. (b) peg=True before the grasp: fixed, but it overshoots (see N2). (c) NOT FIXED: GRASP PEG settles 'unknown' (or re-grasps a peg left in the block after RELEASE PEG) to peg=True, inserted=None, so INSERT is enabled with the peg in the block (see N3). |
| 9 eq not checked against floor/box | **FIXED** | peg_approach checks the deepest pose and the search extents before anything moves; run_peg clamps to the floor and the box. |
| 10 friction lead dropped at the handoff | **FIXED** (control-flow side) | run_peg does relax() then force_zero() (0.2 s average) before the first tick. Whether the search behaves well under friction belongs to the force/geometry review. |
| 11 GRASP/RELEASE PEG rules | **FIXED** (NIT left, see N5) | grasp_peg needs idle, grip_node not busy, not tracking, no cube, not inserted. grip_node's release_peg refuses while holding a cube. The busy message is generalised. |
| 12 messages | **PARTLY** | Fixed: the start message, the status line (peg / peg in the block / peg UNKNOWN), and 'target' instead of 'B'. Still open: nothing shows which marker id the target is; PAUSE and stop-after print `self.busy.upper()`, so the operator sees "GRASP_PEG" / "RELEASE_PEG" with an underscore (actions.py:525, 568). |
| 13 smoke gaps | **PARTLY** | Added: MISS, JAM, EXTRACT after a JAM, STOP during the search, the relax and gain checks after every outcome, and operator k_z 1500. Still missing: see N7. |

### New findings

N1. **SHOULD: mark_peg_in_block measures depth from the vision top, not the touched top.** grip_node.py:755-766.
The Inserter re-references depth by touch (`top_ref`, insert_logic.py:151 and 227) to absorb up to top_tol_m = 4 mm of vision height error. mark_peg_in_block uses `peg_ctx`'s vision `top` with a fixed `d > 1 mm`.
Scenario: the real top is 3 mm above the vision top, and a JAM (or STOP) happens 2-4 mm into the hole. Then d (from vision) is -1 to +1 mm, so `inserted = None`. EXTRACT is disabled and INSERT is re-enabled with the peg in the hole. A second INSERT to another hole glides diagonally at 40 mm/s, stopped only by the 10 N 'hold' contact check.
The opposite error (peg resting on the top face counted as "in") is harmless: EXTRACT lifts straight up.
Fix: pass the machine's `top_ref` to mark_peg_in_block (keep the Inserter in peg_ctx), or use a conservative threshold `d > -top_tol_m`. Store the touched top in `self.inserted` too, so the Extractor's "out" height is measured from it.

N2. **SHOULD: a GRASP PEG that fails leaves peg = True.** grip_node.py:574.
peg is set before `hand_grasp`, and nothing resets it when the grasp action returns success=False (fingers closed past epsilon on nothing). GRIP does reset in that case: it sets holding=None and opens the Hand.
Scenario: the operator presses GRASP PEG without the peg seated between the fingers. The result is "grasp peg refused/failed", but the status shows "holding the peg" and INSERT is enabled. INSERT with an empty Hand descends the fingers to tip depth 43 mm, which puts the TCP about 2 mm above the vision top. It ends "seated (depth only)", or "seated" if the fingertips touch the block, and marks the peg in the block.
Fix: on Failed from the grasp result (not on Stopped and not on a timeout), set peg=False, or set it from the Hand width (joint_states < d - epsilon means closed on nothing). The mock's grasp always succeeds, so add a no-peg grasp to the mock and the smoke test.

N3. **SHOULD: "peg in the block" knowledge is lost through RELEASE PEG and then GRASP PEG, and through restart then GRASP PEG.** grip_node.py:564-587.
release_peg clears `inserted` ("the peg stays in the block"). The fingers are still around the peg, so a following GRASP PEG succeeds: peg=True, inserted=None, and INSERT is enabled with the peg in the hole. The same happens when GRASP PEG settles peg_unknown after a restart, even though PEG_UNKNOWN itself says "maybe in the block".
The second INSERT's approach is a move_to at 40 mm/s, guarded only by the 10 N contact check.
Fix: in grasp_peg, run the mark_peg_in_block test against the last peg_ctx, or against the selected hole of the currently seen block, using the TCP-derived tip. Or keep a `peg_left_in_block` from release_peg and restore `inserted` when the grasp happens there.

N4. **SHOULD: REFLEX or user-stop during INSERT/EXTRACT does not stop grip_node.** actions.py:636 (`_on_mode_change` only calls `n.halt()`, which halts MoveIt); grip_node never reads robot_mode.
Scenario: a reflex mid-descend. The arm stops, but run_peg keeps going: the equilibrium saturates at the lead, the stall counts as "contact" in mid-air, the search stalls, and it ends as a bogus MISS or ABORT after up to 90 s, and that outcome then drives mark_peg_in_block. RECOVER needs `idle`, so it stays disabled until the call returns or STOP NOW. If the controller resumes while run_peg is still running, it pushes with an f0 taken before the reflex.
This also affects GRIP, but it matters more here because the outcome and the in-block state are judged from it.
Fix: in `_on_mode_change`, `if self.busy in GRIP_SEQUENCES: self.n.grip_stop()`, and/or have grip_node fail when robot_mode != MOVE (the state relay already carries it).

N5. **NIT: RELEASE PEG is allowed during TRACK, and it publishes an equilibrium.** logic.py:469 has no `not trk` rule; grip_node.py:582 release_peg calls relax().
relax publishes the measured EE onto the equilibrium topic tracking_node drives: a one-tick conflicting setpoint, and the peg dropped mid-track.
Fix: add `(not trk, ...)` to release_peg (GRASP PEG already has it), or only relax when `self.inserted`.

N6. **NIT: the "INSERT GAINS STILL IN FORCE" message can be wrong, and it drops the outcome.** grip_node.py:723-738.
- When the first set_gains (the insert gains) failed with 'not answering', the restore also fails, and the message claims insert gains that were probably never applied.
- After a driver restart, the reloaded controller has the yaml defaults, not the insert gains.
- On the normal path `finish_peg(snapshot)` passes no err, so a JAM or SEATED plus a restore failure loses the outcome text.
- grip_node keeps no "restore pending" flag, so the next INSERT/EXTRACT snapshots the insert gains as "the operator's".
Fix: pass the outcome into finish_peg; track `gains_applied`; keep the original operator snapshot until a restore succeeds.

N7. **SHOULD (test): the spiral search to drop-in to seat path is not asserted end-to-end, and the STOP-during-search check can flake.** insert_smoke.py:177-186 and 218-232.
In this run the 3.8 mm hole_offset INSERT seated with events `['seated']`: no contact, no search, no drop-in. The check was loosened to "found". The approach lands up to grip_tol 3 mm off and the mock friction is 3 N / 400 N/m, so the same fault sometimes hits the chamfer and sometimes the top face. The STOP test waits up to 90 s for step 'contact' with the same fault; if the peg lands in the chamfer it seats and the check fails.
Fix: make the search case deterministic (e.g. an offset beyond r_out plus the arrival error), assert 'contact' and 'drop-in' and 'seated' on it, and make the STOP test use that fault.
Still not covered end-to-end:
- SNAG;
- a grasp failure (N2);
- peg_unknown at startup;
- a restore failure;
- REFLEX mid-run (N4);
- the panel path (Cell.peg -> set_grip_params with insert_hole and the box). The smoke sets `insert_hole` with SetParameters directly.

N8. **NIT: in_block depends on the panel's cached grip status.** logic.py in_block uses `s.grip`. That is fine while the panel runs: the last status stays cached after grip_node dies. But a panel restarted while grip_node is down starts with `s.grip = {}`, which lifts the gate on GOTO and ALIGN (MoveIt motions) even if the peg is in the block. Acceptable for now; noting it.

### The round-1 "not yet checked" list
- Tests: run, all pass (above).
- Enable-rule coverage: new tests cover insert, the in-block gate, unknown peg, GRASP/RELEASE PEG, the gains-while-busy rule and the PAUSE/stop-after tuples.
- INSERT_TARGET_MAX_AGE_S pin: present at test_insert_logic.py:167.
- Panel watchdogs mid-INSERT: REFLEX and user-stop do not stop grip_node (N4). On a driver restart, grip_node fails on the stale state; finish_peg relaxes to the last-seen pose (harmless, because the controller reseeds at the current pose on activation, cartesian_impedance_stroke_controller.cpp on_activate `seed_equilibrium_here()`); the restore fails with N6's misleading text.
- franka_gripper homing on restart: none automatic. Homing is only an action (gripper_action_server.cpp:87), and fr3_cell does not call it. A gripper restart does not drop the peg.
- view.py wiring: buttons, hole combo and status rendering read correctly. No issue found.
