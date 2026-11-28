# Insert review: force and safety logic (PAUSED, partial)

Reviewer focus: force bounds, force sign, thresholds, gains, STOP. No source file was edited.
Status: paused at the coordinator's request. Tests not yet run; no adversarial /tmp probes run yet.
Line numbers are from the working tree as of 2026-10-20.

## Findings

1. **BLOCKER: on every exception exit, the operator's gains are restored while the insert equilibrium still leads the tip.**
   Where: `grip_node.py:632-633` (insert `finally`), `651-652` (extract), `_run` `377-386` (`hold()` runs only after the `finally`).
   Scenario: STOP NOW mid-search or mid-descend, a joint-margin `Failed`, or a stale-state `Failed` inside `run_peg`. The last published equilibrium is still up to `lead_m` = 10 mm into the block, plus up to about 4 mm sideways on the spiral. `restore_gains` then writes the operator's set first. With `firm` (k_z 1200) or `stiff` (k_z 1800, k_xy 1800, from `gain_presets.yaml`), that is a push of 12-18 N axially plus up to about 7 N laterally. The push lasts until `_run` calls `hold()`, which can be up to 3 s later (1 s `wait_for_service` + 2 s answer). If the state is stale, `hold()` silently does nothing (`except Failed: pass`), so the push stays with no process running. The panel's own pin from STOP NOW (`actions.py stop_now`) can land before grip_node's last 50 Hz tick and be overwritten by it.
   Fix: in `insert`/`extract`, run `finally: relax()` before `restore_gains`. `relax()` publishes the equilibrium at the measured EE pose, or at the last known state if the state is stale, then waits about 0.1-0.2 s for the controller slew (50 mm/s means 10 mm takes 0.2 s). Only then restore the gains.

2. **BLOCKER: SEATED (and SEATED_NO_FORCE) leaves the spring preloaded. The preload is then multiplied by the restored gains and released by RELEASE PEG.**
   Where: `insert_logic.py:142` (`_end` keeps `self._eq()` on a seat), `grip_node.py:633` (restore), `release_peg` at `grip_node.py:548`.
   Scenario: SEATED fires at about 6 N, so the equilibrium is about 7.5 mm below the tip (up to 10 mm). The operator's `stiff` gains are restored, giving 13.5-18 N on the hole bottom, held for as long as the peg sits there. `restore_gains` also ignores the panel's own rule against gain changes under load (`preset_max_force_n`). If the operator then presses RELEASE PEG (explicitly supported: "the peg stays in the hole"), the fingers open with the spring loaded. The Hand lunges up to 10 mm down along the peg at k_op, and the finger tips may strike the block top. Release is not gated on torque or move (`logic.py` `en['release_peg']`).
   Fix: on SEATED, publish the equilibrium at the measured tip, or at a small preload of 1 mm or less, before `restore_gains`. In `release_peg`, publish `hold()` at the measured pose before opening.

3. **SHOULD: `set_gains` for the insert profile runs outside the `try`, so a timeout leaves unknown gains and no restore is attempted.**
   Where: `grip_node.py:624` and `646`; `set_gains` `600`.
   Scenario: the call times out after 2 s but the controller applied it, or applies it later. `insert` raises `Failed`, and the soft insert gains stay in force with no record. The panel shows the operator's gains.
   Fix: take the snapshot, then enter the `try` before `set_gains` so that `finally` always restores. Or, on "no answer", re-read the parameters and restore.

4. **SHOULD: EXTRACT has no timeout and no stall detection.**
   Where: `insert_logic.py:225-243`.
   Scenario: the peg is stuck and the 8 N pull (k_z × extract_lead) is not enough. The Extractor holds 8 N forever. The panel's call times out at 240 s (`core.INSERT_CALL_TIMEOUT_S`), after which the panel thinks it is idle and APPLY GAINS / PRESET become enabled while grip_node is still pulling. Applying `stiff` then pulls 18 N. When the extract finally ends, `restore_gains` overwrites the operator's new gains with the stale snapshot.
   Fix: add `timeout_s` and a no-progress check (for example, under 0.5 mm in 2 s) to the Extractor, ending in a relaxed `'stuck'` outcome. More generally, the panel should gate gain changes on grip_node's status `state == busy`, not only on its own `busy` flag.

5. **SHOULD: the contact margin is thin. Contact at 6 N against a push capped at 8 N leaves 2 N for friction and model error, and nothing catches a stall without force.**
   Where: `insert_logic.py:166-194`, `InsertParams` contact_n / lead_m.
   Scenario: the link-side F_ext reads the true contact force, which equals the spring force minus whatever the joint friction holds. The worst-case breakaway is 6.5 N (`tracking_law kFrictionBreakawayN`). If friction or model error eats more than 2 N, the tip stalls on the top face reading 5-6 N. That gives no contact, so no search and no jam (jam needs contact). With d < seat_d there is also no SEATED_NO_FORCE. The arm pushes 8 N for the full 90 s, then ABORTs with "timeout".
   Fix: add a stall rule: equilibrium at ≥ 0.8 × lead and progress under jam_progress_m for about 0.5 s counts as contact. Or raise lead_m so that k × lead is at least contact_n + 4 N. Validate on the 4b flat-top presses.

6. **SHOULD: the classifier depends on the absolute axial accuracy of vision to ±1-2 mm, and an error in either direction turns a good insertion into a JAM.**
   Where: `insert_logic.py:169-182` (entry_m 1 mm, seat_margin 2 mm, both measured from the vision `top`).
   Scenario: if the hole top is reported more than 1 mm too high, the first top-face contact sits at d > entry, which reads as "inside the hole, blocked", so the result is JAM after 1 s with no search. If the top is reported more than 2 mm too low, a fully seated peg bottoms at d < seat_d, which is also a JAM. ArUco range error was historically +1..+10 mm. `refine_hole`'s 10 mm check only compares two sightings.
   Fix: take the top by touch. Treat a first contact with no prior drop-in and |d| below a vision tolerance (for example, 5 mm) as the top face, and re-reference depth to `contact_d`. Then judge seat and entry relative to that reference.

7. **SHOULD (functional, affects the 4a/4c expectations): with k_xy 400 the spiral's lateral offset of 4 mm or less is a 1.6 N spring, below the 6.5 N worst-case breakaway and below the top-face friction at 8 N normal (about 2.4-4 N at μ 0.3-0.5).**
   Where: `fr3_params.yaml` `insert_k_pos_tool`, `insert_spiral_radius_m`.
   Scenario: the equilibrium traces the spiral, the tip barely moves, and the result is MISS. For the same reason, the approach settle (deadband 6.5/800 = 8 mm) leaves the tip up to `grip_tol_m` = 3 mm off-axis.
   Fix: log the commanded and measured lateral position (already traced as tip/eq) and check in arm step 4a. Expect to need a larger k_xy during the search, or a spiral radius in the equilibrium that is larger than the radius wanted at the tip.

8. **SHOULD (safety-meaningless threshold): SNAG at 10 N lateral cannot be reached through the spring.**
   Scenario: the lateral spring force is k_lat × |eq_lat − tip_lat|. That gap is at most the 4 mm spiral plus the 3 mm approach tolerance plus the chamfer travel, so about 7 mm, which is 2.8 N at 400 N/m (10 N needs 25 mm). Tilt coupling through k_rp 15 adds about 1 N. SNAG therefore only fires on external or dynamic loads, which `abort_n` already covers. The wedging couple inside the hole shows only in M_ext, which is not monitored. The unit test reaches SNAG only by injecting 12 N (`test_insert_logic.py:97`).
   Fix: set snag_n near k_lat × (max planned lateral gap) + noise, for example 5 N, or monitor |M_ext|. Or document SNAG as a backstop only.

9. **NIT: during SEARCH the lead is not clamped to the measured tip.**
   Where: `insert_logic.py:209` (`eq_d = contact_d + lead_m`, no `min(.., d + lead_m)`).
   Scenario: contact on the chamfer at d = 0.9 mm, then the spiral carries the tip onto the flat top at d = 0. The lead is 10.9 mm (8.7 N). This breaks the docstring claim slightly; the excess is bounded by entry_m.
   Fix: `self.eq_d = min(self.contact_d, d) + p.lead_m`.

10. **NIT: `full_t` is never reset.**
    Where: `insert_logic.py:188-190`.
    Scenario: a transient at full depth sets `full_t`. If the condition is met again later, SEATED_NO_FORCE fires at once, without settle_s.
    Fix: reset `full_t = None` when the condition is false.

11. **NIT: after `refine_hole`, the R (and hence the tool's stiff Z) is from the first axis, but `run_peg` and the Inserter use `axis2`.**
    Where: `grip_node.py:629, 680`.
    Effect: under 1° normally, giving about 0.8 mm of tip offset per degree at L = 45 mm. The `seated`/`approach` workspace check is not repeated for the refined top.
    Fix: recompute R from axis2 and re-run `check_target`.

12. **NIT: `f0` in `run_peg` is a single sample taken right after the glide.**
    Where: `grip_node.py:700`.
    On EXTRACT, `f0` includes the seated preload (about 6-8 N axial), so the extract abort really trips at about 12-14 N of pull, not 20 N. That is conservative; it goes away with fix 2. Averaging 10-25 samples would cut the zero error.

## Verified sound

- **Force sign.** Checked against raw data in `isaac_twin_data/real/2026-09-30/state_20260930_124802.parquet` at two PLACE AT B set-downs (grip runs 124853, 125115). With tool Z down and the arm stalled on B, F_ext_z went from about −1.9 to −10.4 / −11.0 N, recovering to about −2 N after the Hand opened. O_F_ext_hat_K is therefore the force the arm applies to the world, and `axial = dF·axis` (axis down) is positive when pressing. `insert_logic.axial_lateral` uses this consistently in Inserter, run_peg tracing, and the model.
- **The old convention is the opposite.** `mating_geometry.wrench_axial_lateral` (`mating_controller/include/mating_controller/mating_geometry.hpp:121-128`) takes `axial = -F·z`, the opposite convention. It is still used in `mating_node.cpp:853, 1167` (archived node). It is not used by the new code, but `mating_node` has the sign wrong if it is ever revived. Flag it as a doc/NIT fix there.
- **Controller law.** `cartesian_impedance_stroke_controller.cpp`: wrench = K(eq − x) − D·v, clamped at max_force_n 30 N, with no integrator. The slew moves the internal equilibrium toward the command at ≤ setpoint_slew_mps, so the internal lead is never larger than the commanded lead while advancing. Retreat (relax) takes up to lead/slew, which is 0.2 s at 50 mm/s. The gains are adopted instantly (no ramp), which is why findings 1 and 2 matter.
- **Descend and drop-in.** The axial lead bound `eq_d ≤ d + lead_m` holds in descend (`:187`) and drop-in (`:202`). Extract holds `eq_d ≥ d − extract_lead` (`:242`).
- **Approach glide.** The `move_to` glide's integrator lead is capped at 15 N per tool axis (LEAD_FORCE_MAX_N / k), and contact `'hold'` fails at grip_contact_n 10 N.
- **Non-seated `_end` outcomes.** MISS, JAM, SNAG, ABORT and timeout relax the equilibrium to the measured tip (`:142`).
- **Thresholds.** abort 20 N < 30 N cap < 40 N reflex. contact 6 N > 4.6 N worst free-motion window.
- **STOP latency in the loop.** The check is at the top of each 20 ms tick, so detection is prompt. Relaxation is not prompt (finding 1).

## Not yet checked

- Run `test_insert_logic.py`, and drive the Inserter/Extractor with adversarial traces in /tmp to confirm findings 5, 6, 9 and 10 numerically.
- `insert_smoke.py` and the mock_cell integration: STOP mid-search, gains restored.
- What the operator's panel shows and allows during INSERT beyond `apply_gains` (presets, speed slider writing `setpoint_slew_mps` mid-insert: changes the relax time).
- Joint-limit and workspace checks on the equilibrium published by `run_peg` (no `clamp_to_limits` / z-floor in `run_peg`, unlike `move_to`). Not yet assessed.
- Drift over a 90 s run, quantified from the twin data (seen: about 1.4 N over an 85 mm descent).

## Round 2 (after fixes)

Reviewed on 2026-10-21 against the working tree: `insert_logic.py` (331 lines), `grip_node.py` (1092), `peg_hole_model.py`, `logic.py`.

**Runs.** `test_insert_logic.py` passed 29/29. `insert_smoke.py` passed 32/32 against the mock cell; in the mock every seat and jam ends by the stall rule, at 4.5-4.7 N.

**Probes.** These are throwaway scripts in the scratchpad, not in the repo:
- `/tmp/claude-783149324/-home-local-ISDADS-ses634-fabling-Robotic-Connector-Handling-src/954956b8-5366-4c6d-98a5-38d9080788b7/scratchpad/probe_relax.py`: the controller's internal equilibrium slewed at 1 kHz, joint friction as a deadband, the block face and bore, and grip_node's relax-wait formula.
- `/tmp/claude-783149324/-home-local-ISDADS-ses634-fabling-Robotic-Connector-Handling-src/954956b8-5366-4c6d-98a5-38d9080788b7/scratchpad/probe_cases.py`: vision height errors, the overshoot guard, free-air stall, a stuck extract.
- `/tmp/claude-783149324/-home-local-ISDADS-ses634-fabling-Robotic-Connector-Handling-src/954956b8-5366-4c6d-98a5-38d9080788b7/scratchpad/probe_stickslip.py`: a dynamic lateral arm with static and kinetic Coulomb friction, 3-5 kg, the controller's D = 2·sqrt(400) = 40 Ns/m.

### Verdicts on the round-1 findings

| # | Verdict | Evidence |
|---|---|---|
| 1 | **PARTLY** | **Exception paths (STOP, Failed, crash) are fixed.** `finish_peg` (`grip_node.py:723`) relaxes, then marks, then restores. `last_eq` is still the loaded equilibrium there, so the wait 0.05 + 1.2·dist/slew covers the slew. The smoke run confirms "stopped mid-search: relaxed".<br>**Still open:** the wait is capped at 2 s (`:752`) and uses the slew read once in `check_controller` (`:878`). See N2. |
| 2 | **PARTLY** | **Fixed:** the Inserter ends every outcome at the tip (`insert_logic.py:183`), and `release_peg` relaxes before it opens (`:583`).<br>**Still open:** after a *normal* outcome the gains come back about 0.07 s after the relaxed command, while the controller's own equilibrium is still several mm in. See N1. |
| 3 | **FIXED** | `set_gains` is inside the `try` (`:681-683`, `:710-712`). A failed restore raises "INSERT GAINS STILL IN FORCE". |
| 4 | **FIXED** | **Extractor:** a stall end (2 s at ≥ 95 % of the lead) and a 30 s timeout, both ending relaxed (`insert_logic.py:318-325`).<br>**Panel:** PRESET and APPLY GAINS are blocked while grip_node is busy (`logic.py:480`). The MOTION SPEED slider is not blocked (N2). |
| 5 | **FIXED** | A stall now counts as contact (`:214-215`).<br>**Probe, joint friction 7.8 N** (more than 0.95·k·lead): ABORT "blocked 30 mm above the top", relaxed, at 1.9 s.<br>**Mock (3 N friction):** every seat is called by the stall rule. |
| 6 | **FIXED within ±4 mm** | **Probe, 3 N friction, real top −3.5 to +3.5 mm from the vision top:** every case SEATED, both straight-in and after a search.<br>**Beyond the window:** at −5 mm straight in, a fully seated peg reads JAM ("stuck at 20.0 of 25"), because a straight entry never touches the top face and so never re-references it. At +4.5 mm and above, straight in gives the overshoot ABORT, and off-centre gives JAM on the top face. All of these end relaxed, so they are safe. |
| 7 | **PARTLY** | Quasi-statically the lead integrator does drive the tip round the spiral (unit tests with 6.5 N friction pass). With dynamics it can lock into a stick-slip cycle; see N3. |
| 8 | **ADDRESSED** | The lateral spring is now up to about 8.4 N (20 mm lead cap × 400 + up to 1 mm tip error). The probe peak was 8.4 N. SNAG at 10 N is a backstop with a thin margin over drift and noise; see the drift result below. |
| 9 | **FIXED** | `insert_logic.py:282` limits the search push to `min(contact_d, d) + lead`. |
| 10 | **FIXED** | `full_t` is reset at `:250-251`. SEATED_NO_FORCE is now unreachable (N4). |
| 11 | **FIXED** | The rotation is recomputed and `peg_approach` re-checked after the refine (`grip_node.py:792-793`). |
| 12 | **FIXED** | `run_peg` relaxes, then averages the force zero over 10 samples (`:817-818`). EXTRACT therefore starts from a relaxed seat with no preload in the zero. |

### New findings

**N1. BLOCKER: after a normal outcome, `relax()` restores the operator's gains while the controller's equilibrium is still loaded.**
Where: `grip_node.py:836-837` and `:848-850` (`run_peg` publishes the outcome's relaxed equilibrium, `cmd.eq` = tip, then returns), `:748-752` (`relax` measures `dist` from that already-relaxed `last_eq`), `:727-730`.

Scenario: every SEATED, JAM, MISS, SNAG or ABORT outcome, and an extract that ends "stuck".
- `dist` is about 0, so `relax` waits only 0.05 s, plus about 0.02 s for the `set_gains` call.
- The controller's own equilibrium (`slew_equilibrium`) is still walking back at 50 mm/s from up to 10 mm along the axis and up to about 21 mm sideways.

Probe residuals at the moment of the gain switch:

| Outcome | Left in the spring | At stiff (1800) | At firm (1200/800) |
|---|---|---|---|
| SEATED, contact or stall | 4-5 mm axial (more by the stall path, which needs ≥ 9.5 mm of lead) | 7.4-8.5 N | |
| JAM | 5.4 mm | 9.7 N | |
| MISS, spiral done | 7.2 mm axial + 5.4 mm lateral | 13 N + 9.7 N | |
| MISS, tip stuck (μ 0.4, 6.5 N joint friction) | 8.5 mm axial + 17.8 mm lateral | 15 N + 32 N, at the controller's 30 N cap | 10 + 14 N |
| Extract "stuck" (computed, not probed: about 6.5 mm) | 6.5 mm pull | about 11.7 N pull | |

The residual decays as the slew catches up, in 0.2-0.4 s. That is long enough for the stiff spring to lurch the arm or load the block — exactly the "stiffer spring on a loaded equilibrium" that `finish_peg` is meant to prevent.

The smoke test cannot see this: `spring_mm()` is sampled after the service call returns, by which time the slew has finished.

Fix (any one):
- `run_peg` records the largest |published equilibrium − measured EE| of its last ticks (or the equilibrium before the final relaxed one), and `relax` waits on that.
- Or `relax` always waits at least |(lead_m, spiral_radius + search_lead_max)| / slew, about 0.5 s at 50 mm/s.

Add a mock or smoke check that samples |internal eq − TCP| at the moment the parameter change arrives.

**N2. SHOULD: the relax wait assumes a slew that can change, and is capped at 2 s.**
Where: `grip_node.py:752`, `:878`; `logic.py:486` (`en['speed']` is not blocked while grip_node is busy).

Scenario:
- MOTION SPEED can be anywhere from 1 mm/s (0 %) to 250 mm/s. It is live during an INSERT, and `slew_mps` is read once at the start.
- At 5 % or less (12.5 mm/s or slower), the 22 mm worst-case lead needs more than the 2 s cap, even on the exception path. For example, at 5 mm/s a STOP mid-search restores the stiff gains with about 12 mm still in the spring.
- Moving the slider mid-run makes the wait wrong in either direction.
- A 0 % slider (1 mm/s) also makes the descent flicker the stall rule in free air. That only ends in a benign ABORT.

Fix: put `setpoint_slew_mps` into the insert profile, written atomically with the gains and restored in `finish_peg`, so the slew is known and fixed during the run. Or block `speed` while grip_node is busy and re-read the slew in `finish_peg`. Either way, drop the 2 s cap or make it ≥ worst lead / minimum slew.

**N3. SHOULD: the search can lock into a stick-slip cycle: fast lurches, force judged above 30 mm/s, and a 90 s timeout instead of a MISS.**
Where: `insert_logic.py:263-283` (search_ki 20/s, lead cap 20 mm), `:271` (`s_t` resets whenever the tip passes within 1 mm of the target).

Probe: dynamic lateral arm with static 6.5 N and kinetic 4 N friction, m = 3 kg, D = 40 Ns/m, 8 N pressing on the top face.
- The lead sits at its 20 mm cap.
- The tip lurches at up to 68 mm/s; with 4 N / 3 N friction, 57 mm/s.
- The spiral advanced 9.7 mm by 30 s and 15.5 mm by 60 s, of about 50 mm. It ended with the 90 s timeout ABORT, with 8 N pushing for the whole 90 s.
- With static friction of 9 N or more, the tip never moves and the search is a MISS after 4.7 s, as designed.

The plan's rule "faster motion is never force-judged" is broken: the noise band above 30 mm/s reaches 11 N, more than snag_n. My model is crude (friction values and effective mass are guesses), so treat this as a risk for arm step 4a, not a measurement.

Fix:
- Use a stiffer lateral gain during the search (for example k_xy 800-1000), so the needed lead is 7-8 mm and the release is smaller.
- Bleed the lead when the tip speed exceeds about 10 mm/s.
- Skip the force judgement on ticks above that speed.
- Add a progress-based MISS: no new spiral length for N s.
- In 4a, log the tip speed in the trace.

**N4. NIT: SEATED_NO_FORCE is dead code.**
Where: `insert_logic.py:237`, `:244` and `:207`.

The condition needs `eq_d ≥ top_ref + depth + overshoot + lead`, which means `d ≥ top_ref + depth + overshoot`. The overshoot ABORT at `:207` fires first. The probe with a 60 mm hole gives the overshoot ABORT. The stall rule now covers "bottomed without force" (it reads SEATED, "stalled").

Fix: remove SEATED_NO_FORCE and its branch, or document that it cannot happen.

**N5. NIT: `mark_peg_in_block` judges against the vision top, not the touched top.**
Where: `grip_node.py:765`.

With a 1-4 mm vision height error, which the Inserter now tolerates:
- A MISS on the top face can read "in the block". That is harmless; EXTRACT is the way out.
- A peg 1-3 mm into the chamfer can read "not in the block". The panel's `in_block` lock then lets sideways motions (GRIP, TRACK, jogs) drag the tip out of the chamfer at the operator's gains, up to the 30 N cap.

Fix: use the Inserter's `top_ref` when a touch happened, with a lower threshold.

### The round-1 "not yet checked" list

- **Clamp frame:** `run_peg` clamps the TCP equilibrium, while `check_target` checks the EE. O_T_EE *is* fr3_hand_tcp (`isaac_twin_data/README.md:66`), so `t_tcp_ee` is about identity and the frames agree. Sound. The Extractor's equilibrium can go to −approach − lead, 10 mm above the checked approach; the box clamp covers that.
- **Force drift, still arm:** 22 windows of 30 s or more in the twin data, at 50 Hz with |dq| < 0.01. The worst max |F − F0| was 2.8 N (59 s, 2026-10-02 152514) and the median was 0.9 N.
  - Stacked with the 4.6 N worst free-motion window, that is 7.4 N, which can exceed contact_n (6 N) in free air. The outcome is a benign ABORT "blocked above the top", or a false top-face touch that recovers by drop-in.
  - Abort at 20 N has ample margin.
  - SNAG has about 1.6 N of margin over a saturated search lead before drift and noise. See finding 8.
- **PAUSE / stop-after on peg sequences:** PAUSE calls `grip_stop`, which raises Stopped and goes through `finish_peg`. Sound, apart from N1/N2.
- **Speed slider mid-insert:** see N2.

### Verified sound in round 2

- **No start jump:** the Inserter starts at the measured tip (`insert_logic.py:193-195`).
- **Axial lead bound:** holds in descend (`:238`), search (`:282`) and drop-in (`:261`).
- **Lateral lead bound:** ≤ k_xy × (20 mm + about 1 mm), about 8.4 N (probe peak 8.4 N).
- **Every outcome ends with the commanded equilibrium at the tip.**
- **Overshoot guard:** ABORTs before a peg beside the block reaches the table; the tip limit is 29 mm, the table about 35 mm.
- **Approach checks:** `peg_approach` checks the deepest and widest equilibrium against the floor and box before anything moves.
- **Force sign:** unchanged and consistent; the mock reports the reaction only, the link-side view.
- **Exception-path ordering:** relax, then mark, then restore, with `BaseException` covered.
