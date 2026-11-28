# Force-sensitive peg-in-hole insertion: plan

> **Status: built offline 2026-10-20, two multi-agent review rounds done
> (2026-10-22); not run on the arm.** Approved by the operator as written; the as-built differences are in
> the block below. Decisions are the operator's answers of 2026-10-20.

> **[AS BUILT 2026-10-20, offline]**
> - **Kit** (`hardware/insertion_kit/`, CadQuery `kit.py` -> STEP/STL/SVG,
>   `out/kit_frames.yaml`): moved to keep every wall >= 3 mm - holes at
>   y = +13.1 mm, the marker pocket at y = -14.5 mm, all four M6 bolts on the
>   -Y half, the clearance labels on the -Y side face. The marker frame is the
>   pocket floor (0.6 mm below the top), so T_marker_hole = (-30/0/+30, 27.6,
>   0.6) mm. A two-row tolerance coupon (20.0-20.6 mm) is included.
> - **No separate part files:** the kit's numbers live in `fr3_params.yaml`
>   `insert_*` (the mock cell reads them from there); `test_insert_logic.py`
>   pins them to `kit_frames.yaml` and the thresholds to the controller's caps.
> - **Force sign, measured:** FR3's O_F_ext_hat_K is the force the ARM applies
>   to the world (PLACE AT B set-downs: -5.8 N in base z with tool Z down), so
>   axial = dF . axis is positive pressing in - the opposite of what the
>   parked mating_node assumed.
> - **Built:** `insert_logic.py` (Inserter, Extractor, spiral, tool_rotation),
>   `peg_hole_model.py` (quasi-static, path-dependent contact), grip_node
>   `~/grasp_peg`, `~/insert`, `~/extract`, `~/release_peg` (insert gains set
>   atomically and restored on every exit; the seated pose checked against
>   the 100 mm floor before moving), the panel's INSERT row, the mock cell's
>   block + contact model + gripper + `hole_offset` fault.
> - **Tests:** 20 unit tests; `insert_smoke.py` (17 checks: seated straight
>   in, found by the spiral with the hole 3.8 mm off, the 0.1 mm hole, STOP
>   mid-insert, gains restored each time); tools/fr3 259/259.
> - **Height:** the TCP must stay above the 100 mm floor at full depth: the
>   block's top face must be at base z >= ~0.085 m (e.g. on the box under B,
>   top ~0.112 m). INSERT refuses otherwise.
>
> **[REVIEW ROUND 1, 2026-10-20/21]** Three reviewers (force/safety, flow,
> geometry; `review_insert_*.md`) found, and the build now fixes:
> - **The spring left loaded:** a seat (and a STOP) ended with the
>   equilibrium up to 10 mm into the hole bottom, then the operator's gains
>   came back on it (12-30 N). Every end now relaxes at the measured pose
>   BEFORE the gains are restored (`finish_peg`).
> - **PAUSE / stop-after** did not stop INSERT/EXTRACT; they do now.
> - **The marker can be fitted 4 ways** (a turned marker = a false seat or
>   the wrong hole): the pocket is keyed (2 mm chamfer - the card's white
>   margin allows no more), an arrow, a printable keyed card; a too-deep
>   guard aborts the 180-deg case; a checklist step covers the rest.
> - **Friction (6.5 N breakaway) beats the forces in play:** a stall at full
>   lead counts as contact; the search drives the measured tip (a lead
>   integrator, the spiral waits for the tip). Chosen offline against a
>   0 / 3 / 6.5 N friction deadband model; to be checked on the arm (8b).
> - Depth windows widened and the top re-referenced by touch (vision
>   height and grip height errors of +-4 mm tolerated); EXTRACT has a stall
>   end and a timeout; the force zero is averaged after a relax; every
>   equilibrium is checked/clamped against the floor and box (the deepest
>   one included); the hole frame is always levelled; the peg-in-block state
>   survives any end (EXTRACT, never another INSERT); a Hand closed at the
>   peg width at startup = peg unknown; motion and gain changes are gated
>   while the peg is in the block or grip_node runs.
> - Tests: insert_logic 29, insert_smoke 32 checks (operator gains differ,
>   3 N mock friction, block turned 25 deg, MISS/JAM end to end, STOP mid-
>   search), tools/fr3 274/274.
>
> **[REVIEW ROUND 2, 2026-10-21/22]** The fixes verified; the new findings fixed:
> the relax waited on the last (already relaxed) command while the
> controller's own equilibrium still slewed back (7-15 N when the gains
> switched) - it now waits on the largest commanded-to-arm gap of the run at
> the slew read then (traces: 8.5-15 mm, 0.3-0.46 s), and the speed slider is
> locked while grip_node runs; a reflex / user stop ends INSERT at once; the
> Hand's width verifies GRASP PEG; "peg at the block" is judged from where
> the tip is (after GRASP, before INSERT, at every end, vs the touched top) -
> a MISS on the top face also needs EXTRACT first; a failed gain restore is
> owed to the next run; a first stall up to 7 mm deep (vision tol + chamfer)
> searches instead of jamming; no force judged on a lurch (stick-slip), the
> search lead bleeds at <= 25 mm/s and the search ends after 40 s; INSERT goes
> up-across-down and settles its approach to 3 mm / 0.5 deg at the operator's
> (stiffer) gains - the soft insert gains switch in only at the approach,
> relaxed and still; a 1 mm settle timed out against friction about one run
> in two, so instead the DESCENT drives the tip onto the axis above the block
> (the search's lead integrator, before any touch, bled out from 1 mm above
> the top so it never fights the chamfer) - and the yaw puts the
> camera's side toward the marker (in view at only ~half the yaws before).
> Open, for the arm: the search against real friction (8b), the starting
> tilt (logged), a square-cut marker card defeats the key (checklist).
> Tests: insert_logic 33, insert_smoke 44 checks (SNAG, reflex, failed grasp,
> restart with the peg held, MISS/JAM, STOP mid-search).

## Decisions taken

| Question | Answer |
|---|---|
| What is inserted | A **3D-printed peg into a printed hole block** with known clearances |
| Where first | **The real cell**: an INSERT action in grip_node + panel buttons, tested on the mock cell, then on the arm; every run logged for later sim matching (isaac_fr3) |
| Strategy | **Guarded compliant stroke + spiral search**: soft lateral stiffness lets the chamfer align the peg; early contact starts a small spiral at a light push until the peg drops in; seated / jam / snag / miss judged from the estimated wrench and the depth |
| Start | **Vision-aligned approach**: the block's marker gives the hole pose; the arm goes above it; the operator presses INSERT |

## Who it is for, and not for

For the operator at the FR3 cell, one insertion per button press, with the
arm compliant and every outcome reported and logged. Not autonomous:
nothing chains INSERT to another motion (the human-in-the-loop rule). Not a
connector yet: the round peg proves the force loop; keyed parts come later.

## Step 0 - the force estimate's noise (done, 2026-10-20)

`|F_ext - F_ext at the step's start|` on the 63 logged SETPOINT steps
(isaac_twin_data, 1 kHz, controller running):

| arm speed | p95 (typical window) | worst window |
|---|---|---|
| still | 0.8 N | 2.5 N |
| 2-8 mm/s | 0.9 N | 4.6 N |
| 8-30 mm/s | 1.6 N | 4.7 N |
| > 30 mm/s | 2.6 N | 11 N |

**Decision:** descend and search at <= 5 mm/s, zero the force at the start
of the descent (arm still at the approach pose), and call contact at an
**axial 6 N** (tool Z). Faster motion is never force-judged.

## Step 1 - the insertion kit (hardware/insertion_kit/)

*Proposal:*
- **Peg:** round, 20 mm diameter, 70 mm long, 1 mm x 45 deg tip chamfer.
  The Hand grips it 45 mm above the tip (part file: `grip_from_tip_m`).
- **Hole block:** 100 x 60 x 35 mm, three holes in a row, 30 mm pitch:
  nominal clearances **0.5 / 0.2 / 0.1 mm** (diameters 20.5 / 20.2 /
  20.1), 2 mm x 45 deg entry chamfer, 25 mm deep, flat bottom. A pocket for
  the 21 mm ArUco marker (**id 3**) at a known offset from the holes.
  Screwed or clamped to the table (it takes up to ~20 N sideways).
- Parametric CadQuery script `hardware/insertion_kit/kit.py` -> STEP + STL
  (CadQuery installed in its own venv, not in the ROS environment).
- **FDM holes print undersize** (~0.1-0.3 mm): print, then measure each hole
  with calipers or pin gauges and write the **measured** clearance into the
  part file. Drill/ream to size if a hole is tighter than the peg.

Key decisions: round peg first (no yaw keying); one block with three
clearances so a session covers all three without re-fixturing; a marker of
its own (id 3), selected with the existing launch argument
`target_marker_id:=3` (B and the hole block are not used in the same
session).

## Step 2 - part files (tools/fr3/parts/)

- `peg20.yaml`: diameter, length, tip chamfer, `grip_from_tip_m`, Hand
  closing width and force (grasp at 20.0 mm, 40 N).
- `hole_block.yaml`: marker id and size, `T_marker_hole` for each hole (top
  centre of the hole, Z out of the block), depth, chamfer, nominal and
  **measured** diameters.

## Step 3 - the insertion logic (tools/fr3/cell/insert_logic.py, pure, ROS-free)

Phases: `APPROACH -> DESCEND -> (SEARCH -> DESCEND)* -> SEATED | MISS | JAM | SNAG | ABORT`.

| Item | Rule (*proposal*, thresholds in fr3_params.yaml `insert_*`) |
|---|---|
| Frames | Force split into **axial** (along the hole axis = tool Z at the approach) and **lateral**; depth = TCP travel along the axis below the hole's top face |
| APPROACH | Glide (as grip_node's `move_to`) to 30 mm above the hole top, tool Z on the hole axis; a fresh raw marker pose from there refines the hole pose once (as PLACE AT B does from over B) |
| DESCEND | Equilibrium ramps down the axis at 5 mm/s; contact = axial >= 6 N |
| Contact above the entry (depth < 1 mm) | SEARCH |
| SEARCH | Keep the equilibrium 10 mm below the contact height (8 N push at k_z 800 N/m) and trace an Archimedean spiral in the plane: pitch 1.0 mm, out to 4 mm radius, <= 5 mm/s along the path. **Drop-in** = depth grows > 1 mm -> DESCEND. Spiral done without a drop-in -> MISS |
| SEATED | depth >= hole depth - 2 mm and axial >= 6 N (bottomed); depth reached without the force -> SEATED with a warning |
| JAM | inside the hole (1 mm < depth < seated) no progress for 1 s at axial >= 6 N |
| SNAG | lateral >= 10 N at any time |
| ABORT | any `|dF|` >= 20 N (below the controller's 30 N cap and the 40 N reflex), stale robot state or vision, STOP NOW |
| On any non-seated end | the equilibrium goes to the **measured** pose (relax the spring where the arm is), the Hand stays closed |

Key decisions: position-based stroke with force *judgement* (the controller
stays the impedance law it is; no new force loop in the 1 kHz controller);
the push during search is set by the equilibrium offset, so it is bounded by
k x offset and the controller's wrench cap; every threshold is a parameter,
pinned by a test to the controller's caps.

## Step 4 - grip_node: INSERT, EXTRACT (and the peg grasp)

- `~/insert`: the sequence above, for the hole selected in the panel.
- `~/extract`: pull the peg straight out along the axis back to the
  approach pose at 5 mm/s, lateral compliance on, abort above 20 N - for
  repeated trials without re-gripping.
- `~/grasp_peg`: close the Hand on the peg the operator holds between the
  fingers (width from peg20.yaml, 40 N). Releasing is the existing open.
- **Gains:** an `insert_*` gain profile (*proposal*: k_xy 400 N/m, k_z 800,
  k_rp 15 Nm/rad, k_yaw 30, zeta 1.0) applied atomically at the start and
  the operator's set restored at the end, as tracking_node does for TRACK.
- Each run writes a trace (steps, contact events, forces, depth, outcome) to
  FR3_LOG_DIR; REC + state_recorder (with tau_J_d) record the rest.

## Step 5 - the panel

An INSERT row in the TORQUE section: hole selector (1/2/3 with its measured
clearance), GRASP PEG, INSERT, EXTRACT, the phase and outcome, and the
insert gain profile in the drawer. Enabled only when the controller is
holding, the peg is grasped and the hole block's marker is fresh. STOP NOW
stops it like every other motion.

## Step 6 - the mock cell's contact model

So the whole sequence can be tested without the arm: the block's top face,
the three holes with chamfers and bottoms as geometry; a stiff spring
reaction (~20 kN/m) for penetration, chamfer contact producing the lateral
force that centres the peg, friction-free. The mock publishes the
resulting external wrench in the robot state.

## Verification

1. **Unit** (`test_insert_logic.py`): spiral geometry and speed, the
   classifier on synthetic force/depth traces for every outcome, threshold
   pins against the controller's caps.
2. **Mock cell integration**: seated at 0 offset; seated after a search at
   1-3 mm offset; MISS at 6 mm; SNAG (a wall beside the hole); JAM (a hole
   narrower than the peg); STOP NOW mid-search; gains restored every time.
3. **Review**: multi-agent review of grip_node / insert_logic / panel.
4. **Arm** (ARM_CHECKLIST section, operator presses every step):
   a. search pattern in the air above the block (no contact);
   b. contact on the block's flat top (contact call, push force);
   c. 0.5 mm hole at 0/1/2/3 mm offsets, 5 trials each; then 0.2 and 0.1 mm.
   **Pass:** >= 9/10 seated at 0.5 and 0.2 mm for offsets <= 2 mm, no
   reflex, max |dF| < 20 N, operator gains restored after every run.

## Risks

- The force estimate is a model estimate: validate contact force against
  k x offset on the flat-top presses (4b) before trusting thresholds.
- Print tolerance and hole roundness: measure, do not trust nominal.
- The peg slipping in the fingers under 8 N push: 40 N grasp, rubber pads;
  the trace logs depth vs force, so slip shows as depth without force.
- Vision error larger than the chamfer (2 mm) + spiral (4 mm): the search
  radius is a parameter.
