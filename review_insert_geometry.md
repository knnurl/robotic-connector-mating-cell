# INSERT review: geometry, frames and units (PAUSED, partial)

Reviewer focus: the marker -> hole -> tip -> EE chain, insert_logic geometry,
grip_node.insert feasibility, CAD agreement, collisions. No source file edited.
Findings marked (incomplete) still need a number checked by script.

## Findings

1. **BLOCKER - the marker's in-plane rotation is unchecked; a rotated marker gives a false "seated" or the wrong hole.**
   grip_node.py:581 (`tgt[0] + R @ off`), kit README "Frames", kit.py:39/frames_yaml.
   The offsets assume marker +Y = block +Y. An ArUco 6x6 pattern shows no visible "top"
   edge, and the 21 mm square in a 25 mm square pocket fits 4 ways.
   - 180 deg: every predicted hole lands at block y = -14.5 - 27.6 = -42.1 mm, 12.1 mm
     outside the block's -Y edge (block spans y +-30). The 20 mm peg passes 2.1 mm clear
     of the block side. It descends to eq_d = depth + lead = 35 mm, which is the block
     height, so the tip comes to rest on the box top. Then d >= seat_d (23 mm), so the run
     ends SEATED_NO_FORCE (or SEATED, if the box pushes back >= 6 N). `self.inserted` is
     set and the run counts as a success.
   - 90 deg (marker x -> block y): hole 3's (x=+30) prediction lands at block
     (-27.6, +15.5). That is 3.4 mm from hole 1's real centre (-30, 13.1). The spiral
     finds hole 1 (0.5 mm clearance), and the run is logged as a seat in hole 3
     (0.1 mm). This silently corrupts the clearance experiment. Hole 2 lands on the top
     face, so it ends in a MISS. Hole 1 lands off the block, so it ends in a false seat as
     in the 180 deg case.
   Fix:
   - Key the marker physically: an asymmetric pocket (one corner chamfered 4-5 mm) and
     the marker cut or printed on a card with the same corner, plus an engraved arrow.
   - Add an ARM_CHECKLIST step: on /aruco/debug_image, the marker's Y axis must point at
     the holes before the first INSERT.
   - Optional software check: at the approach, the depth image at each predicted hole
     centre should read the top plane + ~25 mm.

2. **BLOCKER - SEATED leaves the equilibrium up to lead_m (10 mm) below the tip, and the operator's gains are then restored on top of it.**
   insert_logic.py:142 (`_end`: `self._eq()` on a seat), insert_logic.py:186-187
   (`bottom = depth + lead`), grip_node.py:632-633 (`restore_gains` in `finally`).
   - At the bottom, eq_d reaches depth + lead_m = 35 mm while the tip stops at 25 mm.
     That is 8 N at the insert k_z of 800.
   - `restore_gains` then writes the operator's preset with the same equilibrium:
     firm k_z 1200 gives 12 N, stiff 1800 gives 18 N (gain_presets.yaml). This holds into
     the hole bottom indefinitely, until EXTRACT, with nothing judging it. A 40 N grasp
     may let the peg slip.
   - SEATED_NO_FORCE does the same (eq at the bottom bound).
   Fix: on a seat, end with the equilibrium at the measured tip (or the tip + ~1 mm)
   before restoring the gains, as the non-seat ends already do.

3. **SHOULD (BLOCKER for the arm-session pass criteria) - the spiral is smaller than the arm's friction deadband at k_xy 400: the equilibrium traces it, the arm does not.**
   insert_logic.py:204-209, fr3_params.yaml insert_k_pos_tool, grip_node.py:124
   (FRICTION_N 6.5).
   - The spiral's maximum lateral spring force is k_xy x r = 400 x 0.004 = 1.6 N. The
     arm's Cartesian breakaway is 6.5 N (tracking_law; 1.8 mm at k 3000, i.e. ~5.4 N, was
     measured). So in free air the TCP barely moves. The deadband at 400 N/m is ~16 mm.
   - On the top face, add PLA-on-PLA friction mu 0.3-0.5 at the 8 N push: 2.4-4 N more.
   - run_peg has no friction lead (move_to has one), so the search will end in MISS
     whenever the first touch misses the chamfer.
   - The descent has the same problem at a smaller scale: 8 N of spring against 6.5 N of
     breakaway, so the seat/bottom force reaching the world can be as low as ~1.5 N. That
     makes SEATED_NO_FORCE likely.
   Fix: either stiffen the lateral gain for the search (e.g. k_xy >= 2000 x r_needed...
   the numbers need choosing), or drive the spiral on the measured tip with a lead
   integrator like move_to. Plan check 4a (spiral in the air) will show this; measure
   the tip's spiral there before trusting MISS.

4. **SHOULD - the grip height on the peg (L = 45 mm) is assumed, not measured; a 2-5 mm hand placement error misclassifies outcomes.**
   grip_node.py:539 (grasp_peg: the operator holds the peg by hand),
   insert_logic.py:165-176. Depth is computed from tip = TCP + z*L.
   - Peg gripped 5 mm low (real L = 40): a top-face touch reads d = +5 mm. That is past
     entry_m (1 mm), so the run goes to the "inside the hole, blocked" branch and ends in
     JAM after 1 s instead of a SEARCH.
   - Peg gripped 5 mm high (real L = 50): a real bottom at 25 mm reads d = 20 mm < seat_d
     (23), so a bottomed peg ends in JAM.
   - Tolerance is +-2 mm (seat_margin) on one side and +1 mm (entry_m) on the other.
   Fix: a grip jig or stop (the peg's top resting against something at a fixed height),
   or measure L once per grasp by a touch-off on the block's top face (contact height vs
   the CAD top), and log it.

5. **SHOULD - run_peg publishes without the floor/box clamp, and the 'seated' check is 10 mm shallower than the deepest equilibrium.**
   grip_node.py:619-621, grip_node.py:715.
   - check_target checks the TCP at depth - L (20 mm above the top face).
   - The Inserter's eq goes to depth + lead - L (10 mm above the top face), and
     move_to's `clamp_to_limits` is not applied in run_peg.
   - Example: block top at z 0.085-0.090 m passes the check (seated TCP 0.105-0.110), but
     the published TCP equilibrium reaches 0.095-0.100, at or below
     tracking_z_floor_m 0.10.
   Fix: check the pose at depth + lead_m, and clamp in run_peg.

6. **Feasibility with the real heights (verified, with one note).**
   - t_tcp_ee in logged GRIP plans is identity (1e-6), so the controller EE =
     fr3_hand_tcp, and the 0.10 m floor applies to the TCP.
   - Logged B marker heights are 0.072-0.079 m. With the block on B's box,
     top = ~0.110 m. That gives approach TCP 0.185, seated TCP 0.130 and deepest eq TCP
     0.120, all above the floor. OK.
   - With the block on the table (z ~0, top 0.035), the seated TCP is 0.055, so the
     'seated' check refuses before moving. That is the correct refusal, but its message
     is about the camera bracket. Suggest wording such as "raise the block: its top must
     be >= 90 mm (with lead)".

7. **SHOULD (incomplete) - the refine sighting at the approach is often impossible: the marker is out of the narrow FOV or hidden by the peg.**
   grip_node.py:663-683.
   - Camera: TCP -> optical is (60, -10.6, -42.6) mm, rotated 90 deg, so the 58 deg
     (narrow) image axis lies along TCP x.
   - At the approach, the camera is ~118 mm above the block top and 60 mm off the hole
     along TCP x. Half the narrow FOV is ~65 mm there.
   - If the marker (27.6 mm from the hole) lies along +TCP x, it sits ~88 mm off-axis,
     outside the FOV.
   - If it lies along -TCP x, the ray from the camera to the marker crosses the peg
     (|x| < 10 mm at z 45 mm below the TCP), so the marker is occluded.
   - The yaw comes from tool_rotation (nearest the current), so this is uncontrolled. The
     refine then silently keeps the first sighting.
   - Still to do: confirm by script over yaws, and whether cam_pub needs the whole marker.
   Fix: choose the yaw (of the 4 x 90 deg candidates, or any yaw for a round peg) that
   puts the marker in view beside the peg, and log `refine seen: false` loudly in the
   outcome.

8. **SHOULD - in grip_surface_normal 'marker' mode the stroke uses a PnP-tilted axis, and R is not recomputed after the refine.**
   grip_node.py:573/581, 617, 680, 715.
   - The 'marker' normal is 2-5 deg off (2026-09-30). The 0.5 mm hole allows about
     atan(0.5/25) = 1.1 deg, so the run jams.
   - After the refine, `axis2` differs from R's z. The TCP eq = tip_eq - axis2*L is then
     inconsistent with R. The tip error is L*sin(d_theta), ~2.4 mm at 3 deg.
   Fix: INSERT always uses 'level' (refuse or ignore 'marker'), or recompute R from axis2
   in refine_hole.

9. **NIT - refine thresholds.**
   grip_node.py:676-683.
   - A shift of 1-3 mm triggers a "re-approach" that move_to ends immediately (grip_tol_m
     3 mm). It is harmless, since the Inserter starts its eq on the new axis anyway, but
     the 1 mm threshold suggests a precision it does not have.
   - 10 mm refuse vs the hand-eye validated scatter of 8.14 mm across poses: two
     sightings from very different poses can legitimately differ by ~8 mm. Acceptable,
     but expect occasional refusals.

10. **NIT - the mock cannot catch a frame-convention error.** mock_cell.py (World.block,
    KIT_HOLES): the mock builds its holes from the same fr3_params offsets with an
    identity-rotation marker, so the CAD <-> marker convention is only as good as the
    kit_frames.yaml comment. Suggest one mock test with the block yawed by e.g. 30 deg.

## Verified sound

- kit.py constants -> kit_frames.yaml:
  - The marker is on the pocket floor at (0, -14.5, -0.6).
  - T_marker_hole = (x, 13.1 + 14.5 = 27.6, +0.6) mm, matching.
  - fr3_params insert_holes_marker_m matches kit_frames (m). The depth (25), peg
    diameter (20) and grip_node DEFAULTS are pinned by
    test_the_kit_the_params_and_the_mock_agree. The mock reads fr3_params.
- ArUco convention in cam_pub (obj points TL(-h,+h), TR, BR, BL; IPPE_SQUARE):
  X right, Y toward the marker's top edge, Z out of the face. This matches the kit's
  "marker +Y toward the holes, Z up".
- target_marker_size_m defaults to marker_size_m = 0.021, which matches the 21 mm kit
  marker. Ranging is from depth (range_source default depth).
- surface_frame('level') keeps the marker's yaw with z = base up. The hole axis is
  -R[:,2] = -base z, and the +0.6 mm offset is along base z. This is the same use as
  PLACE AT B.
- hole_frame: (a, u, v) unit and orthogonal; the spiral's handedness is irrelevant.
  tool_rotation: [y x z, y, z] is right-handed, z = the hole axis (down), and the yaw is
  nearest the current.
- Chain: approach TCP = top + up*(30 + 45) mm puts the tip 30 mm above the top; seated
  TCP = top + up*20 mm puts the tip 25 mm deep. run_peg's tip = TCP + R_z*L, the eq back
  through T_tcp_ee. Consistent. TCP z points out of the fingers (grip_logic convention;
  approach along TCP z).
- Depth/lateral definitions in Inserter/Extractor; units in m, m/s, N throughout;
  spiral_length closed form and the bisection.
- Force sign: o_f_ext_hat_k in base, the ARM's force on the world (-5.8 N z at set-down),
  so axial = dF . axis is positive when pressing. Consistent; I trust their measurement.
- Collisions when seated 25 mm:
  - Franka finger pads (franka_hand.xacro: pad box z 36.0-54.5 mm from the finger
    origin) span TCP -9 .. +9.5 mm, so the pad bottom is 35.5 mm above the peg tip and
    10.5 mm above the block top.
  - The palm (finger joints at 0.0584) is ~45 mm above the TCP; the peg top is 25 mm
    above the TCP.
  - The camera is 42.6 mm above the TCP, so ~62 mm above the block top.
  - No collision at the seated or approach pose.

## Not yet checked

- Script for finding 7 (FOV/occlusion over yaws) and for finding 1's exact landing spots
  (bolt counterbore overlap for the 90 deg case).
- Extractor geometry in detail (lateral follows the measured tip; the end pose).
- The approach glide path from the current pose to the approach: does it pass low over
  the block? move_to is a straight line, so a diagonal from a low start could sweep the
  peg across the block top. Not yet checked against carry_path-style rise/across.
- Whether the peg's own weight / grasp baseline f0 at run_peg start (after the approach
  settle with lead dropped) shifts dF.
- run_peg start: the equilibrium jumps from move_to's last_eq (lead included, up to
  15 N/k = 37 mm at k_xy 400) to the lead-free approach.

## Round 2 (after fixes)

Checked on 2026-10-21. No source edits. Scripts are in the session scratchpad:
`lsweep.py`, `chamfer_stall.py`, `startoff.py`, `fov.py`, `runkit.py`.
`test_insert_logic.py`: 29 passed.

### Verdicts on the round-1 findings

1. **Marker rotation: PARTLY FIXED (acceptable).** The physical key is right.
   - The card SVG was rasterised at 600 dpi and detected as DICT_6X6_250 **id 3**.
     Corner 0 is at the card's top-left; the card's chamfer is at the marker's
     (-X,-Y) corner, which is the same corner as the pocket's chamfer
     (kit.py `block_cutters`).
   - The right way round, the chamfers clear by 0.28 mm. Turned 90/180/270 deg, a
     square card corner overlaps the pocket's chamfer by (2 - 2x0.2)/sqrt2 =
     1.13 mm. That puts it on a 0.6 mm step, so the card visibly cannot lie flat.
   - Regenerating the kit into scratch gives ALL OK and walls >= 3.00 mm.
     kit_frames.yaml is byte-identical to the committed one.
   - The runtime guard works for 180 deg. The predicted hole lies 12.1 mm beside the
     block. insert_logic.py:207 aborts at d > top_ref + 25 + 4 = 29 mm. That is 6 mm
     before the box top (block height 35), and the fingertips are still 6.5 mm above
     the block top.
   - Residual: a card cut square (corner not cut) defeats the key, and 90 deg then
     silently uses the wrong hole. The checklist covers this.
2. **The seat leaves the spring loaded: FIXED.**
   - Every `_end` returns eq = the measured tip (insert_logic.py:179-183).
   - `finish_peg` (grip_node.py ~839) calls `relax()`, which publishes the full
     measured EE pose, rotation included. Only then does it restore the gains. So no
     torque is left loaded either.
   - Pinned by test_every_outcome_relaxes_the_spring.
3. **The spiral vs the arm's friction: FIXED for the search.** The search now has a
   lead integrator (insert_logic.py:275-281, cap 20 mm), a follow gate, and a stall
   counts as contact. The model with 6.5 N of friction seats at 0 / 3.8 / (-2.5, 3)
   mm offsets. The descent itself still has no lateral lead: see new finding A.
4. **Grip height L: PARTLY FIXED. The +-4 mm claim holds only for straight-in and
   top-face cases, and only if vision's height error is counted in the same budget.**
   - What decides the outcome is delta = (L_cfg - L_real) + (vision top-height error).
   - Model sweep (`lsweep.py`, PegHole, friction 0 and 6.5 N, 0.5 and 0.1 mm holes,
     offsets 0-3.8 mm), delta from -6 to +5 mm:
     - **seated for delta from -3.5 to +3.5 mm, every case**;
     - delta <= -4.5: JAM at the bottom (d = 25 - 4.5 < seat_d = 21);
     - delta >= +4.5, straight in: ABORT "deeper than the hole" (d > 29);
     - delta >= +4.5 with a top-face touch: JAM.
   - Analytically, the window is -4 <= delta < +4.
   - The vision part is not small. B sighted at one spot on different runs read
     72.2 / 72.7 / 74.1 mm and 77.2 / 78.8 mm (1-2 mm spread). Across spots it read
     72-79 mm. So L itself needs to be within about +-2 mm. The planned caliper check
     is needed, not optional.
   - **Chamfer stalls shrink the upper side** (insert_logic.py:225).
     - A stop on the entry chamfer at real depth c (0 < c <= 3 mm = hole chamfer 2 +
       tip chamfer 1) is a search only if c + delta < top_tol (4 mm). Otherwise it
       is a JAM after 1 s.
     - Simulated with a chamfer that does not self-centre (`chamfer_stall.py`):
       offset 2.0 mm (c ~ 1.25 mm) gives seated at delta = +2, **JAM at delta = +3**.
     - A chamfer stall is the likely case on the arm. The centring push is at most
       axial x (1-mu)/(1+mu) = 0.54 x (8 - 6.5) N, which is far below the 6.5 N
       lateral breakaway.
     - peg_hole_model cannot show this, because its chamfer slides the tip in with no
       resistance (friction acts only between the equilibrium and the free pose,
       peg_hole_model.py:58-65). Its tests are optimistic here.
   - **Fix:** start the search on any first block above
     top_ref + top_tol + (hole chamfer + tip chamfer) = 7 mm. seat_d (21 mm) stays far
     below that. Also give the model's chamfer the lateral breakaway.
5. **Floors: FIXED.**
   - `peg_approach` (grip_node.py:707) checks the approach, the deepest equilibrium
     (4 + 25 + 4 + 10 = 43 mm below the top, so the TCP is 2 mm above the top) and the
     four search extremes (+-24 mm).
   - The hole axis is always vertical, and the u/v of `hole_frame(-z)` are -y/-x of
     the base. So the four extremes are exactly the circle's extents in the
     axis-aligned box.
   - The message gives "top must be at least 98 mm", which checks out: TCP =
     top + 2 mm >= 100 mm.
   - Real cell, block on B's box: top ~ 0.075 + 0.035 = 0.110 m, a 12 mm margin.
     Mock: 7.6 mm margin.
   - run_peg clamps every equilibrium (grip_node.py:942; see NIT F).
6. **Feasibility: OK.** On the box the block works; on the table it is refused before
   any motion, now with a usable "raise the block" message.
7. **Refine sighting FOV/occlusion: NOT FIXED. It is a coin toss today.**
   - `fov.py`: D405 640x480, fx 389, so 79 x 64 deg. Hand-eye xyz/quat from
     handeye.yaml. The tip is 30 mm above the top, so the camera is ~118 mm above the
     block. Peg r 10 mm from TCP z -25 to +45 mm. Finger boxes from
     franka_hand.xacro. All 4 marker corners must be at least 5 px inside the image.
   - Visible at **11/24, 13/24 and 11/24** wrist yaws for holes 1/2/3. The failures
     split evenly between the peg hiding the marker and the marker being outside the
     image.
   - The yaw is tool_rotation's "nearest the current one" (insert_logic.py:88), so
     whether the refine happens is chance. Since hand-eye scatter is ~8 mm across
     poses, a missed refine can put the hole outside the 7 mm capture (spiral 4 mm +
     chamfer 3 mm).
   - **Yaw rule:** point TCP +x (the camera's side) from the hole toward the marker.
     That direction is 317 deg / 270 deg / 223 deg in the block frame for holes
     1/2/3, i.e. the -Y direction of the levelled marker, tilted toward the marker's
     x. The sighting stays visible for about +-60-75 deg around it (margins 100-129
     px at the centre).
   - Of the yaws within +-60 deg of that direction, choose the one nearest the
     current yaw that joint 7 can reach (like `wrist_choice`). The round peg makes
     any yaw valid.
8. **'marker' surface mode: FIXED.** `hole_in_base` always levels (grip_node.py ~588),
   and R2 is recomputed from the refined axis (grip_node.py:897). With 'level',
   axis2 == axis, so R2 == R.
9. **Refine thresholds: FIXED.** It re-approaches only past grip_tol_m (3 mm) and
   refuses past 15 mm (grip_node.py:894-899). The re-approach is checked by
   `peg_approach`.
10. **Mock: FIXED.** The block is turned 25 deg about Z (mock_cell.py ~159-162). An
    R vs R.T or yaw-convention error in grip_node now shows up as a miss.

### Not-yet-checked items, now checked

- **Extractor geometry: sound.**
  - The lateral follows the measured tip, the pull is bounded by
    extract_lead (8 N at 800 N/m), and `out` is at d <= -28 mm. The peg's lowest
    point is then >= 24 mm above the top even with delta = 4 mm.
  - 'stuck' needs the full lead (>= 9.5 mm). The free-air friction lag is
    6.5/800 = 8 mm, so it does not fire falsely.
  - The equilibrium floor -40 mm is inside the checked envelope.
- **Start of run, equilibrium and f0: sound, with one note.**
  - `relax()` drops move_to's lead (up to 15 N/k: 37 mm at 400 N/m) by publishing the
    measured EE. It then waits for the slew, `force_zero` averages 10 states, and the
    Inserter seeds eq = the measured tip (insert_logic.py:193-195). So there is no
    jump and no step in the force.
  - Note: relax also releases the rotation. The first Inserter tick re-commands R, a
    step of up to 3 deg (grip_tol_deg). That reloads up to 15 x 0.052 = 0.8 Nm, just
    above the 0.6 Nm rotational breakaway, so the tip may swing up to
    45 mm x sin 3 deg = 2.4 mm at the start of the descent.
  - The tip is measured, so this is harmless to the logic. See B for why the residual
    tilt matters.
- **Approach glide path: see new finding C.**

### New findings

A. **SHOULD - the descent starts up to 3 mm off the hole axis, and DESCEND moves only the equilibrium toward it.** insert_logic.py:239-243.
   - move_to returns at the first tick inside grip_tol_m (3 mm), so the arrival error
     is typically 2-3 mm, along the glide.
   - The DESCEND re-centre moves `lat` to `goal` with no lead. At k_xy 400 that is
     <= 1.2 N, below the 6.5 N breakaway, so the tip stays where move_to left it.
   - `startoff.py` (friction 6.5 N, 0.5 mm hole): a perfect arrival with a -2 mm vision
     error seats straight in. A 2.8 mm arrival error with the same vision error needs
     a search. A -2.8 mm arrival error with +4 mm vision error takes 25.5 s instead of
     14.7 s.
   - The arrival error comes out of the 7 mm capture region.
   - **Fix:** use the search's lead integrator on the tip in DESCEND while above the
     top (drive the TIP to `goal`), or approach with a 0.5-1 mm tolerance.

B. **SHOULD - the peg's tilt at the start of the descent is up to ~3 deg, more than the 0.2/0.1 mm holes accept.**
   - Causes: move_to's rotational tolerance is 3 deg (grip_tol_deg), and the
     rotational deadband is 0.6 Nm / 15 Nm/rad = 2.3 deg. Nothing in run_peg corrects
     the tilt.
   - Jam-free depth l = (c + D(1 - cos theta))/sin theta for D = 20:

     | theta | c 0.5 | c 0.2 | c 0.1 |
     |---|---|---|---|
     | 1 deg | 28.8 mm | 11.6 mm | 5.9 mm |
     | 2 deg | 14.7 mm | 6.1 mm | 3.2 mm |
     | 3 deg | 10.1 mm | 4.3 mm | 2.4 mm |

   - Going deeper needs the wrist to turn against 0.6 Nm. Over the 45 mm lever that is
     ~13 N at the tip, above snag_n (10 N). Expect SNAG/JAM at a few mm in holes 2/3,
     which threatens the plan's ">= 9/10 at 0.2 mm" pass.
   - The 'level' frame also trusts the box top to be level; nothing measures that.
   - **Fix:**
     - drive the tool axis to within ~0.3-0.5 deg before the descent (a rotational
       lead in run_peg, or a tighter tolerance on the approach);
     - log the start tilt (angle of the TCP z vs the axis) in the 'step' trace;
     - add an inclinometer check of the box/block top to ARM_CHECKLIST.

C. **SHOULD - the approach is one straight move_to from wherever the arm is** (grip_node.py:760).
   - PLACE AT B uses rise/across/down (`G.carry_path`); INSERT does not.
   - Case 1, after a MISS or an ABORT relaxed on the top face or in a chamfer.
     `mark_peg_in_block` may call that "not in the block" (D), so the next INSERT is
     allowed. For a neighbouring hole it then drags the tip across the face: 30 mm
     sideways while rising 30 mm, starting in contact.
   - Case 2, a start with the tip below the block top beside the block. Example: tip
     30 mm below the top, 50 mm out. The straight line clears the block edge (20 mm
     out) by only ~6 mm, and a lower start cuts into the block.
   - contact='hold' (10 N) stops either case, but only after contact.
   - **Fix:** rise along the axis to max(current, approach) + clearance first, then
     go across, then down (`G.carry_path`). At minimum, rise straight up when the
     current tip is below approach height.

D. **NIT - `mark_peg_in_block` measures against the vision top, not the touched top_ref** (grip_node.py ~866, `d > 0.001`).
   - A MISS on the top face with top_ref = +1..+4 mm reads "the peg is in the block:
     EXTRACT it".
   - An ABORT with the tip 1-3 mm into a chamfer, where top_ref < 0, reads "out", and
     then C applies.
   - **Fix:** keep the Inserter's top_ref in peg_ctx and test d > top_ref + 1 mm.

E. **NIT - a misleading abort message** (insert_logic.py:207-210). A delta >= +4 mm straight in aborts with "is the block's marker turned?". Add "or the peg sits lower in the fingers than insert_grip_from_tip_m".

F. **NIT - run_peg clamps the TCP position** (grip_node.py:942), while move_to and check_target clamp the EE. These are the same here, since the logged t_tcp_ee is identity to 1e-6. They would differ if Desk's EE changed. Clamp after composing with t_tcp_ee.

G. **NIT - thin quiet zone on the marker card.** The white border is (24.6 - 21)/2 = 1.8 mm, and 1.13 mm at the cut corner. That is less than one module (21/8 = 2.6 mm). On a dark-printed block the quiet zone around the marker is thin. Print the block in a light filament, or confirm detection from the approach height before the session.

### Still sound from round 1 (re-checked)

- kit.py -> kit_frames.yaml -> fr3_params -> mock (now turned) agree.
- The ArUco frame convention agrees with the CAD.
- hole_frame and tool_rotation are right-handed and unit.
- Units, the force sign, and the approach/seated chain through T_tcp_ee are
  consistent.
- No finger, hand or camera collision at the approach, at the seat, or at the
  180-deg guard depth.
