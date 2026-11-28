#!/usr/bin/env python3
"""grip_node: grip a marked cube with the Franka Hand on the impedance
controller, one GRIP press at a time.

    ~/grip   Trigger, blocks until done: read the cube from the marker, open
             the Hand, glide the equilibrium above the cube, descend, grasp,
             lift. The arm stays on the impedance controller throughout, with
             the operator's gains - compliant if the height is off.
    ~/place  Trigger, blocks: the reverse, back down to where it was gripped,
             open, up again.
    ~/place_at_target  Trigger, blocks: carry the held cube to target marker B
             (/aruco/target_pose_raw, remembered whenever it is in view): up,
             level across, down over B, lower until the set-down, open, back off.
    ~/stop   Trigger, instant: the running sequence holds where the arm is.
             The Hand is left as it is (never drops the cube).
    ~/status DiagnosticStatus, latched: state, step, holding, reason.

Rules it keeps: the cube pose is read ONCE, from fresh raw detections, while
the camera can still see the marker - on the way down it cannot. Every
target is checked against the Z floor and the workspace box before anything
moves, and the friction lead is clamped inside them. Contact is a change of
more than grip_contact_n in the external force since the move began: on the
way down it holds (GRIP), or it is the set-down (PLACE, only within
grip_arrive_window_m of the target - earlier it holds with the Hand closed).
PLACE goes over the set-down point before lowering. A joint within
grip_joint_margin_rad of its stop holds. STOP cancels a gripper goal in
flight. cell_panel keeps GRIP and TRACK apart: both command the equilibrium.

Run by fr3_cell.launch.py with fr3_params.yaml; parameters grip_*.
"""

import collections
import datetime
import json
import math
import pathlib
import sys
import threading
import time

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent))

import rclpy                                                    # noqa: E402
from rclpy.action import ActionClient                           # noqa: E402
from rclpy.callback_groups import ReentrantCallbackGroup        # noqa: E402
from rclpy.duration import Duration                             # noqa: E402
from rclpy.executors import MultiThreadedExecutor               # noqa: E402
from rclpy.node import Node                                     # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402
from rclpy.time import Time                                     # noqa: E402
import tf2_ros                                                  # noqa: E402
from diagnostic_msgs.msg import DiagnosticStatus, KeyValue      # noqa: E402
from franka_msgs.action import Grasp, Move                      # noqa: E402
from franka_msgs.msg import FrankaRobotState                    # noqa: E402
from geometry_msgs.msg import PoseStamped                       # noqa: E402
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue  # noqa: E402
from rcl_interfaces.srv import GetParameters, SetParametersAtomically  # noqa: E402
from sensor_msgs.msg import JointState                          # noqa: E402
from std_srvs.srv import Trigger                                # noqa: E402

import core                                                     # noqa: E402
import grip_logic as G                                          # noqa: E402
import insert_logic as IL                                       # noqa: E402
from state_relay import start_throttle, stop_throttle           # noqa: E402

RATE_HZ = 50.0
DEFAULTS = {
    'equilibrium_topic': '/cartesian_impedance_stroke_controller/equilibrium_pose',
    'impedance_controller': core.IMPEDANCE_CONTROLLER,
    'tracking_raw_pose_topic': '/aruco/pose_raw',
    'tracking_z_floor_m': 0.10,
    'tracking_box_x_m': [0.20, 0.80],
    'tracking_box_y_m': [-0.45, 0.45],
    'tracking_box_z_max_m': 0.80,
    'tracking_joint_lower': [-2.7437, -1.7837, -2.9007, -3.0421, -2.8065, 0.5445, -3.0159],
    'tracking_joint_upper': [2.7437, 1.7837, 2.9007, -0.1518, 2.8065, 4.5169, 3.0159],
    'grip_base_frame': 'fr3_link0',
    'grip_tcp_frame': 'fr3_hand_tcp',
    'grip_cube_m': 0.055,
    'grip_open_margin_m': 0.020,
    'grip_depth_m': 0.025,
    'grip_approach_m': 0.10,
    'grip_lift_m': 0.05,
    'grip_force_n': 20.0,
    'grip_epsilon_m': 0.008,
    'grip_travel_mps': 0.04,
    'grip_descend_mps': 0.015,
    'grip_turn_radps': 0.4,
    'grip_contact_n': 10.0,
    'grip_tol_m': 0.003,
    'grip_tol_deg': 3.0,
    'grip_settle_s': 8.0,
    'grip_ki': 0.5,
    'grip_raw_timeout_s': 0.25,
    'grip_joint_margin_rad': 0.05,
    'grip_arrive_window_m': 0.015,
    'grip_target_topic': '/aruco/target_pose_raw',
    'grip_target_offset_m': [0.0, 0.0],
    'grip_target_slots_m': [-0.06, 0.0, 0.06, 0.0],
    'grip_target_slot': 1.0,        # a double: the panel's parameter writer sends numbers as doubles
    'grip_target_finger_axis': 'y',
    'grip_target_max_age_s': 600.0,
    'grip_target_max_tilt_deg': 10.0,
    'grip_surface_normal': 'level',
    'grip_carry_clearance_m': 0.03,
    # --- peg-in-hole (INSERTION_PLAN.md): the kit, then insert_logic's thresholds
    'insert_hole': 1.0,                 # 1, 2 or 3 (a double: the panel sends doubles)
    'insert_holes_marker_m': [-0.030, 0.0276, 0.0006, 0.0, 0.0276, 0.0006,
                              0.030, 0.0276, 0.0006],
    'insert_hole_depth_m': 0.025,
    'insert_peg_diameter_m': 0.020,
    'insert_grip_from_tip_m': 0.045,
    'insert_grasp_force_n': 40.0,
    'insert_k_pos_tool': [400.0, 400.0, 800.0],
    'insert_k_rot_tool': [15.0, 15.0, 30.0],
    'insert_damping_ratio': 1.0,
    'insert_target_max_age_s': 120.0,
    'insert_approach_tol_m': 0.003,
    'insert_approach_tol_deg': 0.5,
    'insert_approach_settle_s': 15.0,
    **{f'insert_{f}': float(getattr(IL.InsertParams(), f))
       for f in IL.InsertParams.__dataclass_fields__},
}
FRICTION_N = 6.5                 # tracking_law kFrictionBreakawayN
FRICTION_NM = 0.6                # tracking_law kFrictionBreakawayNm
LEAD_FORCE_MAX_N = 15.0          # tracking_law kLeadForceMaxN, per tool axis here
LEAD_TORQUE_MAX_NM = 1.5         # the track profile's 0.017 rad * 90 Nm/rad
Q7_PREDICT_SLACK_RAD = 0.15     # PLACE AT B: extra joint-7 room for the predicted wrist turn
STOP_GRACE_S = 1.0               # a STOP this recent refuses a GRIP/PLACE that follows it


class Stopped(Exception):
    pass


class Failed(Exception):
    pass


def pose_of(msg_pose):
    p = msg_pose.position
    q = msg_pose.orientation
    return np.array([p.x, p.y, p.z]), core.q2R(q.x, q.y, q.z, q.w)


class GripNode(Node):
    def __init__(self):
        super().__init__('grip_node', automatically_declare_parameters_from_overrides=True)
        for name, value in DEFAULTS.items():
            if not self.has_parameter(name):
                self.declare_parameter(name, value)
        cb = ReentrantCallbackGroup()
        self._lock = threading.Lock()
        self._state = None               # (ee (p, R), F_ext (3,) N, q, monotonic)
        self._raw = []                   # [(PoseStamped, monotonic)]
        self._traw = []                  # the same for target marker B
        self.target = None               # (p, R, wall time) of B in the base frame
        self._last_status = ('idle', '', 'ready', DiagnosticStatus.OK)
        self._report_lock = threading.Lock()     # one status at a time, newest wins
        self._reported_t = -math.inf
        self._ee_hist = collections.deque(maxlen=60)   # (monotonic, p, R), ~1.2 s at 50 Hz
        self._busy = threading.Lock()
        self._stop = threading.Event()
        self._stop_t = -math.inf         # monotonic time of the last ~/stop
        self.holding = None              # (grasp tcp pose, marker R, T_tcp_ee) while gripped
        self.peg = False                 # GRASP PEG closed the Hand on the peg
        self.peg_unknown = False         # started with the Hand closed at the peg's width
        self.peg_ctx = None              # (top, axis, R, L, T_tcp_ee) of the run in progress
        self.slew_mps = 0.05             # the controller's setpoint slew (relax waits on it)
        self.insert_gains_on = False     # the insert gains went out: a restore is owed
        self.pending_gains = None        # gains a run could not put back (owed to the next)
        self._machine = None             # the Inserter of the run in progress
        self.inserted = None             # (top, axis, R, T_tcp_ee) while the peg is in the block
        self.last_eq = None              # the equilibrium last published, this sequence
        self.logf = None

        self.tf = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf, self)
        self.eq_pub = self.create_publisher(PoseStamped, self.p('equilibrium_topic'), 10)
        self.status_pub = self.create_publisher(
            DiagnosticStatus, '~/status',
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.relay = start_throttle(core.ROBOT_STATE_TOPIC, '/grip_node/robot_state',
                                    hz=RATE_HZ, node_name='grip_node_relay')
        self.create_subscription(FrankaRobotState, '/grip_node/robot_state', self._state_cb,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
                                 callback_group=cb)
        self.create_subscription(PoseStamped, self.p('tracking_raw_pose_topic'), self._raw_cb,
                                 10, callback_group=cb)
        self.create_subscription(PoseStamped, self.p('grip_target_topic'), self._traw_cb,
                                 10, callback_group=cb)
        self.create_timer(0.2, self._update_target, callback_group=cb)
        self._hand_seen = False
        self._hand = None                # (finger width m, monotonic) from franka_gripper
        self._mode = None                # robot_mode of the last robot state
        self._gap_max = 0.0              # largest published-equilibrium-to-arm gap since relax
        self.create_subscription(JointState, '/franka_gripper/joint_states', self._hand_cb, 1,
                                 callback_group=cb)
        imp = self.p('impedance_controller')
        self.get_params_cli = self.create_client(GetParameters, f'/{imp}/get_parameters',
                                                 callback_group=cb)
        self.set_params_cli = self.create_client(
            SetParametersAtomically, f'/{imp}/set_parameters_atomically', callback_group=cb)
        self.move_ac = ActionClient(self, Move, '/franka_gripper/move', callback_group=cb)
        self.grasp_ac = ActionClient(self, Grasp, '/franka_gripper/grasp', callback_group=cb)
        self.create_service(Trigger, '~/grip', self._grip_srv, callback_group=cb)
        self.create_service(Trigger, '~/place', self._place_srv, callback_group=cb)
        self.create_service(Trigger, '~/place_at_target', self._place_at_srv, callback_group=cb)
        self.create_service(Trigger, '~/stop', self._stop_srv, callback_group=cb)
        self.create_service(Trigger, '~/grasp_peg', self._grasp_peg_srv, callback_group=cb)
        self.create_service(Trigger, '~/insert', self._insert_srv, callback_group=cb)
        self.create_service(Trigger, '~/extract', self._extract_srv, callback_group=cb)
        self.create_service(Trigger, '~/release_peg', self._release_peg_srv, callback_group=cb)
        self.report('idle', '', 'ready')
        self.get_logger().info('grip_node ready: ~/grip, ~/place, ~/place_at_target, '
                               '~/grasp_peg, ~/insert, ~/extract, ~/release_peg, ~/stop')

    # ------------------------------------------------------------ inputs

    def p(self, name):
        return self.get_parameter(name).value

    def _state_cb(self, m):
        ee = pose_of(m.o_t_ee.pose)
        f = m.o_f_ext_hat_k.wrench.force
        now = time.monotonic()
        with self._lock:
            self._mode = m.robot_mode
            self._state = (ee, np.array([f.x, f.y, f.z]),
                           list(m.measured_joint_state.position), now)
            self._ee_hist.append((now, ee[0], ee[1]))

    def _hand_cb(self, m):
        """Once, at startup: a Hand already closed at the peg's width may hold
        the peg (grip_node restarted) - INSERT, EXTRACT and GRIP refuse until
        RELEASE PEG or GRASP PEG settles it."""
        if len(m.position) < 2:
            return
        width = abs(m.position[0]) + abs(m.position[1])
        self._hand = (width, time.monotonic())
        if self._hand_seen:
            return
        self._hand_seen = True
        if (not self.peg and not self.holding
                and abs(width - self.p('insert_peg_diameter_m')) < 0.003):
            self.peg_unknown = True
            self.get_logger().warn(self.PEG_UNKNOWN)
            self.report('idle', '', self.PEG_UNKNOWN, DiagnosticStatus.WARN)

    def _raw_cb(self, m):
        now = time.monotonic()
        with self._lock:
            self._raw = [(r, t) for r, t in self._raw if now - t < 1.0] + [(m, now)]

    def _traw_cb(self, m):
        now = time.monotonic()
        with self._lock:
            self._traw = [(r, t) for r, t in self._traw if now - t < 1.0] + [(m, now)]

    def _arm_still(self, window_s=0.5):
        """The EE moved under 1 mm and 0.5 deg over the last window_s. An
        eye-in-hand sighting taken while moving carries the capture-latency
        error (v * dt) in the base frame, and passes the scatter check."""
        now = time.monotonic()
        with self._lock:
            hist = [h for h in self._ee_hist if now - h[0] <= window_s]
        if len(hist) < 5 or now - hist[-1][0] > 0.1:
            return False
        p0, R0 = hist[0][1], hist[0][2]
        return all(np.linalg.norm(p - p0) < 0.001 and
                   G.rotation_angle(R @ R0.T) < math.radians(0.5) for _, p, R in hist)

    def _update_target(self):
        """Remember B whenever it is steadily in view WITH THE ARM STILL: it
        is static on the table, so a still sighting from before the pick stays
        good (up to grip_target_max_age_s), and a moving one never replaces it."""
        now = time.monotonic()
        with self._lock:
            raw = [r for r, t in self._traw if now - t < 0.5]
        if len(raw) >= 3 and self._arm_still():
            try:
                p, R = self.base_pose_of(raw, 'target B')
                self.target = (p, R, time.time())
            except Failed:
                pass
        # Refresh the latched status (B's age and place) at most once a
        # second, rate-limited by the last REPORT - not by the last sighting.
        if self.target is not None and now - self._reported_t > 1.0:
            self.report_again()

    def report_again(self):
        with self._report_lock:
            self._publish_status(*self._last_status)

    def check_mode(self):
        """Refuse to go on once the robot left MOVE (a reflex, the user stop):
        the controller is no longer driving, whatever this node publishes."""
        mode = self._mode
        if mode is not None and mode != core.MODE_MOVE:
            raise Failed(f'the robot left MOVE ({core.ROBOT_MODES.get(mode, mode)}) - a reflex '
                         'or the user stop; RECOVER, then start again')

    def hand_width(self, max_age_s=1.0):
        """The Hand's finger width (m) if franka_gripper reported it lately."""
        h = self._hand
        return h[0] if h is not None and time.monotonic() - h[1] < max_age_s else None

    def hand_width_after(self, t, wait_s=0.5):
        """The first width franka_gripper reports after monotonic time t
        (None if it reports nothing within wait_s)."""
        t_end = time.monotonic() + wait_s
        while time.monotonic() < t_end:
            h = self._hand
            if h is not None and h[1] > t:
                return h[0]
            time.sleep(0.02)
        return None

    def state(self):
        with self._lock:
            s = self._state
        if s is None or time.monotonic() - s[3] > 0.1:
            raise Failed('no fresh robot state - is the driver (T1) up?')
        return s

    # ------------------------------------------------------------ outputs

    def report(self, state, step, reason, level=DiagnosticStatus.OK):
        # One lock over 'remember' and 'publish': the target timer's
        # re-publish can never land after, and so hide, a newer report.
        with self._report_lock:
            self._last_status = (state, step, reason, level)
            self._publish_status(state, step, reason, level)

    def _publish_status(self, state, step, reason, level):
        self._reported_t = time.monotonic()
        msg = DiagnosticStatus(name='grip_node', level=level, message=reason)
        msg.values = [KeyValue(key='state', value=state), KeyValue(key='step', value=step),
                      KeyValue(key='holding', value='true' if self.holding else 'false'),
                      KeyValue(key='peg', value='unknown' if self.peg_unknown
                               else 'true' if self.peg else 'false'),
                      KeyValue(key='inserted', value='true' if self.inserted else 'false'),
                      KeyValue(key='reason', value=reason)]
        tgt = getattr(self, 'target', None)
        if tgt is not None:
            msg.values += [KeyValue(key='target_t', value=f'{tgt[2]:.3f}'),
                           KeyValue(key='target_xy_mm',
                                    value=f'{tgt[0][0]*1000:.0f}, {tgt[0][1]*1000:.0f}')]
        self.status_pub.publish(msg)

    def publish(self, pose):
        m = PoseStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = self.p('grip_base_frame')
        (m.pose.position.x, m.pose.position.y, m.pose.position.z) = (float(v) for v in pose[0])
        (m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z,
         m.pose.orientation.w) = G.R2q(pose[1])
        self.eq_pub.publish(m)
        self.last_eq = pose
        with self._lock:
            s = self._state
        if s is not None:                   # how far the controller may still have to slew
            self._gap_max = max(self._gap_max, float(np.linalg.norm(pose[0] - s[0][0])))

    def trace(self, rec):
        if self.logf is not None:
            rec['t'] = time.time()
            self.logf.write(json.dumps(rec, default=lambda v: np.asarray(v).tolist()) + '\n')
            self.logf.flush()

    def hold(self):
        """Publish where the arm is: the controller's slew converges on it."""
        try:
            self.publish(self.state()[0])
        except Failed:
            pass

    # ------------------------------------------------------------ services

    def _stop_srv(self, _req, res):
        self._stop_t = time.monotonic()
        self._stop.set()
        res.success, res.message = True, 'grip stopping - holding where the arm is'
        return res

    def _grip_srv(self, _req, res):
        return self._run(res, 'grip', self.grip)

    def _place_srv(self, _req, res):
        return self._run(res, 'place', self.place)

    def _place_at_srv(self, _req, res):
        return self._run(res, 'place at B', self.place_at_target)

    def _grasp_peg_srv(self, _req, res):
        return self._run(res, 'grasp peg', self.grasp_peg)

    def _insert_srv(self, _req, res):
        return self._run(res, 'insert', self.insert)

    def _extract_srv(self, _req, res):
        return self._run(res, 'extract', self.extract)

    def _release_peg_srv(self, _req, res):
        return self._run(res, 'release peg', self.release_peg)

    def _run(self, res, name, fn):
        if not self._busy.acquire(blocking=False):
            res.success, res.message = False, 'grip_node is already running a sequence'
            return res
        try:
            # A STOP NOW that overtook this request (a separate service, no
            # ordering) must not be cleared and forgotten.
            if time.monotonic() - self._stop_t < STOP_GRACE_S:
                res.success, res.message = False, f'{name} not started - STOP NOW came just before it'
                self.report('stopped', '', res.message, DiagnosticStatus.WARN)
                return res
            self._stop.clear()
            self.last_eq = None
            try:
                folder = core.trace_dir()
                folder.mkdir(parents=True, exist_ok=True)
                self.logf = (folder / f'grip_{datetime.datetime.now():%Y%m%d_%H%M%S_%f}.jsonl'
                             ).open('x')
            except OSError as e:
                res.success, res.message = False, f'{name} not started: cannot write its log ({e})'
                self.report('failed', '', res.message, DiagnosticStatus.WARN)
                return res
            try:
                self.trace({'rec': 'start', 'what': name,
                            'params': {k: self.p(k) for k in DEFAULTS}})
                msg = fn()
                res.success, res.message = True, msg
                self.report('holding' if self.holding else 'idle', '', msg)
            except Stopped:
                self.hold()
                res.success, res.message = False, f'{name} stopped - holding where the arm is'
                self.report('stopped', '', res.message, DiagnosticStatus.WARN)
            except Failed as e:
                self.hold()
                res.success, res.message = False, f'{name} refused/failed: {e}'
                self.report('failed', '', res.message, DiagnosticStatus.WARN)
            except Exception as e:                              # noqa: BLE001
                self.hold()
                res.success, res.message = False, f'{name} crashed: {e!r} - holding'
                self.report('failed', '', res.message, DiagnosticStatus.ERROR)
            finally:
                self.trace({'rec': 'end', 'ok': res.success, 'msg': res.message})
                self.logf.close()
                self.logf = None
        finally:
            self._busy.release()
        self.get_logger().info(res.message)
        return res

    # ------------------------------------------------------------ the sequences

    def grip(self):
        if self.holding:
            raise Failed('already holding a cube - PLACE it first')
        if self.peg or self.peg_unknown:
            raise Failed('holding the peg (or maybe: see the status) - RELEASE PEG first')
        cube, margin = self.p('grip_cube_m'), self.p('grip_open_margin_m')
        why = G.cube_problem(cube, margin)
        if why:
            raise Failed(why)
        self.check_controller()
        marker = self.marker_in_base()
        src = self.p('grip_surface_normal')
        tilt = G.target_tilt_deg(marker[1])
        if src == 'level' and tilt > self.p('grip_target_max_tilt_deg'):
            raise Failed(f'the cube leans {tilt:.0f} deg - grip_surface_normal is level, so it '
                         'must stand on a level surface')
        measured_R = marker[1]
        try:
            marker = (marker[0], G.surface_frame(marker[1], src))
        except ValueError as e:
            raise Failed(str(e))
        t_tcp_ee = self.tool_offset()
        ee_now = self.state()[0]
        tcp_now = G.compose(ee_now, G.inverse(t_tcp_ee))
        grasp = G.grasp_tcp(marker[0], marker[1], tcp_now[1],
                            G.grasp_depth(cube, self.p('grip_depth_m')))
        approach = G.above(grasp, marker[1], self.p('grip_approach_m'))
        lift = G.above(grasp, marker[1], self.p('grip_lift_m'))
        for name, pose in (('approach', approach), ('grasp', grasp), ('lift', lift)):
            self.check_target(name, G.compose(pose, t_tcp_ee))
        # 'marker' is the frame the grip used; the camera's own rotation
        # (the PnP tilt that 'level' discards) is kept beside it.
        self.trace({'rec': 'plan', 'marker': marker, 'marker_R_measured': measured_R,
                    'surface_normal': src, 'marker_tilt_deg': tilt,
                    'grasp': grasp, 'approach': approach,
                    'lift': lift, 't_tcp_ee': t_tcp_ee})
        self.step('open', lambda: self.hand_move(G.open_width(cube, margin)))
        self.step('approach', lambda: self.move_to(approach, t_tcp_ee, self.p('grip_travel_mps')))
        self.step('descend', lambda: self.move_to(grasp, t_tcp_ee, self.p('grip_descend_mps'),
                                                  contact='hold'))
        # From here the Hand may close on the cube whatever else happens (a
        # STOP leaves a grasp where it got to), so assume it holds: PLACE is
        # then the way out, and it is harmless if the fingers are open.
        self.holding = (grasp, marker[1], t_tcp_ee)
        try:
            self.step('grasp', lambda: self.hand_grasp(cube))
        except Failed as e:
            self.holding = None
            self.hand_move(G.open_width(cube, margin))
            self.move_to(approach, t_tcp_ee, self.p('grip_travel_mps'))
            raise Failed(f'{e} - opened and backed off above the cube') from None
        self.step('lift', lambda: self.move_to(lift, t_tcp_ee, self.p('grip_travel_mps')))
        return f'gripped the {cube*1000:.0f} mm cube and lifted it {self.p("grip_lift_m")*1000:.0f} mm'

    def place(self):
        if not self.holding:
            raise Failed('not holding a cube')
        grasp, marker_R, t_tcp_ee = self.holding
        self.check_controller()
        approach = G.above(grasp, marker_R, self.p('grip_approach_m'))
        for name, pose in (('approach', approach), ('set-down', grasp)):
            self.check_target(name, G.compose(pose, t_tcp_ee))
        # Over the set-down point first, whatever the arm did since GRIP:
        # never a long diagonal with the cube at table height.
        self.step('over', lambda: self.move_to(approach, t_tcp_ee, self.p('grip_travel_mps'),
                                               contact='hold'))
        self.step('lower', lambda: self.move_to(grasp, t_tcp_ee, self.p('grip_descend_mps'),
                                                contact='arrive'))
        self.step('open', lambda: self.hand_move(
            G.open_width(self.p('grip_cube_m'), self.p('grip_open_margin_m'))))
        self.holding = None
        self.step('retreat', lambda: self.move_to(approach, t_tcp_ee, self.p('grip_travel_mps')))
        return 'placed the cube and backed off above it'

    def place_at_target(self):
        if not self.holding:
            raise Failed('not holding a cube')
        tgt = self.target
        if tgt is None:
            raise Failed('target B has not been seen - bring it into the camera view once')
        age = time.time() - tgt[2]
        if age > self.p('grip_target_max_age_s'):
            raise Failed(f'target B was last seen {age:.0f} s ago - bring it into view again')
        tilt = G.target_tilt_deg(tgt[1])
        if tilt > self.p('grip_target_max_tilt_deg'):
            raise Failed(f'target B leans {tilt:.0f} deg - it must lie flat on the table')
        _grasp, _marker_R, t_tcp_ee = self.holding
        cube = self.p('grip_cube_m')
        slot = self.p('grip_target_slot')
        trim = self.p('grip_target_offset_m')
        src = self.p('grip_surface_normal')
        target_R_measured = tgt[1]
        try:
            tgt = (tgt[0], G.surface_frame(tgt[1], src), tgt[2])
            sx, sy = G.slot_offset(self.p('grip_target_slots_m'), slot)
            slot = int(slot)
            self.check_controller()
            ee, _f, q, _t = self.state()
            tcp_now = G.compose(ee, G.inverse(t_tcp_ee))
            place = G.place_tcp(tgt[0], tgt[1], (sx + trim[0], sy + trim[1]), cube,
                                G.grasp_depth(cube, self.p('grip_depth_m')), tcp_now[1],
                                self.p('grip_target_finger_axis'))
        except ValueError as e:
            raise Failed(str(e))
        # Two finger directions 180 deg apart leave up to 90 deg of wrist
        # turn for the carry, and joint limits are otherwise only checked
        # while moving: pick the way joint 7 has room for, or refuse now.
        lo, hi = self.p('tracking_joint_lower')[6], self.p('tracking_joint_upper')[6]
        R = G.wrist_choice(tcp_now[1], place[1], q[6], lo, hi,
                           self.p('grip_joint_margin_rad') + Q7_PREDICT_SLACK_RAD)
        if R is None:
            raise Failed(f'joint 7 ({math.degrees(q[6]):.0f} deg) has no room to turn the cube '
                         'to either finger direction at B - re-grip with the wrist nearer '
                         'the middle of its range')
        place = (place[0], R)
        approach = G.above(place, tgt[1], self.p('grip_approach_m'))
        rise, across, _ = G.carry_path(tcp_now, approach, self.p('grip_carry_clearance_m'))
        for name, pose in (('rise', rise), ('carry', across), ('approach', approach),
                           ('set-down', place)):
            self.check_target(name, G.compose(pose, t_tcp_ee))
        self.trace({'rec': 'plan', 'target': tgt[:2], 'target_age_s': age, 'slot': slot,
                    'target_R_measured': target_R_measured, 'surface_normal': src,
                    'target_tilt_deg': tilt,
                    'slot_xy_m': [sx + trim[0], sy + trim[1]], 'place': place,
                    'approach': approach, 'rise': rise, 'across': across})
        travel = self.p('grip_travel_mps')
        self.step('rise', lambda: self.move_to(rise, t_tcp_ee, travel, contact='hold'))
        self.step('carry', lambda: self.move_to(across, t_tcp_ee, travel, contact='hold'))
        self.step('over B', lambda: self.move_to(approach, t_tcp_ee, travel, contact='hold'))
        self.step('lower', lambda: self.move_to(place, t_tcp_ee, self.p('grip_descend_mps'),
                                                contact='arrive'))
        self.step('open', lambda: self.hand_move(G.open_width(cube, self.p('grip_open_margin_m'))))
        self.holding = None
        self.step('retreat', lambda: self.move_to(approach, t_tcp_ee, travel))
        return (f'placed the cube in slot {slot} of target B (B at {tgt[0][0]*1000:.0f}, '
                f'{tgt[0][1]*1000:.0f} mm) and backed off above it')

    # ------------------------------------------------------------ peg-in-hole

    PEG_UNKNOWN = ('grip_node started with the Hand closed at the peg\'s width: it may hold the '
                   'peg, maybe in the block - RELEASE PEG (hold the peg), or GRASP PEG again')

    def grasp_peg(self):
        """Close the Hand on the peg the operator holds between the open fingers."""
        if self.holding:
            raise Failed('holding a cube - PLACE it first')
        if self.inserted:
            raise Failed('the peg is in the block - EXTRACT it (or RELEASE PEG) first')
        d = self.p('insert_peg_diameter_m')
        # From here the Hand may close on the peg whatever happens (a STOP
        # leaves the grasp where it got to): assume it holds, as GRIP does,
        # so RELEASE PEG stays the way out.
        self.peg, self.peg_unknown = True, False
        try:
            self.step('grasp', lambda: self.hand_grasp(d, self.p('insert_grasp_force_n')))
        except (Failed, Stopped):
            # The fingers say whether they hold it; without them, a refused
            # grasp means nothing between them, a stopped one may.
            w = self.hand_width_after(time.monotonic())
            self.peg = (abs(w - d) < 0.003) if w is not None else not isinstance(
                sys.exc_info()[1], Failed)
            raise
        w = self.hand_width_after(time.monotonic())
        if w is not None and abs(w - d) >= 0.003:
            self.peg = False
            raise Failed(f'the Hand closed at {w*1000:.1f} mm, not on the {d*1000:.0f} mm peg')
        self.inserted = self.peg_in_block_now()
        return f'grasped the {d*1000:.0f} mm peg' + (
            ' - it is in the block: EXTRACT it' if self.inserted else '')

    def release_peg(self):
        """Open the Hand, the spring relaxed first. A peg released in the block
        stays there."""
        if self.holding:
            raise Failed('holding a cube, not the peg - PLACE it')
        self.relax()
        self.step('open', lambda: self.hand_move(
            self.p('insert_peg_diameter_m') + self.p('grip_open_margin_m')))
        left = ' - the peg stays in the block' if self.inserted else ''
        self.peg, self.peg_unknown, self.inserted = False, False, None
        return 'opened the Hand' + left

    def peg_in_block_now(self):
        """Is the held peg's tip at or below the block's top, over the block?
        Then it may be in a hole: (top, axis, R, T_tcp_ee) of the nearest one,
        for EXTRACT. Asked after GRASP PEG and before every INSERT - so a lost
        state (a restart, a RELEASE and re-grasp) cannot start an approach
        with the peg in a hole."""
        if self.target is None:
            return None
        try:
            t_tcp_ee = self.tool_offset()
        except Failed:
            return None
        with self._lock:
            s = self._state
        if s is None:
            return None
        tcp = G.compose(s[0], G.inverse(t_tcp_ee))
        tip = tcp[0] + tcp[1][:, 2] * self.p('insert_grip_from_tip_m')
        R = G.surface_frame(self.target[1], 'level')
        holes = self.p('insert_holes_marker_m')
        best = None
        for k in range(len(holes) // 3):
            top = self.target[0] + R @ np.array(holes[3 * k:3 * k + 3], dtype=float)
            axis = -R[:, 2]
            r = tip - top
            d = float(r @ axis)
            lat = float(np.linalg.norm(r - axis * d))
            if d > -self.p('insert_top_tol_m') and lat < 0.06 and (best is None or lat < best[0]):
                best = (lat, top, axis)
        if best is None:
            return None
        return best[1], best[2], IL.tool_rotation(best[2], tcp[1]), t_tcp_ee

    def insert_params(self):
        return IL.InsertParams(**{f: self.p(f'insert_{f}')
                                  for f in IL.InsertParams.__dataclass_fields__})

    def hole_in_base(self):
        """(top, axis, i) of the selected hole: the block's marker (the target
        marker, seen with the arm still), LEVELLED whatever grip_surface_normal
        says (the PnP normal is 2-5 deg off; a 0.5 mm hole allows ~1 deg), and
        the kit's marker -> hole offset."""
        tgt = self.target
        if tgt is None:
            raise Failed('the hole block has not been seen - bring its marker into view '
                         '(launch with target_marker_id:=3)')
        age = time.time() - tgt[2]
        if age > self.p('insert_target_max_age_s'):
            raise Failed(f'the hole block was last seen {age:.0f} s ago - bring it into view')
        if G.target_tilt_deg(tgt[1]) > self.p('grip_target_max_tilt_deg'):
            raise Failed('the hole block leans - it must lie flat on the table')
        R = G.surface_frame(tgt[1], 'level')
        holes = self.p('insert_holes_marker_m')
        i = int(round(self.p('insert_hole')))
        if not 1 <= i <= len(holes) // 3:
            raise Failed(f'no hole {i} on the block')
        off = np.array(holes[3 * i - 3:3 * i], dtype=float)
        return tgt[0] + R @ off, -R[:, 2], i

    def set_gains(self, kp, kr, zeta):
        """Write the three gains in ONE atomic call (all or nothing)."""
        def dbl_array(name, v):
            return Parameter(name=name, value=ParameterValue(
                type=ParameterType.PARAMETER_DOUBLE_ARRAY,
                double_array_value=[float(x) for x in v]))
        req = SetParametersAtomically.Request(parameters=[
            dbl_array('k_pos_tool', kp), dbl_array('k_rot_tool', kr),
            Parameter(name='damping_ratio', value=ParameterValue(
                type=ParameterType.PARAMETER_DOUBLE, double_value=float(zeta)))])
        if not self.set_params_cli.wait_for_service(timeout_sec=1.0):
            raise Failed(f'{self.p("impedance_controller")} is not answering')
        fut = self.set_params_cli.call_async(req)
        t0 = time.monotonic()
        while not fut.done() and time.monotonic() - t0 < 2.0:
            time.sleep(0.01)
        r = fut.result() if fut.done() else None
        if r is None or not r.result.successful:
            raise Failed('the controller refused the gains: '
                         + (r.result.reason if r is not None else 'no answer'))
        self.k_pos_axes, self.k_rot_axes = np.array(kp, float), np.array(kr, float)

    def peg_approach(self, top, axis, R, L, prm, depth, t_tcp_ee):
        """The approach pose, after checking every equilibrium the run may
        command against the floor and the box: the approach, the deepest
        (the top touched up to top_tol deeper, the hole, the overshoot, the
        lead) and the search's widest (spiral + its lead) - so the block too
        low is refused BEFORE anything moves."""
        approach = (top - axis * (prm.approach_m + L), R)
        a, u, v = IL.hole_frame(axis)
        deep = prm.top_tol_m + depth + prm.overshoot_m + prm.lead_m
        wide = prm.spiral_radius_m + prm.search_lead_max_m
        poses = [('approach', approach), ('deepest', (top + a * (deep - L), R))]
        poses += [('search', (top + a * (prm.top_tol_m + prm.lead_m - L) + w * wide, R))
                  for w in (u, -u, v, -v)]
        for name, pose in poses:
            try:
                self.check_target(name, G.compose(pose, t_tcp_ee))
            except Failed as e:
                floor = self.p('tracking_z_floor_m')
                low = float(top[2]) + floor - float(G.compose(poses[1][1], t_tcp_ee)[0][2])
                raise Failed(f'{e}' + (f' - raise the block: its top must be at least '
                                       f'{low*1000:.0f} mm (base z) for the insertion'
                                       if name == 'deepest' else '')) from None
        return approach

    def insert(self):
        if self.peg_unknown:
            raise Failed(self.PEG_UNKNOWN)
        if not self.peg:
            raise Failed('GRASP PEG first')
        if self.inserted:
            raise Failed('the peg is in the block - EXTRACT it first')
        w = self.hand_width()
        if w is not None and abs(w - self.p('insert_peg_diameter_m')) >= 0.003:
            raise Failed(f'the Hand is at {w*1000:.1f} mm, not on the peg - GRASP PEG again')
        self.check_controller()
        snapshot = self.operator_gains()
        top, axis, i = self.hole_in_base()
        here = self.peg_in_block_now()
        if here is not None:
            self.inserted = here
            raise Failed('the peg tip is at the block\'s top or below it - EXTRACT it first')
        prm = self.insert_params()
        L, depth = self.p('insert_grip_from_tip_m'), self.p('insert_hole_depth_m')
        t_tcp_ee = self.tool_offset()
        tcp_now = G.compose(self.state()[0], G.inverse(t_tcp_ee))
        # Yaw: the camera's side of the hand (tool +X) toward the block's
        # marker, so the close-up sighting at the approach sees it beside the
        # peg (any yaw suits a round peg).
        R = IL.tool_rotation_facing(axis, tcp_now[1], self.target[0] - top)
        approach = self.peg_approach(top, axis, R, L, prm, depth, t_tcp_ee)
        # Up, across, down - never a diagonal with the peg low (as PLACE AT B).
        rise, across, _ = G.carry_path(tcp_now, approach, self.p('grip_carry_clearance_m'))
        for name, pose in (('rise', rise), ('carry', across)):
            self.check_target(name, G.compose(pose, t_tcp_ee))
        self.trace({'rec': 'plan', 'hole': i, 'top': top, 'axis': axis, 'R': R,
                    'approach': approach, 'insert_params': prm.__dict__})
        self.peg_ctx = (top, axis, R, L, t_tcp_ee)
        self._machine = None
        try:
            # The approach at the operator's gains (stiffer: it settles tighter
            # against friction); the soft insert gains only from the approach on,
            # switched with the arm still and the spring relaxed.
            travel = self.p('grip_travel_mps')
            self.step('rise', lambda: self.move_to(rise, t_tcp_ee, travel, contact='hold'))
            self.step('carry', lambda: self.move_to(across, t_tcp_ee, travel, contact='hold'))
            # Settle tight: a start 3 mm off the axis or 3 deg tilted (the
            # usual tolerances) jams the 0.2 / 0.1 mm holes.
            self.step('approach', lambda: self.move_to(
                approach, t_tcp_ee, travel, contact='hold',
                tol_m=self.p('insert_approach_tol_m'), tol_deg=self.p('insert_approach_tol_deg'),
                settle_s=self.p('insert_approach_settle_s')))
            top, axis, R = self.refine_hole(top, axis, R, approach, L, prm, depth, t_tcp_ee)
            self.peg_ctx = (top, axis, R, L, t_tcp_ee)
            self.relax()
            self.set_insert_gains()
            self._machine = IL.Inserter(top, axis, depth, prm)
            out = self.run_peg('descend', self._machine, axis, R, L, t_tcp_ee)
        except BaseException as e:
            self.finish_peg(snapshot, e)
            raise
        warn = self.finish_peg(snapshot)
        if out.outcome in (IL.SEATED, IL.SEATED_NO_FORCE):
            return f'hole {i}: {out.outcome} ({out.note})' + (f' - {warn}' if warn else '')
        raise Failed(f'hole {i}: {out.outcome} - {out.note}; relaxed where the arm is, the Hand '
                     'stays closed' + (' - the peg is at the block: EXTRACT it'
                                       if self.inserted else '') + (f' - {warn}' if warn else ''))

    def extract(self):
        if self.peg_unknown:
            raise Failed(self.PEG_UNKNOWN)
        if not self.inserted:
            raise Failed('no peg in the block (INSERT first)')
        top, axis, R, t_tcp_ee = self.inserted
        L = self.p('insert_grip_from_tip_m')
        self.check_controller()
        snapshot = self.operator_gains()
        self.peg_ctx = (top, axis, R, L, t_tcp_ee)
        self._machine = None
        try:
            self.set_insert_gains()
            out = self.run_peg('extract', IL.Extractor(top, axis, self.insert_params()),
                               axis, R, L, t_tcp_ee)
        except BaseException as e:
            self.finish_peg(snapshot, e)
            raise
        warn = self.finish_peg(snapshot)
        if out.outcome != 'out':
            raise Failed(f'extract: {out.outcome} - {out.note}; relaxed where the arm is'
                         + (f' - {warn}' if warn else ''))
        return 'pulled the peg out to the approach height' + (f' - {warn}' if warn else '')

    def operator_gains(self):
        """The gains to put back after a run: the operator's in force now -
        or, if an earlier run could not restore them, the ones it owed."""
        if self.pending_gains is not None:
            return self.pending_gains
        return (self.k_pos_axes.copy(), self.k_rot_axes.copy(), self.zeta)

    def set_insert_gains(self):
        self.insert_gains_on = True        # from the request on: the restore is owed
        self.set_gains(self.p('insert_k_pos_tool'), self.p('insert_k_rot_tool'),
                       self.p('insert_damping_ratio'))

    def finish_peg(self, snapshot, err=None):
        """Every INSERT/EXTRACT end, in this order: relax the spring where the
        arm is, note whether the peg is at the block, THEN put the operator's
        gains back (if the insert gains went out) - never a stiffer spring on
        a loaded equilibrium. Returns a warning (normal end) or raises a
        combined one (an exception end) if the gains could not go back."""
        self.relax()
        self.mark_peg_in_block()
        if not self.insert_gains_on:
            return ''
        try:
            self.set_gains(*snapshot)
            self.insert_gains_on, self.pending_gains = False, None
            self.trace({'rec': 'gains_restored'})
            return ''
        except Failed as g:
            self.pending_gains = snapshot           # the next run puts these back
            self.trace({'rec': 'gains_NOT_restored', 'why': str(g)})
            self.get_logger().error(f'the insert gains are STILL IN FORCE: {g}')
            warn = (f'THE INSERT GAINS ARE STILL IN FORCE ({g}): APPLY GAINS before anything '
                    'else')
            if err is None:
                return warn
            why = (str(err) if isinstance(err, Failed) else 'stopped' if isinstance(err, Stopped)
                   else repr(err))
            raise Failed(f'{why} - AND {warn}') from None

    def relax(self):
        """Publish the equilibrium at the measured EE (the last one seen if the
        state is stale) and wait for the controller's slew to get there."""
        with self._lock:
            s = self._state
        if s is None:
            return
        ee = s[0]
        # The controller slews its OWN equilibrium toward each one published,
        # so it may still be as far from the arm as any equilibrium published
        # lately - not only the last (which a run ends AT the tip): wait on
        # the largest gap since the last relax, at the slew in force now.
        dist = max(self._gap_max, float(np.linalg.norm(self.last_eq[0] - ee[0]))
                   if self.last_eq is not None else 0.0)
        self.publish(ee)
        slew = max(self.read_slew(), 0.002)
        wait = min(15.0, 0.1 + 1.2 * dist / slew)
        time.sleep(wait)
        self._gap_max = 0.0
        self.trace({'rec': 'relaxed', 'from_mm': dist * 1000, 'slew_mps': slew, 'wait_s': wait})

    def read_slew(self):
        """setpoint_slew_mps in force now (the speed slider may have moved it);
        the last value read if the controller does not answer within 0.5 s."""
        try:
            if self.get_params_cli.wait_for_service(timeout_sec=0.2):
                fut = self.get_params_cli.call_async(
                    GetParameters.Request(names=['setpoint_slew_mps']))
                t0 = time.monotonic()
                while not fut.done() and time.monotonic() - t0 < 0.5:
                    time.sleep(0.01)
                if fut.done() and fut.result() is not None and fut.result().values:
                    self.slew_mps = fut.result().values[0].double_value or self.slew_mps
        except Exception:                                   # noqa: BLE001
            pass
        return float(self.slew_mps)

    def mark_peg_in_block(self):
        """The peg is in the block whenever its tip ends below the top face -
        a seat, a jam, a stop half-way: then EXTRACT, never another INSERT."""
        ctx = getattr(self, 'peg_ctx', None)
        with self._lock:
            s = self._state
        if ctx is None or s is None:
            return
        top, axis, R, L, t_tcp_ee = ctx
        tcp = G.compose(s[0], G.inverse(t_tcp_ee))
        d = float((tcp[0] + tcp[1][:, 2] * L - top) @ axis)
        # From the top the Inserter touched (vision's is +-4 mm off), and
        # anything within that tolerance of it counts as at the block: then
        # EXTRACT lifts it straight up before anything else moves.
        ref = getattr(self._machine, 'top_ref', 0.0) if self._machine is not None else 0.0
        near = d - ref > -self.p('insert_top_tol_m')
        self.inserted = (top, axis, R, t_tcp_ee) if near else None
        self.trace({'rec': 'peg_in_block', 'depth_mm': d * 1000, 'top_ref_mm': ref * 1000,
                    'in': self.inserted is not None})

    def refine_hole(self, top, axis, R, approach, L, prm, depth, t_tcp_ee):
        """Once at the approach, take the hole from a sighting made there (the
        arm still, the block close): up to 2 s for one newer than the arrival.
        The peg or the narrow field of view may hide it: then the first
        sighting stands (logged). A correction over 15 mm means the two
        sightings disagree (hand-eye scatter is ~8 mm): refuse."""
        arrived = time.time()
        t0 = time.monotonic()
        while time.monotonic() - t0 < 2.0:
            if self._stop.is_set():
                raise Stopped()
            if self.target is not None and self.target[2] > arrived:
                break
            time.sleep(0.05)
        else:
            self.trace({'rec': 'refine', 'seen': False})
            return top, axis, R
        top2, axis2, _ = self.hole_in_base()
        shift = float(np.linalg.norm(top2 - top))
        self.trace({'rec': 'refine', 'seen': True, 'shift_mm': shift * 1000, 'top': top2})
        if shift > 0.015:
            raise Failed(f'the hole moved {shift*1000:.0f} mm between two sightings - '
                         'is the block clamped?')
        R2 = IL.tool_rotation_facing(axis2, R, self.target[0] - top2)
        approach2 = self.peg_approach(top2, axis2, R2, L, prm, depth, t_tcp_ee)
        if shift > self.p('insert_approach_tol_m'):
            self.step('re-approach', lambda: self.move_to(
                approach2, t_tcp_ee, self.p('grip_descend_mps'), contact='hold',
                tol_m=self.p('insert_approach_tol_m'), tol_deg=self.p('insert_approach_tol_deg'),
                settle_s=self.p('insert_approach_settle_s')))
        return top2, axis2, R2

    def force_zero(self, n=10):
        """The force's zero: the mean of n states (~0.2 s), the arm still."""
        fs = []
        for _ in range(n):
            if self._stop.is_set():
                raise Stopped()
            fs.append(self.state()[1])
            time.sleep(1.0 / RATE_HZ)
        return np.mean(fs, axis=0)

    def run_peg(self, step, machine, axis, R, L, t_tcp_ee):
        """Run an Inserter or Extractor on the peg tip at RATE_HZ until it ends.
        It starts from rest: the approach's friction lead released (relax) and
        the force zeroed over 0.2 s. The tip is L along the tool Z below the
        TCP; the machine's equilibrium (for the tip) goes back through the TCP
        to the controller's EE, clamped to the floor and the box like move_to."""
        self.report('busy', step, f'{step}...')
        self.trace({'rec': 'step', 'step': step})
        self.relax()
        f0 = self.force_zero()
        ee0 = self.state()[0]
        tcp0 = G.compose(ee0, G.inverse(t_tcp_ee))
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(tcp0[1][:, 2] @ axis)))))
        self.trace({'rec': 'peg_start', 'tilt_deg': tilt, 'tip': tcp0[0] + tcp0[1][:, 2] * L,
                    'f0': f0})
        floor = self.p('tracking_z_floor_m')
        box = (*self.p('tracking_box_x_m'), *self.p('tracking_box_y_m'),
               self.p('tracking_box_z_max_m'))
        dt = 1.0 / RATE_HZ
        n = seen = 0
        while True:
            if self._stop.is_set():
                raise Stopped()
            ee, force, q, _ = self.state()
            self.check_mode()
            why = G.joint_problem(q, self.p('tracking_joint_lower'),
                                  self.p('tracking_joint_upper'), self.p('grip_joint_margin_rad'))
            if why:
                raise Failed(why)
            tcp = G.compose(ee, G.inverse(t_tcp_ee))
            tip = tcp[0] + tcp[1][:, 2] * L
            dF = force - f0
            cmd = machine.update(time.monotonic(), tip, dF)
            tcp_eq = G.clamp_to_limits(cmd.eq - axis * L, floor, box)
            self.publish(G.compose((tcp_eq, R), t_tcp_ee))
            if n % 5 == 0 or cmd.outcome:
                axial, lateral = IL.axial_lateral(dF, axis)
                self.trace({'rec': 'peg', 'phase': cmd.phase, 'tip': tip, 'eq': cmd.eq,
                            'axial_n': axial, 'lateral_n': lateral})
            events = getattr(machine, 'events', [])
            for ev in events[seen:]:
                self.trace({'rec': 'event', 'what': ev[0], 'note': ev[1]})
                if ev[0] in ('contact', 'drop-in'):
                    self.report('busy', ev[0], ev[1])
            seen = len(events)
            if cmd.outcome:
                self.trace({'rec': 'outcome', 'outcome': cmd.outcome, 'note': cmd.note})
                return cmd
            n += 1
            time.sleep(dt)

    def step(self, name, fn):
        if self._stop.is_set():
            raise Stopped()
        self.report('busy', name, f'{name}...')
        self.trace({'rec': 'step', 'step': name})
        fn()

    # ------------------------------------------------------------ pieces

    def check_controller(self):
        """Holding on the impedance controller, not floating - and its
        stiffness, which the friction integrator is scaled by."""
        if not self.get_params_cli.wait_for_service(timeout_sec=1.0):
            raise Failed(f'{self.p("impedance_controller")} is not answering - HOLD first')
        req = GetParameters.Request(names=['float_mode', 'k_pos_tool', 'k_rot_tool',
                                           'damping_ratio', 'setpoint_slew_mps'])
        fut = self.get_params_cli.call_async(req)
        t0 = time.monotonic()
        while not fut.done() and time.monotonic() - t0 < 2.0:
            time.sleep(0.01)
        if not fut.done() or fut.result() is None or len(fut.result().values) != 5:
            raise Failed('could not read the impedance controller parameters')
        floating, kp, kr, zeta, slew = fut.result().values
        self.zeta = zeta.double_value
        self.slew_mps = slew.double_value or 0.05
        if floating.bool_value:
            raise Failed('the controller is floating - press HOLD first')
        self.k_pos_axes = np.array(list(kp.double_array_value), dtype=float)
        self.k_rot_axes = np.array(list(kr.double_array_value), dtype=float)
        if (self.k_pos_axes.shape != (3,) or self.k_rot_axes.shape != (3,)
                or self.k_pos_axes.min() <= 0.0 or self.k_rot_axes.min() <= 0.0):
            raise Failed('a stiffness in force is zero or missing - apply gains first')

    def marker_in_base(self):
        """The mean of the fresh raw detections, each in the base frame at
        its own image stamp (eye-in-hand: the arm must not have moved)."""
        now = time.monotonic()
        with self._lock:
            raw = [r for r, t in self._raw if now - t < 0.5]
        if not raw or now - max(t for _, t in self._raw) > self.p('grip_raw_timeout_s'):
            raise Failed('no fresh object pose (the marker not in view, or depth_checked not '
                         'agreeing - see the VISION chip) - GRIP reads the cube from it')
        if len(raw) < 3:
            raise Failed(f'only {len(raw)} fresh detection(s) - hold still and try again')
        return self.base_pose_of(raw, 'marker')

    def base_pose_of(self, raw, what):
        """Mean base-frame pose of up to five detections, each through TF at
        its own image stamp; refused if they scatter more than 5 mm."""
        base = self.p('grip_base_frame')
        poses = []
        for r in raw[-5:]:
            try:
                tf = self.tf.lookup_transform(base, r.header.frame_id, r.header.stamp,
                                              timeout=Duration(seconds=0.1))
            except tf2_ros.TransformException as e:
                raise Failed(f'no transform to {base} at the image stamp ({e})') from None
            t = tf.transform
            cam = (np.array([t.translation.x, t.translation.y, t.translation.z]),
                   core.q2R(t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w))
            poses.append(G.compose(cam, pose_of(r.pose)))
        p = np.mean([q[0] for q in poses], axis=0)
        spread = max(float(np.linalg.norm(q[0] - p)) for q in poses)
        if spread > 0.005:
            raise Failed(f'the {what} pose scatters {spread*1000:.1f} mm - hold still')
        return p, poses[-1][1]

    def tool_offset(self):
        """T_tcp_ee: TF's hand TCP against the controller's o_t_ee, the arm still."""
        base, tcp = self.p('grip_base_frame'), self.p('grip_tcp_frame')
        try:
            tf = self.tf.lookup_transform(base, tcp, Time(), timeout=Duration(seconds=0.5))
        except tf2_ros.TransformException as e:
            raise Failed(f'no TF {base} -> {tcp} ({e})') from None
        t = tf.transform
        T_tcp = (np.array([t.translation.x, t.translation.y, t.translation.z]),
                 core.q2R(t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w))
        return G.compose(G.inverse(T_tcp), self.state()[0])

    def check_target(self, name, ee):
        box = (*self.p('tracking_box_x_m'), *self.p('tracking_box_y_m'),
               self.p('tracking_box_z_max_m'))
        why = G.target_problem(ee[0], self.p('tracking_z_floor_m'), box)
        if why:
            raise Failed(f'the {name} pose {why}')

    def move_to(self, tcp_target, t_tcp_ee, speed, contact=None, tol_m=None, tol_deg=None,
                settle_s=None):
        """Glide the equilibrium to tcp_target, then settle on it with a
        friction integrator (like TRACK's lead, rotation included) until
        within grip_tol_m / grip_tol_deg (or tol_m / tol_deg).

        contact, judged as |F_ext - F_ext at the start| so a held cube's
        weight or a model bias is not contact: None; 'hold' (fail above
        grip_contact_n, the Hand stays closed); 'arrive' (PLACE: a contact
        within grip_arrive_window_m of the target is the set-down - earlier
        it fails like 'hold')."""
        target = G.compose(tcp_target, t_tcp_ee)
        # From the equilibrium last commanded, lead included: starting from
        # the measured pose would drop up to 15 N of pull in one step.
        start = self.last_eq if self.last_eq is not None else self.state()[0]
        dur = G.glide_time(start, target, speed, self.p('grip_turn_radps'))
        kp, kr = self.k_pos_axes, self.k_rot_axes
        deadband = FRICTION_N / float(kp.max())
        rot_deadband = FRICTION_NM / float(kr.max())
        lead_cap = LEAD_FORCE_MAX_N / kp           # per tool axis: 15 N whatever its k
        rot_cap = LEAD_TORQUE_MAX_NM / kr
        lead, rot_lead = np.zeros(3), np.zeros(3)
        tol = self.p('grip_tol_m') if tol_m is None else tol_m
        tol_deg = self.p('grip_tol_deg') if tol_deg is None else tol_deg
        tol_rad = math.radians(tol_deg)
        floor = self.p('tracking_z_floor_m')
        box = (*self.p('tracking_box_x_m'), *self.p('tracking_box_y_m'),
               self.p('tracking_box_z_max_m'))
        f0 = self.state()[1]
        self.trace({'rec': 'glide', 'k_pos': kp, 'k_rot': kr, 'deadband_mm': deadband * 1000,
                    'lead_cap_mm': lead_cap * 1000, 'glide_s': dur, 'contact': contact})
        t0 = time.monotonic()
        dt = 1.0 / RATE_HZ
        while True:
            if self._stop.is_set():
                raise Stopped()
            ee, force, q, _ = self.state()
            self.check_mode()
            why = G.joint_problem(q, self.p('tracking_joint_lower'),
                                  self.p('tracking_joint_upper'),
                                  self.p('grip_joint_margin_rad'))
            if why:
                raise Failed(why)
            push = float(np.linalg.norm(force - f0))
            if contact and push > self.p('grip_contact_n'):
                left = float(np.linalg.norm(target[0] - ee[0]))
                self.trace({'rec': 'contact', 'force_n': push, 'left_mm': left * 1000, 'ee': ee})
                if contact == 'arrive' and left < self.p('grip_arrive_window_m'):
                    self.publish(ee)
                    return
                raise Failed(f'{push:.1f} N of contact {left*1000:.0f} mm before the target - '
                             + ('fingers on the cube? check the cube size and the marker'
                                if contact == 'hold' else
                                'something is in the way; the Hand stays closed'))
            elapsed = time.monotonic() - t0
            goal = G.glide(start, target, elapsed / dur)
            err = target[0] - ee[0]
            rerr = G.rotvec(target[1] @ ee[1].T)
            if elapsed >= dur:                                  # settling: beat friction
                # Integrate down to half the tolerance, not only half the
                # friction band: at these stiffnesses 0.5 * F/k is ~3 mm, the
                # tolerance itself, and the arm stalled either side of it
                # (2026-09-25: one GRIP in three stuck at 4.2 mm). Hunting is
                # no risk here - the step ends once it is inside the tolerance.
                R = ee[1]                                       # the tool axes
                if np.linalg.norm(err) > min(deadband, tol) * 0.5:
                    lead = R @ np.clip(R.T @ (lead + err * self.p('grip_ki') * dt),
                                       -lead_cap, lead_cap)
                if np.linalg.norm(rerr) > min(rot_deadband, tol_rad) * 0.5:
                    rot_lead = R @ np.clip(R.T @ (rot_lead + rerr * self.p('grip_ki') * dt),
                                           -rot_cap, rot_cap)
                turn = math.degrees(float(np.linalg.norm(rerr)))
                if np.linalg.norm(err) < tol and turn < tol_deg:
                    self.trace({'rec': 'arrived', 'err_mm': float(np.linalg.norm(err)) * 1000,
                                'turn_deg': turn, 'lead_mm': float(np.linalg.norm(lead)) * 1000,
                                'rot_lead_deg': math.degrees(float(np.linalg.norm(rot_lead)))})
                    return
                settle = self.p('grip_settle_s') if settle_s is None else settle_s
                if elapsed > dur + settle:
                    raise Failed(f'did not settle: {np.linalg.norm(err)*1000:.1f} mm / '
                                 f'{turn:.1f} deg off after {settle:g} s - '
                                 'stiffer gains, or check for contact')
            # The lead may push past a limit its unleaded target respected.
            self.publish((G.clamp_to_limits(goal[0] + lead, floor, box),
                          G.from_rotvec(rot_lead) @ goal[1]))
            time.sleep(dt)

    def _action(self, client, goal, what, timeout_s):
        """One gripper goal. On STOP or a timeout the goal is CANCELLED, so
        the fingers stop where they are rather than finish on their own."""
        if not client.wait_for_server(timeout_sec=2.0):
            raise Failed(f'the gripper {what} action is not available - is the Hand up in T1?')
        fut = client.send_goal_async(goal)

        def cancel_once_accepted(f):
            h = f.result()
            if h is not None and h.accepted:
                h.cancel_goal_async()
        t0 = time.monotonic()
        while not fut.done():
            if self._stop.is_set() or time.monotonic() - t0 > 5.0:
                fut.add_done_callback(cancel_once_accepted)
                if self._stop.is_set():
                    raise Stopped()
                raise Failed(f'the gripper did not accept the {what}')
            time.sleep(0.01)
        handle = fut.result()
        if not handle.accepted:
            raise Failed(f'the gripper refused the {what}')
        res = handle.get_result_async()
        while not res.done():
            if self._stop.is_set():
                handle.cancel_goal_async()
                raise Stopped()
            if time.monotonic() - t0 > timeout_s:
                handle.cancel_goal_async()
                raise Failed(f'the gripper {what} did not finish in {timeout_s:g} s')
            time.sleep(0.01)
        r = res.result().result
        self.trace({'rec': what, 'success': r.success, 'error': r.error})
        if not r.success:
            raise Failed(f'gripper {what} failed: {r.error or "no reason given"}')

    def hand_move(self, width):
        self._action(self.move_ac, Move.Goal(width=float(width), speed=0.1), 'move', 10.0)

    def hand_grasp(self, width, force_n=None):
        force_n = self.p('grip_force_n') if force_n is None else force_n
        goal = Grasp.Goal(width=float(width), speed=0.05, force=float(force_n))
        goal.epsilon.inner = goal.epsilon.outer = float(self.p('grip_epsilon_m'))
        self._action(self.grasp_ac, goal, 'grasp', 10.0)

    def close(self):
        stop_throttle(self.relay)


def main():
    rclpy.init()
    node = GripNode()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    except Exception:                                           # noqa: BLE001
        if rclpy.ok():                  # SIGTERM shuts the context under the spin
            raise
    finally:
        node._stop.set()
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
