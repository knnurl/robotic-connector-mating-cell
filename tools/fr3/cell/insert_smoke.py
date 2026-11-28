#!/usr/bin/env python3
"""The real grip_node's peg-in-hole sequence against the mock cell's contact model.

    python3 tools/fr3/cell/insert_smoke.py      # test_cell_integration.py runs it

mock_cell.py (the hole block, the peg-hole contact model, the gripper) and
grip_node.py (the params from fr3_params.yaml) run as processes; this drives
them through the service calls the panel makes, with operator gains that
differ from the insert profile and 3 N of friction in the contact model:
HOLD, GRASP PEG; INSERT straight in; with the hole 5.5 mm off what vision
sees (contact, the spiral, drop-in); 14 mm off (a MISS, the peg left at the
block, EXTRACT); blocked 10 mm in (a JAM, EXTRACT); the 0.1 mm hole; a
sideways knock (a SNAG); a reflex mid-descent; STOP NOW during the search;
RELEASE PEG; a grasp on nothing; a grip_node restart with the peg held
(UNKNOWN) - checking each outcome, the trace's events, the operator's gains
back, and the spring relaxed (the equilibrium at the arm) every time.

Isolated on domain 88 (isolate.py); traces go to a temp directory. Exit
code 0 only if every check passes.
"""

import isolate
isolate.isolate()

import glob  # noqa: E402
import json  # noqa: E402
import os  # noqa: E402
import pathlib  # noqa: E402
import subprocess  # noqa: E402
import sys  # noqa: E402
import tempfile  # noqa: E402
import threading  # noqa: E402
import time  # noqa: E402

import numpy as np  # noqa: E402

TMP = tempfile.mkdtemp(prefix='fr3_insert_smoke_')
os.environ['FR3_LOG_DIR'] = TMP
HERE = pathlib.Path(__file__).resolve().parent
PARAMS = HERE.parent / 'fr3_params.yaml'
IMP = 'cartesian_impedance_stroke_controller'

import rclpy  # noqa: E402
from controller_manager_msgs.srv import SwitchController  # noqa: E402
from diagnostic_msgs.msg import DiagnosticStatus  # noqa: E402
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue  # noqa: E402
from franka_msgs.msg import FrankaRobotState  # noqa: E402
from geometry_msgs.msg import PoseStamped  # noqa: E402
from rcl_interfaces.srv import GetParameters, SetParameters  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402
from std_msgs.msg import String  # noqa: E402
from std_srvs.srv import Trigger  # noqa: E402

results = []


def check(name, ok, detail=''):
    results.append(bool(ok))
    print(('PASS ' if ok else 'FAIL ') + name + (f'  [{detail}]' if detail else ''),
          flush=True)


def call(node, cli, req, timeout=120.0):
    if not cli.wait_for_service(timeout_sec=20.0):
        return None
    fut = cli.call_async(req)
    t0 = time.time()
    while not fut.done() and time.time() - t0 < timeout:
        time.sleep(0.05)
    return fut.result() if fut.done() else None


def newest_trace():
    files = sorted(glob.glob(os.path.join(TMP, '*', 'grip_*.jsonl'))
                   + glob.glob(os.path.join(TMP, 'grip_*.jsonl')), key=os.path.getmtime)
    return [json.loads(line) for line in open(files[-1])] if files else []


def main():
    logs = [open(pathlib.Path(TMP) / f'{n}.out', 'w') for n in ('mock_cell', 'grip_node')]
    procs = [subprocess.Popen([sys.executable, str(HERE / 'mock_cell.py')],
                              stdout=logs[0], stderr=subprocess.STDOUT),
             subprocess.Popen([sys.executable, str(HERE / 'grip_node.py'), '--ros-args',
                               '--params-file', str(PARAMS)],
                              stdout=logs[1], stderr=subprocess.STDOUT)]
    rclpy.init()
    node = rclpy.create_node('insert_smoke')
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    status = {}
    node.create_subscription(
        DiagnosticStatus, '/grip_node/status',
        lambda m: status.update({kv.key: kv.value for kv in m.values}),
        QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                   durability=DurabilityPolicy.TRANSIENT_LOCAL))
    srv = {n: node.create_client(Trigger, f'/grip_node/{n}')
           for n in ('grasp_peg', 'insert', 'extract', 'release_peg', 'stop')}
    fault = node.create_publisher(String, '/mock_cell/fault', 10)
    get_imp = node.create_client(GetParameters, f'/{IMP}/get_parameters')
    set_grip = node.create_client(SetParameters, '/grip_node/set_parameters')

    set_imp = node.create_client(SetParameters, f'/{IMP}/set_parameters')
    seen = {}
    node.create_subscription(
        FrankaRobotState, '/franka_robot_state_broadcaster/robot_state',
        lambda m: seen.update(ee=np.array([m.o_t_ee.pose.position.x, m.o_t_ee.pose.position.y,
                                           m.o_t_ee.pose.position.z])), 10)
    node.create_subscription(
        PoseStamped, f'/{IMP}/equilibrium_pose',
        lambda m: seen.update(eq=np.array([m.pose.position.x, m.pose.position.y,
                                           m.pose.position.z])), 10)

    def gains():
        r = call(node, get_imp, GetParameters.Request(names=['k_pos_tool', 'damping_ratio']))
        return (list(r.values[0].double_array_value), r.values[1].double_value) if r else None

    def spring_mm():
        """How far the last equilibrium sits from the arm: the spring's load.
        (Friction may still hold the arm against the block - that is no
        spring, and stiffer gains do not add to it.)"""
        time.sleep(0.3)
        if 'eq' not in seen or 'ee' not in seen:
            return 99.0
        return float(np.linalg.norm(seen['eq'] - seen['ee'])) * 1000

    def press(name, timeout=240.0):
        r = call(node, srv[name], Trigger.Request(), timeout)
        return (r.success, r.message) if r else (False, 'no answer')

    def set_param(cli, name, value):
        v = (ParameterValue(type=ParameterType.PARAMETER_DOUBLE_ARRAY, double_array_value=value)
             if isinstance(value, list) else
             ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=float(value)))
        r = call(node, cli, SetParameters.Request(parameters=[Parameter(name=name, value=v)]))
        return r is not None and r.results[0].successful

    def events():
        return [r.get('what') for r in newest_trace() if r.get('rec') == 'event']

    def ends_relaxed(what, operator):
        check(f'{what}: the operator gains back', gains() == operator, str(gains()))
        mm = spring_mm()
        check(f'{what}: the spring relaxed (equilibrium at the arm)', mm < 1.0, f'{mm:.2f} mm')

    def start_grip_node():
        return subprocess.Popen([sys.executable, str(HERE / 'grip_node.py'), '--ros-args',
                                 '--params-file', str(PARAMS)],
                                stdout=logs[1], stderr=subprocess.STDOUT)

    def in_thread(name):
        out = {}
        th = threading.Thread(target=lambda: out.update(r=press(name)))
        th.start()
        return th, out

    def wait_step(step, timeout=90.0):
        t0 = time.time()
        while status.get('step') != step and time.time() - t0 < timeout:
            time.sleep(0.05)
        return status.get('step') == step

    def extract_if_at_block(what):
        if status.get('inserted') == 'true':
            ok, msg = press('extract')
            check(f'EXTRACT after the {what}', ok, msg)

    try:
        sw = node.create_client(SwitchController, '/controller_manager/switch_controller')
        r = call(node, sw, SwitchController.Request(
            activate_controllers=[IMP], deactivate_controllers=['fr3_arm_controller'],
            strictness=2))
        check('HOLD: the impedance controller active', r is not None and r.ok)
        # The operator's gains differ from the insert profile (400/400/800):
        # a spring left loaded would show as a push at these.
        ok = (set_param(set_imp, 'k_pos_tool', [300.0, 300.0, 1500.0])
              and set_param(set_imp, 'damping_ratio', 0.9))
        operator = gains()
        check('operator gains set (k_z 1500, zeta 0.9)', ok and operator is not None,
              str(operator))
        # INSERT's approach settles within insert_approach_tol_m (1 mm): then
        # the 5.5 mm vision error always needs the search, and its reach covers it.
        t0 = time.time()
        while 'target_t' not in status and time.time() - t0 < 30:
            time.sleep(0.2)
        check('the hole block seen (target marker, block turned 25 deg)', 'target_t' in status)

        ok, msg = press('grasp_peg')
        check('GRASP PEG', ok and status.get('peg') == 'true', msg)

        ok, msg = press('insert')
        check('INSERT hole 1 (0.5 mm) seats straight in', ok and 'seated' in msg
              and 'contact' not in events(), msg)
        ends_relaxed('seated', operator)
        check('the peg is in the block', status.get('inserted') == 'true')
        ok, msg = press('insert')
        check('a second INSERT is refused', not ok and 'EXTRACT' in msg, msg)
        ok, msg = press('extract')
        check('EXTRACT', ok and status.get('inserted') == 'false', msg)
        ends_relaxed('extracted', operator)

        fault.publish(String(data='hole_offset'))
        time.sleep(0.5)
        ok, msg = press('insert')
        check('INSERT with the hole 5.5 mm off: contact, search, drop-in, seated',
              ok and 'seated' in msg and 'contact' in events() and 'drop-in' in events(),
              f'{msg} {events()}')
        peak = max((r.get('axial_n', 0.0) for r in newest_trace() if r.get('rec') == 'peg'),
                   default=0.0)
        check('the push stayed under 20 N', peak < 20.0, f'{peak:.1f} N')
        ok, msg = press('extract')
        check('EXTRACT after the search', ok, msg)

        fault.publish(String(data='hole_far'))
        time.sleep(0.5)
        ok, msg = press('insert')
        check('INSERT with the hole 14 mm off: a MISS', not ok and 'miss' in msg, msg)
        ends_relaxed('miss', operator)
        check('after a MISS the peg is at the block (EXTRACT lifts it first)',
              status.get('inserted') == 'true')
        extract_if_at_block('MISS')

        fault.publish(String(data='clear'))
        time.sleep(0.3)
        fault.publish(String(data='hole_short'))
        time.sleep(0.5)
        ok, msg = press('insert')
        check('INSERT blocked 10 mm in: a JAM', not ok and 'jam' in msg, msg)
        ends_relaxed('jam', operator)
        check('after a JAM the peg is in the block: EXTRACT, not INSERT',
              status.get('inserted') == 'true' and not press('insert')[0])
        extract_if_at_block('JAM')

        fault.publish(String(data='clear'))
        time.sleep(0.5)
        check('select hole 3', set_param(set_grip, 'insert_hole', 3.0))
        ok, msg = press('insert')
        check('INSERT hole 3 (0.1 mm) seats', ok and 'seated' in msg and 'hole 3' in msg, msg)
        ok, msg = press('extract')
        check('EXTRACT hole 3', ok, msg)
        set_param(set_grip, 'insert_hole', 1.0)

        th, out = in_thread('insert')
        descending = wait_step('descend')
        time.sleep(0.5)
        fault.publish(String(data='shove'))
        th.join(120.0)
        ok, msg = out.get('r', (True, 'no answer'))
        check('a 12 N sideways knock during the descent: a SNAG',
              descending and not ok and 'snag' in msg, msg)
        fault.publish(String(data='clear'))
        time.sleep(0.5)
        ends_relaxed('snag', operator)
        extract_if_at_block('SNAG')

        th, out = in_thread('insert')
        descending = wait_step('descend')
        time.sleep(0.5)
        fault.publish(String(data='reflex'))
        th.join(120.0)
        ok, msg = out.get('r', (True, 'no answer'))
        check('a reflex during the descent stops INSERT at once',
              descending and not ok and 'left MOVE' in msg, msg)
        fault.publish(String(data='clear'))
        time.sleep(1.0)
        check('reflex: the operator gains back', gains() == operator, str(gains()))
        extract_if_at_block('reflex')

        fault.publish(String(data='hole_offset'))
        time.sleep(0.5)
        th, out = in_thread('insert')
        searching = wait_step('contact')
        time.sleep(0.5)
        press('stop', 10.0)
        th.join(60.0)
        ok, msg = out.get('r', (True, 'no answer'))
        check('STOP NOW during the search stops it', searching and not ok and 'stopped' in msg,
              f'searching={searching} {msg}')
        ends_relaxed('stopped mid-search', operator)
        time.sleep(1.2)                       # past the STOP grace
        extract_if_at_block('STOP')
        fault.publish(String(data='clear'))

        ok, msg = press('release_peg')
        check('RELEASE PEG', ok and status.get('peg') == 'false', msg)
        ok, msg = press('insert')
        check('INSERT refused without the peg', not ok and 'GRASP PEG' in msg, msg)
        fault.publish(String(data='no_peg'))
        time.sleep(0.3)
        ok, msg = press('grasp_peg')
        check('a grasp that closes on nothing fails and says no peg',
              not ok and status.get('peg') == 'false', msg)
        ok, msg = press('grasp_peg')
        check('GRASP PEG again', ok and status.get('peg') == 'true', msg)

        procs[1].terminate()
        procs[1].wait(15)
        status.clear()
        procs[1] = start_grip_node()
        t0 = time.time()
        while status.get('peg') != 'unknown' and time.time() - t0 < 30:
            time.sleep(0.2)
        check('grip_node restarted with the Hand on the peg: peg UNKNOWN',
              status.get('peg') == 'unknown', str(status.get('peg')))
        ok, msg = press('insert')
        check('INSERT refused while the peg is unknown', not ok and 'RELEASE PEG' in msg, msg)
        ok, msg = press('release_peg')
        check('RELEASE PEG settles it', ok and status.get('peg') == 'false', msg)
    finally:
        for p in procs:
            p.terminate()
        for p in procs:
            try:
                p.wait(10)
            except subprocess.TimeoutExpired:
                p.kill()
        ex.shutdown()
        rclpy.try_shutdown()
    n_ok = sum(results)
    print(f'{n_ok}/{len(results)} checks passed (logs: {TMP})', flush=True)
    sys.exit(0 if results and all(results) else 1)


if __name__ == '__main__':
    main()
