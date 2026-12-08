#!/usr/bin/env python3
"""Private simulator session with a wall-clock guard independent of ROS.

prepare is read-only: neither test source nor actuator publisher is started.
execute is reachable only through an explicit, bound host authorization record.
"""

import argparse
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import threading
import time

from ackermann_adapter import rear_right_offset
from audit_ackermann_geometry import audit_model
from commissioning_source import private_directory
import commissioning_supervision as safety
import local_phase_a as phase
import visual_observer_session as visual
import desktop_windows


EVIDENCE = Path('/evidence')
TOOLS = Path('/opt/auto_tuning/tools')
CONFIG = Path('/opt/auto_tuning/config')
# Stop capture before the normal plant SIGKILL. This lead is for the detached
# diagnostic writer only; the supervisor never waits for it or changes a deadline.
NORMAL_TRACE_CLOSE_LEAD_S = 2.0


def gui_environment(manifest, inherited):
    """Select an explicit display without changing ROS/DDS or Gazebo isolation."""
    mode = manifest.get('gui_mode', 'xvfb')
    if mode not in ('xvfb', 'desktop') or manifest['mode'] not in ('prepare', 'execute'):
        raise ValueError('Explicit commissioning operation and reviewed GUI mode required')
    env = dict(inherited)
    env.pop('WAYLAND_DISPLAY', None)
    env.update(QT_QPA_PLATFORM='xcb', LIBGL_ALWAYS_SOFTWARE='1',
               ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID='71',
               GAZEBO_MASTER_URI='http://127.0.0.1:11345')
    if mode == 'desktop':
        display = manifest.get('desktop', {}).get('display', '')
        machine = manifest.get('desktop', {}).get('machine', '')
        if (not re.fullmatch(r':[0-9]+(?:\.[0-9]+)?', display)
                or not re.fullmatch(r'arocs-[0-9a-f]{12}', machine)
                or env.get('XAUTHORITY') != '/run/nav2-desktop.Xauthority'
                or env.get('DISPLAY') != display):
            raise ValueError('Dedicated authenticated desktop display required')
        env.update(DISPLAY=display, QT_X11_NO_MITSHM='1')
    else:
        env['DISPLAY'] = ':91'
        env.pop('XAUTHORITY', None)
    return env


def prepare_rviz_config(gui_mode, source, destination):
    """Session-only camera tool; no goal/initial-pose/interaction tool is added."""
    if gui_mode == 'xvfb':
        return source
    if gui_mode != 'desktop':
        raise ValueError('Unknown GUI mode')
    import yaml
    configuration = yaml.safe_load(source.read_text())
    manager = configuration['Visualization Manager']
    if manager.get('Tools') != []:
        raise ValueError('Expected the reviewed observation config without command tools')
    manager['Tools'] = [{'Class': 'rviz_default_plugins/MoveCamera'}]
    with destination.open('x') as stream:
        yaml.safe_dump(configuration, stream, sort_keys=False)
    return destination


def read_only_adapter_ready(record):
    """READY phase alone is insufficient during clock reconciliation/requalification."""
    return (record.get('state') == 'READY_READ_ONLY'
            and record.get('observations_ready') is True
            and record.get('clock_sync_pending') is False)


def require_read_only_completion(record):
    if not read_only_adapter_ready(record):
        raise RuntimeError('PREPARATION_ENDED_WITHOUT_COHERENT_OBSERVATIONS')


def bringup_arguments(manifest):
    """Build the recorded launch argv before starting any session process."""
    profile = manifest['navigation_profile']
    selected = phase.navigation_arguments(profile)
    command = ['ros2', 'launch', 'truck_bringup', 'gps_waypoint_follower.launch.py',
               'use_gzclient:=false', 'use_rviz:=false', 'use_mapviz:=false', 'use_gpu:=false',
               'use_xcb:=true', 'publish_legacy_cloud_tf:=false', 'use_ackermann_bt:=true',
               'actuation_routing:=isolated', 'world:=' + str(EVIDENCE / 'observation_world.world'),
               'localization_params_file:=/opt/auto_tuning/config/dual_ekf_navsat_gate0.yaml']
    command.extend(item for item in selected if not item.startswith('world:='))
    if 'gazebo_clock_rate_hz' in manifest:
        rate = manifest['gazebo_clock_rate_hz']
        if (manifest['mode'] != 'prepare' or profile != 'candidate20kmh'
                or type(rate) is not float or rate != 50.0):
            raise ValueError('DDS-5F requires candidate20kmh read-only preparation and 50.0 Hz')
        command.append(f'gazebo_clock_rate_hz:={rate}')
    return command


def temporal_trace_parameters(manifest):
    """Reject trace activation outside prepare before any session launch.

    An absent/false selection adds no adapter parameter, preserving the default
    command. Only the explicit diagnostic path requires additional provenance.
    """
    enabled = manifest.get('temporal_trace_enabled', False)
    if type(enabled) is not bool:
        raise ValueError('Temporal trace selection must be an explicit boolean')
    if not enabled:
        return {}
    if manifest.get('mode') != 'prepare':
        raise ValueError('Temporal trace is restricted to read-only preparation')
    source = manifest.get('source')
    commit = source.get('commit') if isinstance(source, dict) else None
    image, run_id = manifest.get('image_id'), manifest.get('run_id')
    if (not isinstance(commit, str) or re.fullmatch(r'[0-9a-f]{40}', commit) is None
            or not isinstance(image, str) or re.fullmatch(r'sha256:[0-9a-f]{64}', image) is None
            or not isinstance(run_id, str) or re.fullmatch(r'[0-9a-f]{32}', run_id) is None):
        raise ValueError('Temporal trace requires exact source, image and run identities')
    parameters = {'temporal_trace_enabled': True,
                  'temporal_trace_source_commit': commit, 'temporal_trace_image_id': image}
    drill = manifest.get('fault_drill', 'none')
    if drill not in ('none', 'adapter', 'session'):
        raise ValueError('Unknown temporal trace preparation drill')
    if drill == 'none':
        plan = safety.validate_deadline_plan(manifest)
        parameters['temporal_trace_cutoff_monotonic_s'] = (
            plan['planned_completion_monotonic_s'] - NORMAL_TRACE_CLOSE_LEAD_S)
    return parameters


def adapter_arguments(manifest, model, *, evidence=EVIDENCE):
    trace_parameters = temporal_trace_parameters(manifest)
    audit = audit_model(model)
    if audit['source']['sha256'] != manifest['model_sha256']:
        raise ValueError('Prepared candidate model identity changed')
    limits = audit['steering_joint_limits']
    parameters = {
        'mode': manifest['mode'], 'evidence_dir': str(evidence / 'adapter'),
        'supervisor_lease': str(evidence / 'supervisor.lease'),
        'run_id': manifest['run_id'], 'authorization_id': manifest.get('authorization_id', ''),
        'duration_wall_s': float(manifest['duration_wall_s']),
        'model_sha256': audit['source']['sha256'],
        'wheelbase_m': audit['wheelbase_euclidean_m'], 'track_m': audit['front_track_euclidean_m'],
        'rear_right_y_m': rear_right_offset(audit),
        'plugin_max_speed_mps': audit['plugin_max_speed_mps'],
        'plugin_max_steer_rad': audit['plugin_max_steer_rad'],
        'left_lower_rad': limits['left']['lower_rad'], 'left_upper_rad': limits['left']['upper_rad'],
        'right_lower_rad': limits['right']['lower_rad'], 'right_upper_rad': limits['right']['upper_rad'],
        'base_to_rear_x_m': -3.502,
    }
    parameters.update(trace_parameters)
    command = ['/opt/auto_tuning/bin/commissioning_adapter', '--ros-args']
    for key, value in parameters.items():
        # ROS parses string identifiers as YAML; quote even all-numeric hashes.
        rendered = json.dumps(value) if isinstance(value, (str, bool)) else str(value)
        command.extend(('-p', key + ':=' + rendered))
    return command, parameters


def require_finalization_health(manifest, evidence):
    safety.require_before_deadline(manifest['deadline_plan'], time.monotonic())
    if not safety.read_lease(evidence / 'host.lease'):
        raise RuntimeError('HOST_LEASE_EXPIRED_DURING_FINALIZATION')
    if (evidence / 'cancel.request.json').exists():
        raise RuntimeError('CANCELLED_DURING_FINALIZATION')
    safety.check_terminal_evidence(evidence, manifest)


def finalize_processes(processes, manifest, sequence, adapter_record, *, evidence=EVIDENCE,
                       normal_completion=False, completion_timing=None):
    """Kill first; bounded, supervised telemetry flush never extends the wall limit."""
    cutover = time.monotonic()
    if completion_timing is not None:
        completion_timing['plant_stop_requested_monotonic_s'] = cutover
    unexpected_exits = []
    # Immediately terminate the plant process group. Do not give a stale
    # Gazebo target a graceful 20-second opportunity to keep driving.
    for name in ('bringup', 'source', 'adapter', 'gazebo_gui', 'rviz_gui', 'xvfb'):
        proc = processes.get(name)
        if proc and proc.poll() is not None:
            unexpected_exits.append(name)
        elif proc:
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
    observer = processes.get('observer')
    plan = manifest.get('deadline_plan')
    finalization_deadline = min(cutover + safety.OBSERVER_FINALIZATION_LIMIT,
                               plan['hard_deadline_monotonic_s'] if plan else float('inf'))

    def check_finalization():
        if normal_completion:
            require_finalization_health(manifest, evidence)

    try:
        if normal_completion:
            check_finalization()
            if unexpected_exits or observer is None or observer.poll() is not None:
                raise RuntimeError('REQUIRED_PROCESS_EXITED_BEFORE_FINALIZATION: ' + ','.join(unexpected_exits))
            # Read fresh terminal snapshots after sending plant SIGKILL. Never
            # wait on disk or telemetry before containing the plant. Receipt
            # ages after intentional termination are not live sensor failures.
            for component in ('adapter', 'observer'):
                record = safety.read_heartbeat(evidence / component / (component + '_heartbeat.json'),
                                               safety.HeartbeatWatch(manifest['run_id']))
                if component == 'adapter':
                    adapter_record = record
                    if manifest['mode'] == 'prepare':
                        require_read_only_completion(record)
                elif record.get('health_reasons', ['MISSING']) or record.get('valid_sync_count', 0) <= 0:
                    raise RuntimeError('TELEMETRY_NOT_READY_AT_FINALIZATION')
        if observer and observer.poll() is None:
            try:
                os.killpg(observer.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
        while any(proc.poll() is None for proc in processes.values()) and time.monotonic() < finalization_deadline:
            check_finalization()
            sequence += 1
            safety.atomic_private(evidence / 'guard_heartbeat.json', {
                'run_id': manifest['run_id'], 'seq': sequence, 'monotonic_s': time.monotonic(),
                'state': 'FINALIZING', 'pid': os.getpid(), 'ready': False,
                'adapter': adapter_record, 'deadline_plan': plan,
                'mode': manifest['mode'], 'mission_ready': False})
            time.sleep(min(0.05, max(0., finalization_deadline - time.monotonic())))
        check_finalization()
        observer_timed_out = observer is not None and observer.poll() is None
    finally:
        # Even a late FAULT, cancellation, I/O error or expired lease must leave
        # no process alive merely to preserve a normal telemetry summary.
        for proc in processes.values():
            try:
                proc.wait(timeout=0.01)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(proc.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
        if normal_completion:
            safety.check_terminal_evidence(evidence, manifest)
    return sequence, {'observer_returncode': observer.poll() if observer is not None else None,
                      'timed_out': observer_timed_out}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--manifest', type=Path, default=EVIDENCE / 'manifest.json')
    args = parser.parse_args()
    manifest = json.loads(args.manifest.read_text())
    if manifest.get('mode') not in ('prepare', 'execute') or manifest.get('navigation_profile') != 'candidate20kmh':
        raise ValueError('Explicit commissioning candidate/mode required')
    temporal_trace_parameters(manifest)
    bringup = bringup_arguments(manifest)
    authorization = None
    if manifest['mode'] == 'execute':
        authorization = safety.verify_authorization(json.loads((EVIDENCE / 'authorization.json').read_text()), manifest)
    duration = manifest['duration_wall_s']
    bound = safety.EXECUTION_WALL_LIMIT if manifest['mode'] == 'execute' else safety.PREPARE_WALL_LIMIT
    if not 10 <= duration <= bound:
        raise ValueError('Session duration outside the reviewed wall bound')
    deadline_plan = safety.validate_deadline_plan(manifest)
    gui_mode = manifest.get('gui_mode', 'xvfb')
    selected_environment = gui_environment(manifest, os.environ)
    os.environ.clear()
    os.environ.update(selected_environment)
    processes, logs = {}, []
    interrupted = threading.Event()
    gui = {'gui_ready': False}
    desktop_seen = False
    sequence, ready, code, reason = 0, False, 0, 'DURATION_LIMIT_REACHED'
    adapter_record = {}
    fault_component = 'session'
    started = time.monotonic()
    completion_timing = dict(deadline_plan)

    def signal_stop(_signum, _frame):
        interrupted.set()

    signal.signal(signal.SIGTERM, signal_stop)
    signal.signal(signal.SIGINT, signal_stop)

    def start(name, command):
        stream = (EVIDENCE / (name + '.log')).open('xb')
        logs.append(stream)
        proc = subprocess.Popen(command, stdout=stream, stderr=subprocess.STDOUT,
                                start_new_session=True, env=os.environ.copy())
        processes[name] = proc
        with (EVIDENCE / 'session_commands.jsonl').open('a') as out:
            out.write(json.dumps({'name': name, 'pid': proc.pid, 'argv': command}) + '\n')
        return proc

    def gui_worker():
        while not interrupted.wait(1):
            try:
                if gui_mode == 'desktop':
                    windows = desktop_windows.inspect_windows_bounded(
                        os.environ['DISPLAY'], manifest['desktop']['machine'],
                        {'gazebo': processes['gazebo_gui'].pid, 'rviz': processes['rviz_gui'].pid})
                else:
                    windows = visual.arrange_windows_bounded()
                gui.update(gui_ready={'gazebo', 'rviz'} <= windows.keys(), windows=windows,
                           checked_monotonic_s=time.monotonic(), error=None)
            except Exception as error:
                gui.update(gui_ready=False, error=str(error), checked_monotonic_s=time.monotonic())

    try:
        safety.require_before_deadline(deadline_plan, time.monotonic())
        from ament_index_python.packages import get_package_share_directory
        share = Path(get_package_share_directory('truck_bringup'))
        model = CONFIG / 'plant_candidate/models/arocs_truck_candidate/model.sdf'
        adapter, parameters = adapter_arguments(manifest, model)
        safety.atomic_private(EVIDENCE / 'adapter_parameters.json', parameters)
        presentation = visual.prepare_presentation_model(CONFIG, EVIDENCE / 'presentation_models',
                                                         'model://arocs_truck_candidate')
        os.environ.update(visual.gazebo_asset_environment(share, EVIDENCE / 'presentation_models', CONFIG, os.environ))
        assets = visual.visual_asset_readback(Path(presentation['presentation_model']), os.environ['GAZEBO_MODEL_PATH'])
        source_world = CONFIG / 'plant_candidate/worlds/ctvi_plant_candidate.world'
        world, addition = visual.observation_world(source_world, 'model://arocs_truck_candidate')
        (EVIDENCE / 'observation_world.world').write_text(world)
        safety.atomic_private(EVIDENCE / 'presentation_manifest.json', {
            'model': presentation, 'visual_assets': assets, 'only_world_addition': addition,
            'physical_model_changed': False, 'navigation_profile': 'candidate20kmh'})
        if gui_mode == 'xvfb':
            (EVIDENCE / 'framebuffer').mkdir()
            start('xvfb', ['Xvfb', ':91', '-screen', '0', '2200x900x24', '-nolisten', 'tcp',
                           '-fbdir', str(EVIDENCE / 'framebuffer')])
            while not (EVIDENCE / 'framebuffer/Xvfb_screen0').is_file():
                if interrupted.is_set() or time.monotonic() - started > 10 or processes['xvfb'].poll() is not None:
                    raise RuntimeError('Framebuffer startup failed')
                if not safety.read_lease(EVIDENCE / 'host.lease'):
                    raise RuntimeError('HOST_LEASE_EXPIRED')
                time.sleep(0.05)
            visual.make_framebuffer_readable(EVIDENCE / 'framebuffer/Xvfb_screen0')
        rviz_config = prepare_rviz_config(gui_mode, CONFIG / 'observation.rviz', EVIDENCE / 'desktop_observation.rviz')
        start('bringup', bringup)
        start('gazebo_gui', ['gzclient', '--verbose'])
        start('rviz_gui', ['ros2', 'run', 'rviz2', 'rviz2', '-d', str(rviz_config),
                           '--ros-args', '-p', 'use_sim_time:=true'])
        threading.Thread(target=gui_worker, daemon=True).start()
        safety.atomic_private(EVIDENCE / 'supervisor.lease', f'{time.monotonic():.9f}\n')
        private_directory(EVIDENCE / 'adapter')
        start('adapter', adapter)
        start('observer', ['python3', str(TOOLS / 'commissioning_observer.py'),
            '--evidence-dir', str(EVIDENCE / 'observer'), '--trial', manifest['trial'],
            '--run-id', manifest['run_id'], '--duration', str(duration + 5),
            '--source-heartbeat', str(EVIDENCE / 'source/source_heartbeat.json')])
        watches = {name: safety.HeartbeatWatch(manifest['run_id']) for name in ('adapter', 'observer')}
        source_started = False
        first_heartbeat_deadline = time.monotonic() + 15
        adapter_record = {}
        observer_record = {}
        while not interrupted.is_set():
            now = time.monotonic()
            safety.require_before_deadline(deadline_plan, now)
            if authorization is not None and time.time() >= authorization['expires_at_unix']:
                raise RuntimeError('EXECUTION_AUTHORIZATION_EXPIRED')
            cancellation = EVIDENCE / 'cancel.request.json'
            if cancellation.is_file():
                if json.loads(cancellation.read_text()).get('run_id') != manifest['run_id']:
                    raise RuntimeError('CANCELLATION_IDENTITY_MISMATCH')
                reason = 'OPERATOR_OR_HOST_STOP'
                break
            if not safety.read_lease(EVIDENCE / 'host.lease'):
                raise RuntimeError('HOST_LEASE_EXPIRED')
            exited = [name for name, proc in processes.items() if proc.poll() is not None]
            if exited:
                raise RuntimeError('REQUIRED_PROCESS_EXITED: ' + ','.join(exited))
            heartbeat = EVIDENCE / 'adapter/adapter_heartbeat.json'
            if heartbeat.exists():
                fault_component = 'adapter'
                adapter_record = safety.read_heartbeat(heartbeat, watches['adapter'])
                if adapter_record.get('fault') or adapter_record.get('state') in ('FAULT', 'STOPPED'):
                    raise RuntimeError('ADAPTER_FAULT: ' + str(adapter_record.get('fault')))
            elif now > first_heartbeat_deadline:
                raise RuntimeError('ADAPTER_HEARTBEAT_MISSING')
            observer_file = EVIDENCE / 'observer/observer_heartbeat.json'
            if observer_file.exists():
                fault_component = 'observer'
                observer_record = safety.read_heartbeat(observer_file, watches['observer'])
            elif now > first_heartbeat_deadline:
                raise RuntimeError('OBSERVER_HEARTBEAT_MISSING')
            fault_component = 'session'
            gui_ready = gui['gui_ready']
            if gui_mode == 'desktop':
                checked = gui.get('checked_monotonic_s', float('-inf'))
                gui_ready = gui_ready and 0 <= time.monotonic() - checked < 4
                if desktop_seen and not gui_ready:
                    raise RuntimeError('LIVE_DESKTOP_WINDOWS_LOST')
                desktop_seen |= gui_ready
            telemetry_ready = (not observer_record.get('health_reasons', ['MISSING'])
                and observer_record.get('valid_sync_count', 0) > 0)
            # Read time again after I/O; the loop-top snapshot can precede a
            # scheduling delay. Normal completion has its own earlier target.
            now = time.monotonic()
            safety.require_before_deadline(deadline_plan, now)
            if (manifest['mode'] == 'prepare' and manifest.get('fault_drill', 'none') == 'none'
                    and now >= deadline_plan['planned_completion_monotonic_s']):
                require_read_only_completion(adapter_record)
                if not gui_ready or not telemetry_ready:
                    raise RuntimeError('VISUAL_OR_TELEMETRY_NOT_READY_AT_COMPLETION')
                if now + safety.OBSERVER_FINALIZATION_LIMIT >= deadline_plan['hard_deadline_monotonic_s']:
                    raise RuntimeError('NORMAL_COMPLETION_BUDGET_EXHAUSTED')
                completion_timing['normal_completion_started_monotonic_s'] = now
                break
            operator_start = EVIDENCE / 'operator_start.json'
            start_authorized = False
            if operator_start.is_file():
                request = json.loads(operator_start.read_text())
                start_authorized = (request.get('run_id') == manifest['run_id']
                    and request.get('authorization_id') == manifest.get('authorization_id')
                    and 0 <= time.monotonic() - request.get('monotonic_s', 0) < 3)
            if source_started and (not gui_ready or not telemetry_ready):
                raise RuntimeError('LIVE_VISUAL_OR_TELEMETRY_LOST')
            if (manifest['mode'] == 'execute' and not source_started and gui_ready and telemetry_ready
                    and adapter_record.get('observations_ready') is True and start_authorized):
                start('source', ['python3', str(TOOLS / 'commissioning_source.py'), '--execute',
                    '--evidence-dir', str(EVIDENCE / 'source'), '--trial', manifest['trial'],
                    '--run-id', manifest['run_id'], '--approval-file', str(EVIDENCE / 'authorization.json'),
                    '--lease-file', str(EVIDENCE / 'supervisor.lease'), '--adapter-heartbeat', str(heartbeat)])
                source_started = True
                watches['source'] = safety.HeartbeatWatch(manifest['run_id'])
                source_deadline = now + 10
            if source_started:
                source_file = EVIDENCE / 'source/source_heartbeat.json'
                if source_file.exists():
                    fault_component = 'source'
                    source_record = safety.read_heartbeat(source_file, watches['source'])
                    if source_record.get('state') == 'FAULT':
                        raise RuntimeError('SOURCE_FAULT')
                    if source_record.get('state') == 'COMPLETE':
                        # Commands have ended. Keep measuring zeros until the adapter
                        # reports actual standstill, bounded by both wall deadlines.
                        if adapter_record.get('standstill') is True:
                            reason = 'TRIAL_COMMANDS_COMPLETE_STANDSTILL_OBSERVED'
                            completion_timing['normal_completion_started_monotonic_s'] = time.monotonic()
                            break
                elif now > source_deadline:
                    raise RuntimeError('SOURCE_HEARTBEAT_MISSING')
                fault_component = 'session'
            ready = bool(gui_ready and telemetry_ready and read_only_adapter_ready(adapter_record))
            sequence += 1
            safety.atomic_private(EVIDENCE / 'guard_heartbeat.json', {
                'run_id': manifest['run_id'], 'seq': sequence, 'monotonic_s': now,
                'state': 'READY_READ_ONLY' if ready else 'SUPERVISING',
                'pid': os.getpid(), 'adapter_pid': processes['adapter'].pid,
                'ready': ready, 'adapter': adapter_record, 'telemetry_ready': telemetry_ready,
                'gui_mode': gui_mode, 'gui_ready': gui_ready,
                'mode': manifest['mode'], 'mission_ready': False})
            safety.atomic_private(EVIDENCE / 'runtime_status.json', {
                'status': 'OBSERVING' if gui_ready else 'WAITING_FOR_WINDOWS',
                'updated_at_unix': time.time(), 'gui_ready': gui_ready,
                'run_id': manifest['run_id'], 'gui_mode': gui_mode,
                'windows': gui.get('windows', {}), 'window_error': gui.get('error'),
                'window_checked_monotonic_s': gui.get('checked_monotonic_s'),
                'window_machine': manifest.get('desktop', {}).get('machine'),
                'commissioning_mode': manifest['mode'], 'adapter_state': adapter_record.get('state'),
                'mission_ready': False, 'gate0': 'NOT_YET_VERIFIED', 'gate1': 'NOT_YET_VERIFIED'})
            # Renew only after every independent guard check has completed.
            safety.atomic_private(EVIDENCE / 'supervisor.lease', f'{time.monotonic():.9f}\n')
            next_boundary = (deadline_plan['planned_completion_monotonic_s']
                             if manifest['mode'] == 'prepare' and manifest.get('fault_drill', 'none') == 'none'
                             else deadline_plan['hard_deadline_monotonic_s'])
            time.sleep(min(0.05, max(0., next_boundary - time.monotonic())))
        if interrupted.is_set():
            reason = 'OPERATOR_OR_HOST_STOP'
    except BaseException as error:
        reason, code = f'{type(error).__name__}: {error}', 2
        safety.atomic_private(EVIDENCE / 'guard_fault.json', {
            'run_id': manifest['run_id'], 'reason': reason, 'monotonic_s': time.monotonic(),
            'component': fault_component,
            'adapter_pid': processes['adapter'].pid if 'adapter' in processes else None,
            'independent_of_adapter': True})
    finally:
        interrupted.set()
        normal_completion = code == 0 and safety.normal_telemetry_required(manifest, reason)
        observer_exit = {'observer_returncode': None, 'timed_out': True}
        finalization = {'status': 'NOT_REQUIRED', **observer_exit}
        try:
            sequence, observer_exit = finalize_processes(processes, manifest, sequence, adapter_record,
                evidence=EVIDENCE, normal_completion=normal_completion, completion_timing=completion_timing)
            finalization = {'status': 'NOT_REQUIRED', **observer_exit}
            if normal_completion:
                finalization = safety.telemetry_confirmation(EVIDENCE, manifest, **observer_exit)
                require_finalization_health(manifest, EVIDENCE)
            completion_timing['finalization_finished_monotonic_s'] = time.monotonic()
        except BaseException as error:
            code = 2
            reason = f'TELEMETRY_FINALIZATION_FAILED: {type(error).__name__}: {error}'
            finalization = {'status': 'FAILED', **observer_exit, 'error': reason}
            safety.atomic_private(EVIDENCE / 'guard_fault.json', {
                'run_id': manifest['run_id'], 'reason': reason, 'monotonic_s': time.monotonic(),
                'component': 'finalization', 'independent_of_adapter': True})
        for stream in logs:
            stream.close()
        safety.atomic_private(EVIDENCE / 'session_summary.json', {
            'schema_version': 1, 'run_id': manifest['run_id'], 'mode': manifest['mode'],
            'gui_mode': gui_mode, 'desktop_windows_observed': desktop_seen,
            'reason': reason, 'read_only_ready_observed': ready,
            'session_exit_code': code, 'error': reason if code else None,
            'completion_timing': completion_timing,
            'telemetry_finalization': finalization,
            'bringup_launcher_terminated': processes.get('bringup') is not None and processes['bringup'].poll() is not None,
            'containment_proof': 'Host must inspect owned container Running=false and Pid=0',
            'physical_stop_verified': False, 'dynamic_validation_complete': False,
            'mission_ready': False, 'gate0': 'NOT_YET_VERIFIED', 'gate1': 'NOT_YET_VERIFIED'})
        safety.atomic_private(EVIDENCE / 'runtime_status.json', {
            'status': 'STOPPED', 'gui_ready': False, 'updated_at_unix': time.time(), 'reason': reason})
    return code


if __name__ == '__main__':
    raise SystemExit(main())
