#!/usr/bin/env python3
"""Host commissioning supervisor. Default preparation has no actuator publisher.

No host ROS installation is used. A new isolated container owns all simulation
processes. Its guard watches this host's lease; this process independently
watches the guard and can kill only the recorded, identity-checked container.
"""

import argparse
from http.server import HTTPServer
import json
import math
import os
from pathlib import Path
import re
import select
import signal
import subprocess
import sys
import tempfile
import threading
import time
import uuid

# Explicit reviewed sibling modules; host invocation may use python3 -I.
sys.path.insert(0, str(Path(__file__).resolve().parent))
import commissioning_supervision as safety
from commissioning_source import protocol
import local_phase_a as phase
import visual_observer as visual
import desktop_display


MODEL = 'config/auto_tuning/plant_candidate/models/arocs_truck_candidate/model.sdf'


class StartPrompt:
    """One bounded, nonblocking terminal line; no stdin worker to survive shutdown.

    Do not call input()/readline(): a partial line on a readable pipe can block.
    Read at most 129 bytes per supervisor iteration without changing fd flags.
    The host loop remains the sole owner of accepting START and writing its file.
    """
    def __init__(self, message, stream=None):
        self.fd = (sys.stdin if stream is None else stream).fileno()
        self.buffer = bytearray()
        self.closed = False
        print(message, end='', flush=True)

    def poll(self):
        if self.closed:
            return False
        for _ in range(129):
            if not select.select([self.fd], [], [], 0)[0]:
                return False
            value = os.read(self.fd, 1)
            if not value or value == b'\n':
                answer = value == b'\n' and self.buffer == b'START'
                self.close()
                return answer
            self.buffer.extend(value)
            if len(self.buffer) > 128:
                self.close()
                return False
        return False

    def close(self):
        # Borrowed stdin belongs to the caller; never close or change its flags.
        self.closed = True
        self.buffer.clear()


def read_desktop_runtime(output, state):
    """Owned live window evidence; desktop never depends on an Xvfb screenshot."""
    record = json.loads((output / 'runtime_status.json').read_text())
    age = time.time() - record.get('updated_at_unix', 0)
    checked = record.get('window_checked_monotonic_s')
    if (record.get('run_id') != state['run_id'] or record.get('gui_mode') != 'desktop'
            or record.get('window_machine') != state['desktop']['machine']
            or record.get('status') != 'OBSERVING' or record.get('gui_ready') is not True
            or not 0 <= age < 5 or not isinstance(checked, (float, int))
            or not 0 <= time.monotonic() - checked < 4
            or not {'gazebo', 'rviz'} <= record.get('windows', {}).keys()):
        raise ValueError('Owned desktop windows are not confirmed live')
    return record


def protocol_record():
    return {'schema_version': 1, 'trials': {name: protocol(name) for name in ('straight', 'left', 'right')},
            'host_lease_timeout_s': safety.HOST_LEASE_TIMEOUT,
            'process_heartbeat_timeout_s': safety.PROCESS_HEARTBEAT_TIMEOUT,
            'execution_wall_limit_s': safety.EXECUTION_WALL_LIMIT,
            'scope': 'SIMULATION_COMMISSIONING_ONLY_NO_NAV2_GOALS'}


def inspect_bounded(runner, docker, cid, name):
    result = json.loads(runner.run(name, docker + ['inspect', cid], timeout=5))
    if not isinstance(result, list) or len(result) != 1 or not isinstance(result[0], dict):
        raise phase.PhaseError('Invalid Docker inspection')
    return result[0]


def stop_owned(session, state=None, *, runner=None, docker=None):
    """Immediate simulator containment; no graceful stale-command interval."""
    state = state or json.loads((session / 'manifest.json').read_text())
    # Revoke the session independently before any Docker RPC can block. The
    # container guard checks this request; its run ID prevents cross-session use.
    safety.atomic_private(session / 'cancel.request.json', {
        'run_id': state['run_id'], 'monotonic_s': time.monotonic(), 'reason': 'HOST_CONTAINMENT_REQUEST'})
    if runner is None:
        operations = session / 'operations'
        operations.mkdir(mode=0o700, exist_ok=True)
        runner = phase.Runner(Path(tempfile.mkdtemp(prefix='stop.', dir=operations)))
    docker = docker or phase.docker_prefix()
    cid = state.get('container_id') or phase.owned_id(session / 'container.id')
    if cid is None:
        return {'status': 'NO_CONTAINER_CREATED'}
    state = {**state, 'container_id': cid}
    info = inspect_bounded(runner, docker, cid, 'stop_identity')
    safety.verify_container(info, state)
    kill_error = None
    if info.get('State', {}).get('Running') is True:
        try:
            runner.run('kill_owned_simulator', docker + ['kill', '--signal', 'KILL', cid], timeout=5)
        except (OSError, phase.PhaseError, subprocess.SubprocessError) as error:
            kill_error = str(error)
    after = inspect_bounded(runner, docker, cid, 'stopped_identity')
    safety.verify_container(after, state)
    if after.get('State', {}).get('Running') is not False or after.get('State', {}).get('Pid') != 0:
        raise phase.PhaseError('INDEPENDENT_STOP_NOT_CONFIRMED: owned simulator still running')
    result = {'status': 'OWNED_SIMULATOR_TERMINATED', 'container_id': cid, 'running': False,
              'pid': 0, 'kill_error': kill_error, 'physical_braking_verified': False}
    safety.atomic_private(session / 'containment.json', result)
    return result


def verify_preparation(record, source, image):
    if 'gazebo_clock_rate_hz' in record:
        raise phase.PhaseError('Experimental clock preparation cannot qualify the default execution clock')
    if (record.get('mode') != 'prepare' or record.get('read_only_ready_observed') is not True
            or record.get('status') != 'PREPARATION_COLLECTED' or record.get('error') is not None
            or record.get('source') != source or record.get('image_id') != image
            or record.get('actuator_publishers_created') != 0
            or record.get('containment', {}).get('status') != 'OWNED_SIMULATOR_TERMINATED'):
        raise phase.PhaseError('Preparation must demonstrate read-only readiness and owned simulator termination')


def verify_desktop_proof(directory, report, state):
    """Bind a desktop fault proof to its own run and the exact current plant.

    These are previously collected read-only artifacts, never a substitute
    for the separate operator authorization or the live START confirmation.
    """
    directory = Path(directory)
    manifest = json.loads((directory / 'manifest.json').read_text())
    expected = {'mode': 'prepare', 'gui_mode': 'desktop',
                'navigation_profile': 'candidate20kmh',
                **{key: state[key] for key in
                   ('source', 'image_id', 'model_sha256', 'protocol_sha256')}}
    run_id, cid = manifest.get('run_id'), manifest.get('container_id')
    delay = report.get('fault_to_host_containment_wall_s')
    containment = report.get('containment', {})
    cleanup = report.get('display_cleanup', {})
    if (any(manifest.get(key) != value or report.get(key) != value
            for key, value in expected.items())
            or not isinstance(run_id, str) or re.fullmatch('[0-9a-f]{32}', run_id) is None
            or report.get('run_id') != run_id
            or not isinstance(cid, str) or re.fullmatch('[0-9a-f]{64}', cid) is None
            or report.get('container_id') != cid or containment.get('container_id') != cid
            or manifest.get('fault_drill') != report.get('fault_drill')
            or report.get('fault_drill') not in ('adapter', 'session')
            or report.get('fault_drill_triggered') is not True
            or report.get('fault_drill_passed') is not True
            or type(report.get('actuator_publishers_created')) is not int
            or report['actuator_publishers_created'] != 0
            or containment.get('status') != 'OWNED_SIMULATOR_TERMINATED'
            or containment.get('running') is not False
            or type(containment.get('pid')) is not int or containment['pid'] != 0
            or not isinstance(delay, (int, float)) or isinstance(delay, bool)
            or not math.isfinite(delay) or not 0 <= delay < 3
            or cleanup.get('status') != 'DESKTOP_ACCESS_REVOKED'
            or cleanup.get('run_id') != run_id
            or type(cleanup.get('guardian_returncode')) is not int
            or cleanup['guardian_returncode'] != 0
            or cleanup.get('authorization_revoked') is not True
            or cleanup.get('credentials_removed') is not True):
        raise phase.PhaseError('Desktop proof identity, containment or credential cleanup invalid')
    return {'run_id': run_id, 'fault_drill': report['fault_drill'],
            'gui_mode': 'desktop', 'container_id': cid,
            'manifest_sha256': safety.digest(directory / 'manifest.json'),
            'report_sha256': safety.digest(directory / 'commissioning_report.json')}


def run(args):
    gui_mode = getattr(args, 'gui_mode', 'xvfb')
    if gui_mode not in ('xvfb', 'desktop') or args.operation not in ('prepare', 'execute'):
        raise phase.PhaseError('Explicit commissioning operation and reviewed GUI mode required')
    temporal_trace_enabled = getattr(args, 'temporal_trace', False)
    if type(temporal_trace_enabled) is not bool:
        raise phase.PhaseError('Temporal trace selection must be an explicit boolean')
    if temporal_trace_enabled and args.operation != 'prepare':
        raise phase.PhaseError('Temporal trace is restricted to read-only preparation')
    clock_rate = getattr(args, 'gazebo_clock_rate_hz', None)
    if clock_rate is not None and (args.operation != 'prepare' or clock_rate != '50.0'):
        raise phase.PhaseError('Only 50.0 Hz in read-only preparation is supported for DDS-5F')
    repo, output = args.repo.resolve(), args.output_dir.absolute()
    if (output.exists() or output.is_symlink() or output.resolve().is_relative_to(repo)
            or any(c in str(output) for c in (',', '\r', '\n'))):
        raise phase.PhaseError('Use a new output directory outside the checkout')
    output.mkdir(mode=0o700)
    runner, docker = phase.Runner(output), phase.docker_prefix()
    state = {'schema_version': 1, 'mode': args.operation, 'run_id': uuid.uuid4().hex,
             'navigation_profile': 'candidate20kmh', 'trial': 'straight',
             'status': 'STARTING', 'fault_drill': getattr(args, 'fault_drill', 'none'),
             'duration_wall_s': args.duration, 'mission_ready': False,
             'gui_mode': gui_mode,
             'gate0': 'NOT_YET_VERIFIED', 'gate1': 'NOT_YET_VERIFIED'}
    if temporal_trace_enabled:
        state['temporal_trace_enabled'] = True
    if clock_rate is not None:
        state['gazebo_clock_rate_hz'] = float(clock_rate)
    server = thread = None
    desktop = None
    display_cleanup = None
    operator_started, start_prompt = False, None
    reason = 'DURATION_LIMIT_REACHED'
    ready_seen, drill_triggered, drill_time, publisher_count = False, False, None, None
    failure = None
    telemetry_finalization = None
    completion_timing = None
    normal_completion_confirmed_at = None
    deadline_plan = None
    started = time.monotonic()
    try:
        source = phase.source_snapshot(repo, runner)
        build = json.loads((args.build_dir / 'status.json').read_text())
        probe = json.loads((args.probe_dir / 'status.json').read_text())
        image = build.get('image_id')
        if (build.get('status') != 'IMAGE_VALIDATED' or build.get('stage') != 'build'
                or probe.get('status') != 'OBSERVATIONS_COLLECTED' or probe.get('stage') != 'probe'
                or probe.get('navigation_profile') != 'candidate20kmh'
                or source != build.get('source') or source != probe.get('source')
                or image != probe.get('image_id') or (args.build_dir / 'image_id.txt').read_text().strip() != image):
            raise phase.PhaseError('Exact clean source, IMAGE_VALIDATED and candidate20kmh probe required')
        phase.readiness_result(args.probe_dir)
        phase.image_inspection(runner, docker, image, 'image_identity')
        safety.atomic_private(output / 'protocol.json', protocol_record())
        state.update(source=source, image_id=image, model_sha256=safety.digest(repo / MODEL),
                     protocol_sha256=safety.digest(output / 'protocol.json'))
        if temporal_trace_enabled and (
                not isinstance(source.get('commit'), str)
                or re.fullmatch(r'[0-9a-f]{40}', source['commit']) is None
                or not isinstance(image, str) or re.fullmatch(r'sha256:[0-9a-f]{64}', image) is None):
            raise phase.PhaseError('Temporal trace requires exact source and image identities')
        if args.operation == 'execute':
            prepared = json.loads((args.prepare_dir / 'manifest.json').read_text())
            report = json.loads((args.prepare_dir / 'commissioning_report.json').read_text())
            verify_preparation(report, source, image)
            other = json.loads((args.watchdog_proof_dir / 'commissioning_report.json').read_text())
            verify_preparation(other, source, image)
            proofs = {item.get('fault_drill'): item for item in (report, other)}
            if set(proofs) != {'adapter', 'session'} or any(x.get('fault_drill_passed') is not True for x in proofs.values()):
                raise phase.PhaseError('Both adapter-loss and session-loss read-only containment proofs are required')
            if any(item.get('gui_mode', 'xvfb') != gui_mode for item in proofs.values()):
                raise phase.PhaseError('Both containment proofs must use the requested GUI mode')
            if gui_mode == 'desktop':
                state['desktop_proofs'] = [verify_desktop_proof(directory, record, state)
                    for directory, record in ((args.prepare_dir, report), (args.watchdog_proof_dir, other))]
                if len({proof['run_id'] for proof in state['desktop_proofs']}) != 2:
                    raise phase.PhaseError('Desktop containment proofs require distinct run IDs')
            if (prepared['model_sha256'] != state['model_sha256']
                    or prepared['protocol_sha256'] != state['protocol_sha256']):
                raise phase.PhaseError('Prepared model or protocol changed')
            state['run_id'] = prepared['run_id']
            approval = safety.verify_authorization(json.loads(args.authorization.read_text()), state)
            state.update(trial=approval['trial'], authorization_id=safety.digest(args.authorization))
            # A prepared identity is single-use, including failed launch attempts.
            with (args.prepare_dir / 'authorization.used').open('x') as record:
                record.write(json.dumps({'authorization_sha256': state['authorization_id'], 'output': str(output)}))
            safety.atomic_private(output / 'authorization.json', approval)
        display_options = []
        if gui_mode == 'desktop':
            desktop = desktop_display.DesktopSession.start(output, state['run_id'], args.duration)
            state['desktop'] = desktop.metadata
            display_options = desktop.docker_options()
            safety.atomic_private(output / 'display_access.json', desktop.metadata)
        safety.atomic_private(output / 'manifest.json', state)
        safety.atomic_private(output / 'host.lease', f'{time.monotonic():.9f}\n')
        command = docker + phase.container_options(output, state['run_id'], 'commissioning-' + args.operation) + display_options + [
            '--label', 'nav2.phase_a.role=commissioning', image,
            'python3', '/opt/auto_tuning/tools/commissioning_session.py']
        runner.run('commissioning_create', command, capture=False)
        state['container_id'] = phase.owned_id(output / 'container.id')
        safety.verify_container(inspect_bounded(runner, docker, state['container_id'], 'created_identity'), state)
        # The host and container share this monotonic budget. Include Docker
        # startup in it; never add a second grace interval beyond the hard bound.
        started = time.monotonic()
        deadline_plan = safety.make_deadline_plan(state['run_id'], args.duration, started)
        state['deadline_plan'] = deadline_plan
        safety.atomic_private(output / 'manifest.json', state)
        safety.atomic_private(output / 'host.lease', f'{time.monotonic():.9f}\n')
        runner.run('commissioning_start', docker + ['start', state['container_id']], timeout=10)
        watch = safety.HeartbeatWatch(state['run_id'])
        heartbeat_seen = False
        gui_announced = False
        while True:
            current = time.monotonic()
            safety.require_before_deadline(deadline_plan, current)
            cancellation = output / 'cancel.request.json'
            if cancellation.is_file():
                if json.loads(cancellation.read_text()).get('run_id') != state['run_id']:
                    raise phase.PhaseError('Cancellation identity mismatch')
                reason = 'OPERATOR_CANCELLED'
                break
            # This loop is independent of HTTP/rendering and ROS callbacks.
            if desktop:
                desktop.check_alive()
            safety.atomic_private(output / 'host.lease', f'{current:.9f}\n')
            if (output / 'guard_fault.json').is_file():
                fault = json.loads((output / 'guard_fault.json').read_text())
                reason = fault.get('reason', 'GUARD_FAULT')
                expected = (drill_triggered and state['fault_drill'] == 'adapter'
                    and fault.get('component') == 'adapter'
                    and fault.get('run_id') == state['run_id'] and 'HEARTBEAT' in reason)
                if not expected:
                    failure = reason
                break
            if (output / 'session_summary.json').is_file():
                safety.check_terminal_evidence(output, state)
                summary = json.loads((output / 'session_summary.json').read_text())
                if summary.get('run_id') != state['run_id'] or summary.get('mode') != args.operation:
                    raise phase.PhaseError('Session summary identity mismatch')
                reason = summary.get('reason', 'SESSION_ENDED')
                if args.operation == 'execute' and reason != 'TRIAL_COMMANDS_COMPLETE_STANDSTILL_OBSERVED':
                    failure = reason
                elif args.operation == 'prepare' and reason != 'DURATION_LIMIT_REACHED':
                    failure = reason
                if safety.normal_telemetry_required(state, reason):
                    # A summary cannot replace the independent live guard.
                    # Check it before intentional host containment; a stalled
                    # finalizer must not become successful by writing late.
                    guard = safety.read_heartbeat(output / 'guard_heartbeat.json', watch)
                    adapter = guard.get('adapter', {})
                    if guard.get('fault') or guard.get('state') in ('FAULT', 'STOPPED'):
                        raise phase.PhaseError('SESSION_GUARD_TERMINAL_AT_COMPLETION')
                    if adapter.get('fault') or adapter.get('state') in ('FAULT', 'STOPPED'):
                        raise phase.PhaseError('ADAPTER_TERMINAL_AT_COMPLETION')
                    count = adapter.get('publisher_created')
                    if type(count) is bool:
                        publisher_count = int(count)
                    if args.operation == 'prepare' and count is True:
                        raise phase.PhaseError('PREPARATION_CREATED_ACTUATOR_PUBLISHER')
                    telemetry_finalization = safety.verify_telemetry_confirmation(summary, state, output)
                    safety.verify_completion_timing(summary, state, time.monotonic())
                    completion_timing = summary['completion_timing']
                    # The adapter may have published a terminal record while
                    # the observer summary was being checked. It wins over a
                    # normal completion, including during the finalizer.
                    safety.check_terminal_evidence(output, state)
                    safety.require_before_deadline(deadline_plan, time.monotonic())
                break
            guard_file = output / 'guard_heartbeat.json'
            if guard_file.exists():
                heartbeat_seen = True
                try:
                    guard = safety.read_heartbeat(guard_file, watch)
                except (OSError, ValueError) as error:
                    reason = 'SESSION_GUARD_HEARTBEAT_FAILED: ' + str(error)
                    if not drill_triggered or state['fault_drill'] != 'session':
                        failure = reason
                    break
                adapter = guard.get('adapter', {})
                count = adapter.get('publisher_created')
                if type(count) is bool:
                    publisher_count = int(count)
                ready_seen |= guard.get('ready') is True
                if args.operation == 'prepare' and count is True:
                    raise phase.PhaseError('PREPARATION_CREATED_ACTUATOR_PUBLISHER')
                if not gui_announced and (output / 'runtime_status.json').is_file():
                    try:
                        if gui_mode == 'desktop':
                            read_desktop_runtime(output, state)
                            print('Gazebo e RViz disponíveis no desktop: use Alt-Tab e os controles de câmera.', flush=True)
                            print('Somente observação.' if args.operation == 'prepare' else
                                  'Aguardando START manual para o único trecho autorizado.', flush=True)
                            print('Ctrl-C encerra esta simulação; fechar uma janela provoca contenção.', flush=True)
                        else:
                            visual.read_frame(output)
                            token = uuid.uuid4().hex
                            server = HTTPServer(('127.0.0.1', args.port),
                                                visual.handler_for(output, token, args.port, capture_frames=3))
                            thread = threading.Thread(target=server.serve_forever, daemon=True)
                            thread.start()
                            print(f'Observação: http://127.0.0.1:{args.port}/{token}/', flush=True)
                            print('Ctrl-C encerra somente esta simulação. Fechar a aba não encerra o ensaio.', flush=True)
                        gui_announced = True
                    except ValueError:
                        pass
                start_ready = (gui_announced and guard.get('telemetry_ready') is True
                               and adapter.get('observations_ready') is True)
                if args.operation == 'execute' and gui_mode == 'desktop' and start_ready:
                    try:
                        read_desktop_runtime(output, state)
                        start_ready = guard.get('gui_ready') is True and guard.get('gui_mode') == 'desktop'
                    except (OSError, ValueError):
                        start_ready = False
                if args.operation == 'execute' and start_ready and start_prompt is None:
                    deadline = adapter.get('arming_deadline_monotonic_s')
                    remaining = (f' Restam {max(0., deadline - time.monotonic()):.1f} s de ARMING.'
                                 if isinstance(deadline, (int, float)) and math.isfinite(deadline) else '')
                    start_prompt = StartPrompt('Confirme a imagem ao vivo e a área livre.' + remaining +
                        ' Digite START para iniciar este único trecho: ')
                if start_prompt is not None and start_prompt.poll():
                    operator_started = True
                if operator_started and not (output / 'operator_start.json').exists():
                    if not start_ready:
                        raise phase.PhaseError('START_READINESS_LOST')
                    safety.atomic_private(output / 'operator_start.json', {
                        'run_id': state['run_id'], 'authorization_id': state['authorization_id'],
                        'monotonic_s': time.monotonic()})
                if ready_seen and state['fault_drill'] != 'none' and not drill_triggered:
                    target = guard.get('adapter_pid') if state['fault_drill'] == 'adapter' else guard.get('pid')
                    if type(target) is not int or target <= 1:
                        raise phase.PhaseError('Invalid owned process identity for read-only fault drill')
                    drill_time = time.monotonic()
                    safety.atomic_private(output / 'fault_injection.json', {
                        'target': state['fault_drill'], 'signal': 'SIGSTOP', 'pid': target,
                        'monotonic_s': drill_time, 'actuator_publishers_created': publisher_count})
                    runner.run('inject_read_only_process_stall', docker + ['exec', state['container_id'],
                        '/bin/kill', '-STOP', str(target)], timeout=3)
                    drill_triggered = True
                if drill_triggered and time.monotonic() - drill_time > 3:
                    raise phase.PhaseError('Fault drill did not terminate supervision within 3 wall seconds')
            elif heartbeat_seen or current - started > safety.STARTUP_TIMEOUT:
                raise phase.PhaseError('Session guard heartbeat missing')
            time.sleep(max(0., min(0.05,
                deadline_plan['hard_deadline_monotonic_s'] - time.monotonic())))
    except KeyboardInterrupt:
        reason = 'OPERATOR_CANCELLED'
    except BaseException as error:
        failure = reason = f'{type(error).__name__}: {error}'
    finally:
        containment = None
        try:
            containment = stop_owned(output, state, runner=runner, docker=docker)
        except Exception as error:
            failure = 'INDEPENDENT_STOP_NOT_CONFIRMED: ' + str(error)
        if failure is None and telemetry_finalization is not None:
            try:
                # Check after owned-container termination as well: a FAULT
                # written at the summary/containment boundary is still final.
                safety.check_terminal_evidence(output, state)
                safety.require_before_deadline(deadline_plan, time.monotonic())
            except Exception as error:
                failure = reason = f'NORMAL_COMPLETION_NOT_CONFIRMED: {type(error).__name__}: {error}'
        if start_prompt is not None:
            start_prompt.close()
        containment_delay = time.monotonic() - drill_time if drill_time else None
        if drill_triggered and containment_delay >= 3:
            failure = 'FAULT_CONTAINMENT_EXCEEDED_3_WALL_SECONDS'
        # Revoke only this display credential, after immediate plant containment.
        if desktop:
            try:
                display_cleanup = desktop.close()
                safety.atomic_private(output / 'display_cleanup.json', display_cleanup)
                if (display_cleanup.get('status') != 'DESKTOP_ACCESS_REVOKED'
                        or display_cleanup.get('authorization_revoked') is not True
                        or display_cleanup.get('credentials_removed') is not True):
                    raise RuntimeError('Session display credential revocation/removal not confirmed')
            except Exception as error:
                failure = (failure + '; ' if failure else '') + 'DESKTOP_AUTH_CLEANUP_FAILED: ' + str(error)
        if args.operation == 'prepare' and not ready_seen and reason != 'OPERATOR_CANCELLED' and failure is None:
            failure = 'READ_ONLY_READINESS_NOT_OBSERVED'
        if args.operation == 'execute' and reason not in ('TRIAL_COMMANDS_COMPLETE_STANDSTILL_OBSERVED', 'OPERATOR_CANCELLED') and failure is None:
            failure = 'BOUNDED_TRIAL_NOT_COMPLETED'
        if (args.operation == 'prepare' and state['fault_drill'] != 'none' and reason != 'OPERATOR_CANCELLED'
                and failure is None and not (drill_triggered and ready_seen and publisher_count == 0 and 'HEARTBEAT' in reason)):
            failure = 'FAULT_DRILL_DID_NOT_PROVE_EXPECTED_CONTAINMENT'
        if (reason != 'OPERATOR_CANCELLED' and failure is None
                and ((args.operation == 'prepare' and state['fault_drill'] == 'none')
                     or args.operation == 'execute') and telemetry_finalization is None):
            failure = 'NORMAL_TELEMETRY_FINALIZATION_NOT_CONFIRMED'
        if failure is None and telemetry_finalization is not None:
            try:
                safety.check_terminal_evidence(output, state)
                normal_completion_confirmed_at = time.monotonic()
                safety.require_before_deadline(deadline_plan, normal_completion_confirmed_at)
            except Exception as error:
                normal_completion_confirmed_at = None
                failure = reason = f'NORMAL_COMPLETION_NOT_CONFIRMED: {type(error).__name__}: {error}'
        # Stop the simulator before waiting for any browser worker or log I/O.
        if server:
            server.shutdown()
            server.server_close()
        if state.get('container_id'):
            try:
                runner.run('container_console', docker + ['logs', state['container_id']], timeout=5, capture=False)
            except Exception:
                pass
        if failure is None and telemetry_finalization is not None:
            try:
                safety.check_terminal_evidence(output, state)
            except Exception as error:
                normal_completion_confirmed_at = None
                failure = reason = f'NORMAL_COMPLETION_NOT_CONFIRMED: {type(error).__name__}: {error}'
        report = {**state, 'status': 'FAILED' if failure else 'CANCELLED' if reason == 'OPERATOR_CANCELLED' else 'PREPARATION_COLLECTED' if args.operation == 'prepare' else 'TRIAL_COLLECTED',
            'reason': reason, 'error': failure, 'read_only_ready_observed': ready_seen,
            'telemetry_finalization': telemetry_finalization,
            'normal_telemetry_confirmed': bool(telemetry_finalization is not None
                and failure is None and normal_completion_confirmed_at is not None),
            'completion_timing': completion_timing,
            'normal_completion_confirmed_monotonic_s': normal_completion_confirmed_at,
            'actuator_publishers_created': publisher_count, 'containment': containment,
            'display_cleanup': display_cleanup,
            'fault_drill_triggered': drill_triggered,
            'fault_drill_passed': bool(drill_triggered and not failure and ready_seen and publisher_count == 0
                and ('HEARTBEAT' in reason)
                and containment and containment.get('status') == 'OWNED_SIMULATOR_TERMINATED'),
            'fault_to_host_containment_wall_s': containment_delay,
            'physical_stop_verified': False, 'dynamic_validation_complete': False,
            'elapsed_wall_s': time.monotonic() - started}
        safety.atomic_private(output / 'commissioning_report.json', report)
        if args.operation == 'prepare' and clock_rate is None and gui_mode == 'xvfb' and 'source' in state:
            safety.atomic_private(output / 'authorization.template.json', {
                'schema_version': 1, 'scope': 'SIMULATION_COMMISSIONING', 'run_id': state['run_id'],
                'source_commit': state['source']['commit'], 'image_id': state['image_id'],
                'model_sha256': state['model_sha256'], 'protocol_sha256': state['protocol_sha256'],
                'navigation_profile': 'candidate20kmh', 'trial': 'straight',
                'motion_authorized': False, 'area_confirmed_clear': False,
                'operator': '', 'authorization_reference': '', 'expires_at_unix': 0})
        print(json.dumps(report, indent=2), flush=True)
    return 2 if failure else 130 if reason == 'OPERATOR_CANCELLED' else 0


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='operation', required=True)
    for name in ('prepare', 'execute'):
        p = sub.add_parser(name)
        for option in ('repo', 'build-dir', 'probe-dir', 'output-dir'):
            p.add_argument('--' + option, type=Path, required=True)
        p.add_argument('--port', type=int, default=8765)
        p.add_argument('--duration', type=float, default=120 if name == 'prepare' else 60)
        p.add_argument('--gui-mode', choices=('xvfb', 'desktop'), default='xvfb')
        if name == 'prepare':
            p.add_argument('--fault-drill', choices=('none', 'adapter', 'session'), default='none')
            p.add_argument('--gazebo-clock-rate-hz', choices=('50.0',),
                           help='DDS-5F read-only candidate20kmh startup override (default: plugin setting)')
            p.add_argument('--temporal-trace', action='store_true', default=False,
                           help='Enable bounded adapter temporal diagnostics in read-only preparation only')
        else:
            for option in ('prepare-dir', 'watchdog-proof-dir', 'authorization'):
                p.add_argument('--' + option, type=Path, required=True)
    for name in ('status', 'stop'):
        p = sub.add_parser(name)
        p.add_argument('--session-dir', type=Path, required=True)
    args = parser.parse_args(argv)
    if args.operation in ('status', 'stop'):
        state = json.loads((args.session_dir / 'manifest.json').read_text())
        if args.operation == 'stop':
            result = stop_owned(args.session_dir, state)
        else:
            operations = args.session_dir / 'operations'
            operations.mkdir(mode=0o700, exist_ok=True)
            runner = phase.Runner(Path(tempfile.mkdtemp(prefix='status.', dir=operations)))
            info = inspect_bounded(runner, phase.docker_prefix(), state['container_id'], 'status_identity')
            safety.verify_container(info, state)
            latest = json.loads((args.session_dir / 'guard_heartbeat.json').read_text()) if (args.session_dir / 'guard_heartbeat.json').is_file() else None
            age = time.monotonic() - latest.get('monotonic_s', 0) if latest else None
            running = info.get('State', {}).get('Running') is True
            result = {'status': 'STOPPED' if not running else 'RUNNING' if age is not None and 0 <= age < safety.PROCESS_HEARTBEAT_TIMEOUT else 'STALE_OR_STARTING',
                      'container_state': info.get('State'), 'guard_age_wall_s': age,
                      'manifest': state, 'last_guard_evidence': latest,
                      'report': json.loads((args.session_dir / 'commissioning_report.json').read_text())
                      if (args.session_dir / 'commissioning_report.json').is_file() else None,
                      'mission_ready': False}
        print(json.dumps(result, indent=2))
        return 0
    limit = safety.PREPARE_WALL_LIMIT if args.operation == 'prepare' else safety.EXECUTION_WALL_LIMIT
    if not 10 <= args.duration <= limit or not 1024 <= args.port <= 65535:
        parser.error('Duration or localhost port outside reviewed bounds')
    return run(args)


if __name__ == '__main__':
    signal.signal(signal.SIGTERM, phase.interrupted)
    raise SystemExit(main())
