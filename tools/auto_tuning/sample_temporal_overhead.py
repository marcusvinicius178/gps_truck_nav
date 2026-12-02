#!/usr/bin/env python3
"""Observe one already running desktop prepare on the host, with Docker stats/top and /proc."""

import argparse
from contextlib import contextmanager
import hashlib
import json
import math
import os
from pathlib import Path
import re
import subprocess
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parent))
import commissioning_supervision as safety
from local_phase_a import docker_environment

DOCKER = ['/usr/bin/docker', '--host', 'unix:///var/run/docker.sock']
INSPECT_FORMAT = ('{"Id":{{json .Id}},"Image":{{json .Image}},"State":{{json .State}},'
                  '"Config":{"Labels":{{json .Config.Labels}}},"HostConfig":{"NetworkMode":{{json .HostConfig.NetworkMode}}}}')
PERIOD = 0.01
WINDOW = 100.0
RSS_SERIES = 'process-rss.jsonl'


def require(condition, message):
    if not condition:
        raise ValueError(message)


def read_json(path, limit):
    fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW)
    with os.fdopen(fd, 'rb') as stream:
        raw = stream.read(limit + 1)
    require(len(raw) <= limit, 'Oversize evidence: ' + path.name)
    return json.loads(raw)


def ready_manifest(session, case):
    # The operator can start terminal B as soon as terminal A starts. GUI announcements
    # can precede actual read-only readiness, and the manifest has a creation phase.
    deadline = time.monotonic() + 60
    while time.monotonic() < deadline:
        if (session / 'commissioning_report.json').exists():
            raise ValueError('Session already ended')
        try:
            manifest = read_json(session / 'manifest.json', 2_000_000)
            require(manifest['mode'] == 'prepare' and manifest['fault_drill'] == 'none'
                    and manifest['gui_mode'] == 'desktop'
                    and manifest.get('temporal_trace_enabled', False) is (case == 'prepare-normal'),
                    'Incompatible session')
            if 'deadline_plan' in manifest:
                latest = manifest['deadline_plan']['planned_completion_monotonic_s'] - 125
                deadline = min(deadline, latest)
                guard = read_json(session / 'guard_heartbeat.json', 65536)
                now = time.monotonic()
                require(guard['run_id'] == manifest['run_id'], 'Guard identity changed')
                if guard.get('ready') is True and 0 <= now - guard['monotonic_s'] < 1 and now < deadline:
                    return manifest, guard
        except FileNotFoundError:
            pass
        time.sleep(.05)
    raise ValueError('Read-only READY not observed in time for the paired window')


def process_stat(pid, proc_root=Path('/proc')):
    with (proc_root / str(pid) / 'stat').open('rb') as stream:
        raw = stream.read(8193)
    require(len(raw) <= 8192, 'Oversize process stat')
    fields = raw.rpartition(b')')[2].split()
    return int(fields[19]), int(fields[21]) * os.sysconf('SC_PAGE_SIZE')


def select_processes(top, adapter_pid, proc_root=Path('/proc')):
    require(type(adapter_pid) is int and adapter_pid > 1, 'Invalid guard adapter_pid')
    lines = top.splitlines()[1:]
    require(0 < len(lines) <= 2048, 'Invalid Docker top snapshot')
    roles = {'gzserver': [], 'commissioning_adapter': []}
    for line in lines:
        pid_text, comm = line.strip().split(maxsplit=1)
        pid = int(pid_text)
        if comm == 'gzserver':
            roles['gzserver'].append(pid)
        if comm in ('commissioning_adapter', 'commissioning_adapter'[:15]):
            fields = (proc_root / str(pid) / 'status').read_text().splitlines()
            namespace_pid = [int(row.split()[-1]) for row in fields if row.startswith('NSpid:')]
            if namespace_pid == [adapter_pid]:
                roles['commissioning_adapter'].append(pid)
    require(all(len(v) == 1 for v in roles.values()), 'Ambiguous or inaccessible process identity')
    return {role: values[0] for role, values in roles.items()}


def cpu_percent(line, cid):
    # Even with a pipe, streaming CLI versions may render a second copy to erase
    # stale screen characters, and emit lines consisting entirely of CSI controls.
    clean = re.sub(rb'\x1b\[(?:2J|J|K|H|1;1H)', b'', line).strip()
    if not clean:
        return None
    match = re.fullmatch(rb'([a-f0-9]{64})\s+([0-9]+(?:\.[0-9]+)?)%', clean)
    require(match and match[1].decode() == cid, 'Invalid CPU sample or container ID')
    value = float(match[2])
    require(math.isfinite(value), 'Nonfinite CPU percentage')
    return value


def cpu_coverage(rows, start, end):
    times = [row['monotonic_s'] for row in rows]
    return bool(times and all(start <= stamp < end for stamp in times)
                and times[0] - start <= 3 and end - times[-1] <= 3
                and all(0 < b - a <= 3 for a, b in zip(times, times[1:])))


@contextmanager
def buffered_rss_series(out, report):
    # Save complete observations even if PID verification or acquisition fails.
    # Defer serialization and disk writes until after the measurement window.
    rows = []
    with (out / RSS_SERIES).open('xb') as stream:
        report['rss_series_file'] = RSS_SERIES
        try:
            yield rows
        finally:
            # Bind the series to the run/PID/start-time identities in sampling.json.
            digest = hashlib.sha256()
            for row in rows:
                line = (json.dumps(row, separators=(',', ':'), allow_nan=False) + '\n').encode('ascii')
                stream.write(line)
                digest.update(line)
            stream.flush()
            report['rss_series_sha256'] = digest.hexdigest()


def measure(root, case, out, report):
    session = root / case
    manifest, guard = ready_manifest(session, case)
    cid = (session / 'container.id').read_text().strip()
    require(cid == manifest['container_id'], 'Container ID mismatch')
    env = docker_environment()
    info = json.loads(subprocess.check_output(DOCKER + ['inspect', '--format', INSPECT_FORMAT, cid], timeout=10, env=env))
    safety.verify_container(info, manifest)
    require(info['State']['Running'] is True, 'Container stopped')
    def live_processes():
        top = subprocess.check_output(DOCKER + ['top', cid, '-eo', 'pid,comm'], text=True, timeout=10, env=env)
        return select_processes(top, guard['adapter_pid'])

    pids = live_processes()
    starts = {role: process_stat(pid)[0] for role, pid in pids.items()}
    require(live_processes() == pids, 'Process identity changed during discovery')
    planned_start = manifest['deadline_plan']['planned_completion_monotonic_s'] - 120
    planned_end = planned_start + WINDOW
    report.update(run_id=manifest['run_id'], container_id=cid, image_id=manifest['image_id'],
                  source=manifest['source'], model_sha256=manifest['model_sha256'],
                  protocol_sha256=manifest['protocol_sha256'], trace_enabled=manifest.get('temporal_trace_enabled', False),
                  planned_start_monotonic_s=planned_start, planned_end_monotonic_s=planned_end,
                  boot_id=Path('/proc/sys/kernel/random/boot_id').read_text().strip(), processes=pids,
                  adapter_namespace_pid=guard['adapter_pid'],
                  process_start_ticks=starts, sample_period_s=PERIOD, sample_count=0, max_sampler_gap_s=0.0,
                  events=[], peak_summed_rss_bytes=None)
    require(time.monotonic() < planned_start - 2, 'Too late to start stats before the paired window')
    cpu = []
    pending = b''
    last_cpu_read = None
    slots = math.ceil(WINDOW / PERIOD)
    with buffered_rss_series(out, report) as rss_samples, \
            (out / 'docker-stats.jsonl').open('x') as log, (out / 'docker-stats.stderr').open('xb') as errors:
        worker = subprocess.Popen(DOCKER + ['stats', '--no-trunc', '--format', '{{.ID}} {{.CPUPerc}}', cid],
                                  stdout=subprocess.PIPE, stderr=errors, env=env)
        try:
            os.set_blocking(worker.stdout.fileno(), False)
            next_sample = planned_start
            next_slot = 0
            while True:
                now = time.monotonic()
                if now >= planned_end:
                    break
                require(worker.poll() is None, 'Docker stats stopped before the window ended')
                try:
                    pending += os.read(worker.stdout.fileno(), 4096)
                except BlockingIOError:
                    pass
                require(len(pending) <= 8192, 'Oversize CPU sample')
                while b'\n' in pending:
                    line, pending = pending.split(b'\n', 1)
                    percent = cpu_percent(line, cid)
                    if percent is None:
                        continue
                    if (b'\x1b[K' in line and last_cpu_read is not None
                            and last_cpu_read[1] == percent and now - last_cpu_read[0] < .1):
                        continue  # Second rendering of the same CLI frame.
                    last_cpu_read = (now, percent)
                    if planned_start <= now:
                        row = {'container_id': cid, 'monotonic_s': now, 'cpu_percent': percent}
                        cpu.append(row)
                        log.write(json.dumps(row) + '\n')
                if now < next_sample:
                    time.sleep(min(PERIOD, next_sample - now))
                    continue
                if 'started_monotonic_s' not in report:
                    report['started_monotonic_s'] = now
                hb = read_json(session / 'adapter/adapter_heartbeat.json', 65536)
                seq, stamp = hb['seq'], hb['monotonic_s']
                require(hb['run_id'] == manifest['run_id'] and type(seq) is int and seq > 0
                        and type(stamp) in (float, int) and math.isfinite(stamp), 'Invalid heartbeat')
                if not report['events'] or report['events'][-1]['seq'] != seq:
                    report['events'].append({'seq': seq, 'producer_monotonic_s': stamp,
                                             'sample_begin_monotonic_s': now,
                                             'sample_end_monotonic_s': time.monotonic()})
                # Window membership uses the original sampler tick. The RSS
                # interval brackets the two sequential reads and may cross the
                # window end if the kernel or scheduler delays either read.
                require(len(rss_samples) < slots, 'RSS sample count exceeds planned slots')
                by_process = {}
                rss_begin = time.monotonic()
                for role, pid in pids.items():
                    ticks, resident = process_stat(pid)
                    require(ticks == starts[role] and resident > 0, 'Process changed or RSS unavailable')
                    by_process[role] = resident
                rss_end = time.monotonic()
                rss_samples.append({'tick_monotonic_s': now, 'sample_begin_monotonic_s': rss_begin,
                                    'sample_end_monotonic_s': rss_end, 'rss_bytes': by_process})
                previous = report.get('last_sample_monotonic_s', planned_start)
                report['max_sampler_gap_s'] = max(report['max_sampler_gap_s'], now - previous)
                report['sample_count'] += 1
                report['last_sample_monotonic_s'] = now
                # After a sampling delay, skip stale sample times instead of busy-looping.
                next_slot = max(next_slot + 1, math.floor((now - planned_start) / PERIOD) + 1)
                next_sample = planned_start + next_slot * PERIOD
            report['finished_monotonic_s'] = time.monotonic()
        finally:
            if worker.poll() is None:
                worker.terminate()
            try:
                report['docker_stats_exit'] = worker.wait(timeout=2)
            except subprocess.TimeoutExpired:
                worker.kill()
                report['docker_stats_exit'] = worker.wait(timeout=2)
            worker.stdout.close()
        require(live_processes() == pids and
                all(process_stat(pid)[0] == starts[role] for role, pid in pids.items()),
                'Process identity changed during sampling')
    # max() retains the first sample on ties. The two individual maxima can
    # fall on different ticks; the historical gate uses the same-tick sum.
    peak = 0
    if rss_samples:
        peak_sample = max(rss_samples, key=lambda row: sum(row['rss_bytes'].values()))
        peak = sum(peak_sample['rss_bytes'].values())
        peaks_by_process = {}
        for role in pids:
            row = max(rss_samples, key=lambda row: row['rss_bytes'][role])
            peaks_by_process[role] = {'rss_bytes': row['rss_bytes'][role], 'tick_monotonic_s': row['tick_monotonic_s'],
                                      'sample_begin_monotonic_s': row['sample_begin_monotonic_s'],
                                      'sample_end_monotonic_s': row['sample_end_monotonic_s']}
        report.update(summed_rss_peak_sample=peak_sample, rss_peaks_by_process=peaks_by_process)
    events = report['events']
    skips = [[a['seq'], b['seq']] for a, b in zip(events, events[1:]) if b['seq'] != a['seq'] + 1]
    gaps = [b['producer_monotonic_s'] - a['producer_monotonic_s'] for a, b in zip(events, events[1:])]
    coverage = bool(events and events[0]['sample_begin_monotonic_s'] - planned_start <= .1
                    and planned_end - events[-1]['sample_end_monotonic_s'] <= .1
                    and planned_end - report['last_sample_monotonic_s'] <= .1)
    complete = coverage and not skips and bool(gaps) and min(gaps) > 0
    report.update(peak_summed_rss_bytes=peak, sequence_gaps=skips, window_edges_covered=coverage,
                  heartbeat_sequence_complete_in_observed_window=complete,
                  max_heartbeat_gap_s=max(gaps) if complete else None, cpu_sample_count=len(cpu),
                  cpu_mean_percent=sum(row['cpu_percent'] for row in cpu) / len(cpu) if cpu else None)
    require(complete and cpu_coverage(cpu, planned_start, planned_end), 'Incomplete heartbeat/RSS/CPU window')
    require(report['docker_stats_exit'] in (0, -15) and not (out / 'docker-stats.stderr').stat().st_size,
            'Docker stats failed or reported diagnostics')


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, required=True)
    parser.add_argument('--case', choices=('baseline-normal', 'prepare-normal'), required=True)
    args = parser.parse_args(argv)
    root = args.root.resolve(strict=True)
    out = root / (args.case + '-metrics')
    out.mkdir(mode=0o700)
    report = {'status': 'SAMPLING_INCONCLUSIVE', 'case': args.case, 'errors': []}
    try:
        measure(root, args.case, out, report)
        report['status'] = 'SAMPLING_COMPLETE'
    except (OSError, ValueError, KeyError, IndexError, TypeError, subprocess.SubprocessError, KeyboardInterrupt) as error:
        report['errors'].append(f'{type(error).__name__}: {error}')
    with (out / 'sampling.json').open('x') as stream:
        json.dump(report, stream, indent=2, allow_nan=False)
        stream.write('\n')
    print(report['status'], out)
    return 0 if report['status'] == 'SAMPLING_COMPLETE' else 2


if __name__ == '__main__':
    raise SystemExit(main())
