#!/usr/bin/env python3
"""Review archived simulator evidence against the predeclared OFF/ON screening limits."""
import argparse
from decimal import Decimal
import json
import math
from pathlib import Path
import re
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))
import analyze_temporal_trace as decoder
import check_r1_evidence as r1
from commissioning_session import NORMAL_TRACE_CLOSE_LEAD_S
from sample_temporal_overhead import WINDOW, cpu_coverage, require


def finite(value):
    return type(value) in (float, int) and math.isfinite(value)


def read_sample(root, case, manifest):
    directory = root / (case + '-metrics')
    sample = r1.read(directory / 'sampling.json')
    require(sample['status'] == 'SAMPLING_COMPLETE' and sample['case'] == case and not sample['errors'],
            case + ': incomplete external observation')
    for field in ('source', 'image_id', 'run_id', 'container_id', 'model_sha256', 'protocol_sha256'):
        require(sample[field] == manifest[field], case + ': sampler mismatch in ' + field)
    require(sample['trace_enabled'] is (case == 'prepare-normal'), case + ': sampler mode mismatch')
    require(re.fullmatch(r'[0-9a-f]{8}(?:-[0-9a-f]{4}){3}-[0-9a-f]{12}', sample['boot_id']),
            case + ': invalid host boot ID')
    start = manifest['deadline_plan']['planned_completion_monotonic_s'] - 120
    end = start + WINDOW
    require(sample['planned_start_monotonic_s'] == start and sample['planned_end_monotonic_s'] == end
            and start <= sample['started_monotonic_s'] <= start + .1
            and end - .1 <= sample['last_sample_monotonic_s'] < end <= sample['finished_monotonic_s'],
            case + ': paired window missing or shifted')
    require(sample['window_edges_covered'] is True and not sample['sequence_gaps'] and
            sample['heartbeat_sequence_complete_in_observed_window'] is True, case + ': incomplete heartbeat')
    events = sample['events']
    require(len(events) >= 2 and start <= events[0]['sample_begin_monotonic_s'] <= start + .1
            and end - .1 <= events[-1]['sample_end_monotonic_s'] <= sample['finished_monotonic_s'],
            case + ': missing heartbeat edges')
    gaps = []
    for event in events:
        require(type(event['seq']) is int and event['seq'] > 0 and
                finite(event['producer_monotonic_s']) and
                0 <= event['producer_monotonic_s'] <= event['sample_end_monotonic_s']
                and start <= event['sample_begin_monotonic_s'] <= event['sample_end_monotonic_s'],
                case + ': invalid heartbeat record')
    for left, right in zip(events, events[1:]):
        gap = right['producer_monotonic_s'] - left['producer_monotonic_s']
        require(right['seq'] == left['seq'] + 1 and gap > 0 and
                left['sample_end_monotonic_s'] <= right['sample_begin_monotonic_s'],
                case + ': heartbeat gap or regression')
        gaps.append(gap)
    require(max(gaps) == sample['max_heartbeat_gap_s'], case + ': heartbeat summary mismatch')
    roles = {'gzserver', 'commissioning_adapter'}
    pids, starts = sample['processes'], sample['process_start_ticks']
    require(set(pids) == set(starts) == roles and len(set(pids.values())) == len(roles)
            and all(type(number) is int and number > 0 for number in (*pids.values(), *starts.values()))
            and type(sample['adapter_namespace_pid']) is int and sample['adapter_namespace_pid'] > 1,
            case + ': missing or ambiguous process identities')
    require(type(sample['peak_summed_rss_bytes']) is int and sample['peak_summed_rss_bytes'] > 0,
            case + ': process RSS unavailable')
    with (directory / 'docker-stats.jsonl').open() as stream:
        rows = [json.loads(line) for line in stream]
    require(all(row['container_id'] == manifest['container_id'] and finite(row['cpu_percent'])
                and row['cpu_percent'] >= 0 for row in rows) and cpu_coverage(rows, start, end)
            and len(rows) == sample['cpu_sample_count'], case + ': incomplete CPU window')
    require(sample['docker_stats_exit'] in (0, -15) and (directory / 'docker-stats.stderr').stat().st_size == 0
            and sum(row['cpu_percent'] for row in rows) / len(rows) == sample['cpu_mean_percent'],
            case + ': CPU summary mismatch')
    return sample


def check_trace_window(summary, manifest, sample, plant_stop_s):
    header = summary['header']
    end_ns = summary.get('planned_capture_end_monotonic_ns')
    cutoff = manifest['deadline_plan']['planned_completion_monotonic_s'] - NORMAL_TRACE_CLOSE_LEAD_S
    require(summary['status'] == 'TRACE_COMPLETE' and summary['clean_close'] is True
            and summary['records_dropped_reported'] == 0 and summary['total_loss_known'] is True
            and summary['first_fault_absence_proven_in_capture'] is True, 'Normal trace incomplete or faulted')
    require(header['host_boot_id'] == sample['boot_id'] and header['process_id'] == sample['adapter_namespace_pid']
            and type(end_ns) is int and
            0 <= header['capture_started_monotonic_ns'] <= round(sample['planned_start_monotonic_s'] * 1e9)
            and round(sample['planned_end_monotonic_s'] * 1e9) <= end_ns
            and round(cutoff * 1e9) <= end_ns <= round(plant_stop_s * 1e9),
            'Normal trace does not cover the paired window through its planned end')
    for topic in ('/clock', '/odom', '/joint_states'):
        require(summary['callback_cadence'].get(topic, {}).get('processing_monotonic', {}).get('samples', 0) > 0,
                'Missing callback observations: ' + topic)
    require(summary['callback_duration_ns']['count'] > 0, 'No completed callback duration')


def compare_metrics(off, on, callback):
    # Compare the reported decimal gaps without rounding a value down to the limit.
    gap_delta_ns = (Decimal(str(on['max_heartbeat_gap_s'])) -
                    Decimal(str(off['max_heartbeat_gap_s']))) * 10**9
    metrics = [
        ('mean_cpu_delta_percentage_points', on['cpu_mean_percent'] - off['cpu_mean_percent'], 5),
        ('peak_summed_rss_delta_bytes', on['peak_summed_rss_bytes'] - off['peak_summed_rss_bytes'], 32 * 2**20),
        ('max_heartbeat_gap_delta_ns', float(gap_delta_ns), 10_000_000),
        ('callback_p99_ns', callback['p99'], 1_000_000),
        ('callback_max_ns', callback['max'], 10_000_000)]
    require(all(finite(value) for _, value, _ in metrics)
            and 0 <= callback['p99'] <= callback['max'], 'Invalid metric')
    return [{'name': name, 'value': value, 'limit': limit, 'passed': value <= limit}
            for name, value, limit in metrics]


def decode_cases(root, directory):
    # Decode each source once. Keep forensic results even when a different case
    # fails or the paired sampler is inconclusive.
    directory.mkdir(mode=0o700)
    summaries, errors = {}, []
    for case in ('prepare-normal', 'prepare-adapter', 'prepare-session'):
        try:
            session = root / case
            run = r1.read(session / 'manifest.json')['run_id']
            binary = session / 'adapter/temporal_trace.bin'
            with decoder.output_file(directory / (case + '.jsonl'), binary) as records:
                def emit(item):
                    records.write(json.dumps(item, allow_nan=False, separators=(',', ':')) + '\n')
                summary = decoder.analyze(binary, expected_run_id=run, emit=emit)
            with decoder.output_file(directory / (case + '.json'), binary) as stream:
                json.dump(summary, stream, indent=2, allow_nan=False)
                stream.write('\n')
            summaries[case] = summary
        except (OSError, ValueError, TypeError, KeyError) as error:
            errors.append(f'{case}: {error}')
    require(not errors, 'Archive decoding failed: ' + ' | '.join(errors))
    return summaries


def check(root, analysis_dir):
    summaries = decode_cases(root, analysis_dir)
    safety = r1.check(root, include_baseline=True)
    require(safety['status'] == 'R1_READ_ONLY_VALIDATED',
            'Read-only evidence failed: ' + ', '.join(c['name'] for c in safety['checks'] if not c['passed']))
    runs, containers, samples, traces = {}, set(), {}, {}
    for case in ('baseline-normal', 'prepare-normal', 'prepare-adapter', 'prepare-session'):
        manifest = r1.read(root / case / 'manifest.json')
        enabled = case != 'baseline-normal'
        run, cid = manifest['run_id'], manifest['container_id']
        require(manifest['duration_wall_s'] == 180 and manifest['gui_mode'] == 'desktop'
                and manifest.get('temporal_trace_enabled', False) is enabled, case + ': wrong protocol')
        require(re.fullmatch('[a-f0-9]{32}', run) and run not in runs.values() and cid not in containers,
                case + ': invalid or reused identity')
        runs[case] = run
        containers.add(cid)
        if case.endswith('-normal'):
            samples[case] = read_sample(root, case, manifest)
        binary = root / case / 'adapter/temporal_trace.bin'
        if not enabled:
            require(not binary.exists(), 'Trace unexpectedly present in the baseline')
            continue
        summary = summaries[case]
        hdr = summary['header']
        require(hdr['source_commit'] == manifest['source']['commit']
                and 'sha256:' + hdr['image_id'] == manifest['image_id'],
                case + ': trace source or image mismatch')
        require(summary['status'] in ('TRACE_COMPLETE', 'TRACE_INCOMPLETE') and summary['normal_records_decoded'] > 0,
                case + ': corrupt or empty trace')
        if case != 'prepare-normal' and summary['status'] == 'TRACE_INCOMPLETE':
            # Abrupt termination may remove a suffix or interrupt an open callback.
            # A known hole inside the retained prefix has a different meaning.
            expected = {'CLEAN_CLOSE_NOT_DEMONSTRATED_TOTAL_LOSS_UNKNOWN',
                        'TRUNCATED_FINAL_RECORD_EXCLUDED', 'UNPAIRED_CALLBACK_BOUNDARIES'}
            reasons = {issue['reason'] for issue in summary['issues']}
            require(reasons <= expected and summary['footer'] is None
                    and summary['observed_missing_sequence_positions_through_last_retained'] == 0
                    and summary['callback_boundaries']['unmatched_ends'] == 0,
                    case + ': diagnostic loss extends beyond a truncated suffix')
        traces[case] = {'status': summary['status'], 'issues': summary['issues'], 'sha256': summary['input']['sha256']}
        if case == 'prepare-normal':
            plant_stop = r1.read(root / case / 'session_summary.json')['completion_timing']['plant_stop_requested_monotonic_s']
            check_trace_window(summary, manifest, samples[case], plant_stop)
            callback = summary['callback_duration_ns']
            traces[case]['capture_end_monotonic_ns'] = summary['planned_capture_end_monotonic_ns']
    off, on = samples['baseline-normal'], samples['prepare-normal']
    require(off['boot_id'] == on['boot_id'], 'Different host boot between paired observations')
    off_complete = r1.read(root / 'baseline-normal/commissioning_report.json')['normal_completion_confirmed_monotonic_s']
    on_start = r1.read(root / 'prepare-normal/manifest.json')['deadline_plan']['started_monotonic_s']
    require(off_complete <= on_start, 'OFF and ON sessions overlap or are out of order')
    metrics = compare_metrics(off, on, callback)
    return {'status': 'SCREENING_PASSED' if all(m['passed'] for m in metrics) else 'SCREENING_FAILED',
            'scope': 'PAIRED_SIMULATOR_READ_ONLY_OBSERVATION', 'movement_authorized': False,
            'source': safety['source'], 'image_id': safety['image_id'], 'runs': runs, 'metrics': metrics,
            'traces': traces}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, required=True)
    parser.add_argument('--analysis-dir', type=Path, required=True, help='New directory for decoded summaries and records')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args(argv)
    if args.output.exists():
        parser.error('Screening output already exists')
    try:
        result = check(args.root, args.analysis_dir)
    except (OSError, ValueError, TypeError, KeyError, RuntimeError, IndexError) as error:
        result = {'status': 'SCREENING_INCONCLUSIVE', 'error': str(error), 'movement_authorized': False}
    with args.output.open('x') as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
        stream.write('\n')
    print(result['status'], args.output)
    return 0 if result['status'] == 'SCREENING_PASSED' else 2


if __name__ == '__main__':
    raise SystemExit(main())
