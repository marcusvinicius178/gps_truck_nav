"""Offline checks for the paired read-only sampler; no Docker or ROS."""
import contextlib
import hashlib
import io
import os
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools/auto_tuning'))
import sample_temporal_overhead as sampler


class TemporalOverheadSamplerTests(unittest.TestCase):
    def test_container_top_and_guard_namespace_bind_adapter_without_root_exe(self):
        with tempfile.TemporaryDirectory() as name:
            root = Path(name)
            top = 'PID COMMAND\n12 gzserver\n70 commissioning_a\n72 commissioning_a'
            for pid, ns in ((70, 2), (72, 6)):
                (root / str(pid)).mkdir()
                (root / str(pid) / 'status').write_text(f'NSpid:\t{pid}\t{ns}\n')
            self.assertEqual(sampler.select_processes(top, 6, root), {'gzserver': 12, 'commissioning_adapter': 72})
            with self.assertRaises(ValueError):
                sampler.select_processes(top + '\n13 gzserver', 6, root)
            with self.assertRaises(ValueError):
                sampler.select_processes(top, 7, root)

    def test_cpu_rows_require_exact_container_and_finite_percent(self):
        cid = 'a' * 64
        self.assertEqual(sampler.cpu_percent(b'\x1b[2J\x1b[H' + cid.encode() + b' 163.5%', cid), 163.5)
        for row in ('b' * 64 + ' 0%', cid + ' --', cid + ' NaN%', 'error'):
            with self.subTest(row=row), self.assertRaises(ValueError):
                sampler.cpu_percent(row.encode(), cid)

    def test_only_complete_cpu_window_is_eligible(self):
        def check(stamps):
            return sampler.cpu_coverage([{'monotonic_s': value} for value in stamps], 100, 200)
        self.assertTrue(check(range(101, 200, 2)))
        for stamps in ([], range(104, 200), range(100, 190), [100, 110], [101, 101], range(100, 201)):
            with self.subTest(stamps=stamps):
                self.assertFalse(check(stamps))

    def test_proc_stat_uses_start_ticks_and_converts_resident_pages_to_bytes(self):
        with tempfile.TemporaryDirectory() as directory:
            proc = Path(directory)
            process = proc / '71'
            process.mkdir()
            # Linux /proc/PID/stat fields 22--24: starttime, vsize, RSS in pages.
            (process / 'stat').write_text('71 (can contain ) and spaces) R ' + '0 ' * 18 + '9001 80000000 17\n')
            with patch.object(sampler.os, 'sysconf', return_value=4096):
                self.assertEqual(sampler.process_stat(71, proc), (9001, 17 * 4096))

    def sample(self, stat=None, top_snapshots=None, *, case='baseline-normal',
               heartbeat_delay=0, stat_delays=None):
        """Run the real CLI, measure loop and file writers against scripted external observations."""
        cid, clock = 'a' * 64, Mock()
        clock.now = 50.0

        def monotonic():
            clock.now += .00005
            return clock.now

        def sleep(seconds):
            clock.now += seconds

        clock.monotonic = monotonic
        clock.sleep = sleep
        last_cpu = -1

        def read_cpu(_fd, _size):
            nonlocal last_cpu
            current = int(clock.now)
            if current == last_cpu:
                raise BlockingIOError()
            last_cpu = current
            line = cid.encode() + b' 163.50%'
            return b'\x1b[J\x1b[H' + line + b'\n\x1b[H' + line + b'\x1b[K\n\x1b[K\n'

        manifest = {'container_id': cid, 'run_id': 'f' * 32, 'image_id': 'sha256:' + cid, 'source': {},
                    'model_sha256': cid, 'protocol_sha256': cid, 'temporal_trace_enabled': case == 'prepare-normal',
                    'deadline_plan': {'planned_completion_monotonic_s': 175.0}}

        def heartbeat(_path, _limit):
            seq = int(clock.now / .05)
            clock.now += heartbeat_delay
            return {'run_id': manifest['run_id'], 'seq': seq, 'monotonic_s': seq * .05}

        pids = {'gzserver': 51, 'commissioning_adapter': 53}
        reads = dict.fromkeys(pids.values(), 0)
        read_times = {}

        def process_stat(pid):
            index = reads[pid]
            reads[pid] += 1
            if 0 < index <= 6:
                read_times[pid, index] = clock.now
            if stat_delays:
                clock.now += stat_delays.get((pid, index), 0)
            return (pid * 100, 4096) if stat is None else stat(pid, index)

        info = {'Id': cid, 'Image': manifest['image_id'], 'State': {'Running': True},
                'HostConfig': {'NetworkMode': 'none'}, 'Config': {'Labels': {
                    'project': 'nav2-phase-a', 'nav2.phase_a.run_id': manifest['run_id'],
                    'nav2.phase_a.role': 'commissioning'}}}
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        root = Path(temp.name)
        (root / case).mkdir()
        (root / case / 'container.id').write_text(cid)
        with contextlib.ExitStack() as mocks:
            worker = Mock()
            worker.stdout = mocks.enter_context(open(os.devnull, 'rb'))
            worker.wait.return_value = -15
            worker.poll.return_value = None
            mocks.enter_context(patch.object(sampler, 'time', clock))
            mocks.enter_context(patch.object(sampler, 'ready_manifest', return_value=(manifest, {'adapter_pid': 81})))
            mocks.enter_context(patch.object(sampler.subprocess, 'check_output',
                                            side_effect=[json.dumps(info), 'top', 'top', 'top']))
            spawn = mocks.enter_context(patch.object(sampler.subprocess, 'Popen', return_value=worker))
            mocks.enter_context(patch.object(sampler, 'select_processes',
                                            side_effect=top_snapshots or (pids, pids, pids)))
            mocks.enter_context(patch.object(sampler, 'process_stat', process_stat))
            mocks.enter_context(patch.object(sampler.os, 'read', read_cpu))
            mocks.enter_context(patch.object(sampler, 'read_json', heartbeat))
            mocks.enter_context(contextlib.redirect_stdout(io.StringIO()))
            status = sampler.main(['--root', str(root), '--case', case])
        metrics = root / (case + '-metrics')
        report = json.loads((metrics / 'sampling.json').read_text())
        if spawn.called:
            worker.terminate.assert_called_once_with()
        return status, metrics, report, read_times

    def test_paired_window_records_one_row_per_docker_display_refresh(self):
        status, metrics, report, _ = self.sample()
        self.assertEqual(status, 0, report['errors'])
        rows = [json.loads(line) for line in (metrics / 'docker-stats.jsonl').read_text().splitlines()]
        self.assertEqual(len(rows), 100)
        self.assertTrue(sampler.cpu_coverage(rows, 55, 155))
        self.assertEqual(report['cpu_mean_percent'], 163.5)
        self.assertEqual(report['peak_summed_rss_bytes'], 8192)
        self.assertEqual(report['adapter_namespace_pid'], 81)
        self.assertTrue(report['heartbeat_sequence_complete_in_observed_window'])

    def test_rss_series_independent_peaks_and_simultaneous_legacy_peak(self):
        # Independent maxima occur on the first and second rows. The third has the
        # highest simultaneous sum. Every maximum is reached again on a later row.
        pages = {51: [8, 4, 7, 8, 2, 7], 53: [3, 10, 9, 1, 10, 9]}

        def stat(pid, index):
            if index == 0:
                return pid * 100, 99 * 4096  # The discovery reading is outside the window.
            value = pages[pid][index - 1] if index <= 6 else 1
            return pid * 100, value * 4096

        for case in ('baseline-normal', 'prepare-normal'):
            with self.subTest(case=case):
                status, metrics, report, times = self.sample(stat, case=case)
                self.assertEqual(status, 0, report['errors'])
                self.assertEqual(report['status'], 'SAMPLING_COMPLETE')
                self.assertEqual(report['rss_series_file'], 'process-rss.jsonl')
                series = (metrics / report['rss_series_file']).read_bytes()
                self.assertEqual(hashlib.sha256(series).hexdigest(), report['rss_series_sha256'])
                rows = [json.loads(line) for line in series.splitlines()]
                self.assertEqual(report['sample_count'], 10_000)
                self.assertEqual(len(rows), report['sample_count'])
                self.assertEqual(report['processes'], {'gzserver': 51, 'commissioning_adapter': 53})
                self.assertEqual(report['process_start_ticks'], {'gzserver': 5100, 'commissioning_adapter': 5300})
                previous_end = report['planned_start_monotonic_s']
                for row in rows:
                    tick = row['tick_monotonic_s']
                    begin, end = row['sample_begin_monotonic_s'], row['sample_end_monotonic_s']
                    self.assertLessEqual(previous_end, tick)
                    self.assertLessEqual(tick, begin)
                    self.assertLessEqual(begin, end)
                    self.assertLess(tick, report['planned_end_monotonic_s'])
                    self.assertEqual(set(row['rss_bytes']), set(report['processes']))
                    previous_end = end
                for role, pid in report['processes'].items():
                    for index, expected in enumerate(pages[pid], start=1):
                        row = rows[index - 1]
                        self.assertEqual(row['rss_bytes'][role], 4096 * expected)
                        self.assertLessEqual(row['sample_begin_monotonic_s'], times[pid, index])
                        self.assertLessEqual(times[pid, index], row['sample_end_monotonic_s'])
                for role, index in (('gzserver', 0), ('commissioning_adapter', 1)):
                    row = rows[index]
                    self.assertEqual(report['rss_peaks_by_process'][role], {
                        'rss_bytes': row['rss_bytes'][role], 'sample_begin_monotonic_s': row['sample_begin_monotonic_s'],
                        'sample_end_monotonic_s': row['sample_end_monotonic_s'],
                        'tick_monotonic_s': row['tick_monotonic_s']})
                self.assertEqual(report['summed_rss_peak_sample'], rows[2])
                self.assertEqual(report['peak_summed_rss_bytes'], (7 + 9) * 4096)
                self.assertEqual(max(sum(row['rss_bytes'].values()) for row in rows), report['peak_summed_rss_bytes'])

    def test_real_rss_interval_excludes_heartbeat_and_may_finish_after_the_final_tick_window(self):
        def stat(pid, index):
            # The last eligible tick is also the only peak; the final identity check
            # reads a different value and is outside the historical RSS samples.
            pages = 3 if index == 10_000 else 1
            return pid * 100, pages * 4096

        status, metrics, report, times = self.sample(
            stat, heartbeat_delay=.004, stat_delays={(53, 10_000): .020})
        self.assertEqual(status, 0, report['errors'])
        rows = [json.loads(line) for line in (metrics / report['rss_series_file']).read_text().splitlines()]
        self.assertEqual(len(rows), 10_000)
        first, last = rows[0], rows[-1]
        self.assertGreaterEqual(first['sample_begin_monotonic_s'], first['tick_monotonic_s'] + .004)
        self.assertLessEqual(first['sample_begin_monotonic_s'], times[51, 1])
        self.assertGreaterEqual(first['sample_end_monotonic_s'], times[53, 1])
        self.assertLess(first['sample_end_monotonic_s'] - first['sample_begin_monotonic_s'], .001)
        end = report['planned_end_monotonic_s']
        self.assertLess(last['tick_monotonic_s'], end)
        self.assertLess(last['sample_begin_monotonic_s'], end)
        self.assertGreater(last['sample_end_monotonic_s'], end)
        self.assertEqual(report['summed_rss_peak_sample'], last)
        self.assertEqual(report['peak_summed_rss_bytes'], 6 * 4096)

    def test_reused_pid_and_zero_or_missing_rss_do_not_commit_a_partial_pair(self):
        for failed_pid in (51, 53):
            for failure in ('new_start', 'rss_zero', 'missing'):
                with self.subTest(pid=failed_pid, failure=failure):
                    def stat(pid, index):
                        if pid == failed_pid and index == 2:  # Fail during the second in-window pair.
                            if failure == 'missing':
                                raise FileNotFoundError(f'/proc/{pid}/stat')
                            if failure == 'rss_zero':
                                return pid * 100, 0
                            return pid * 100 + 1, 4096
                        return pid * 100, 4096

                    status, metrics, report, _ = self.sample(stat)
                    self.assertEqual((status, report['status']), (2, 'SAMPLING_INCONCLUSIVE'))
                    self.assertTrue(report['errors'])
                    self.assertEqual(report['sample_count'], 1)
                    self.assertIsNone(report['peak_summed_rss_bytes'])
                    self.assertNotIn('summed_rss_peak_sample', report)
                    self.assertNotIn('rss_peaks_by_process', report)
                    rows = (metrics / report['rss_series_file']).read_text().splitlines()
                    self.assertEqual(len(rows), 1)
                    self.assertEqual(json.loads(rows[0])['rss_bytes'], {'gzserver': 4096, 'commissioning_adapter': 4096})

    def test_process_replacement_at_discovery_or_final_identity_check_is_inconclusive(self):
        pids = {'gzserver': 51, 'commissioning_adapter': 53}
        changed = {**pids, 'commissioning_adapter': 92}
        for snapshots, phase in (((pids, changed), 'discovery'), ((pids, pids, changed), 'sampling')):
            with self.subTest(phase=phase):
                status, _, report, _ = self.sample(top_snapshots=snapshots)
                self.assertEqual((status, report['status']), (2, 'SAMPLING_INCONCLUSIVE'))
                self.assertIn('Process identity changed during ' + phase, report['errors'][0])

    def test_stopped_session_records_inconclusive_and_rejects_reuse(self):
        with tempfile.TemporaryDirectory() as name, contextlib.redirect_stdout(io.StringIO()):
            root = Path(name)
            (root / 'baseline-normal').mkdir()
            (root / 'baseline-normal/commissioning_report.json').write_text('{}')
            args = ['--root', name, '--case', 'baseline-normal']
            with patch.object(sampler.subprocess, 'check_output') as docker:
                self.assertEqual(sampler.main(args), 2)
                with self.assertRaises(FileExistsError):
                    sampler.main(args)
                docker.assert_not_called()
            record = json.loads((root / 'baseline-normal-metrics/sampling.json').read_text())
            self.assertEqual(record['status'], 'SAMPLING_INCONCLUSIVE')

    def test_incompatible_mode_stops_before_docker(self):
        with tempfile.TemporaryDirectory() as name:
            session = Path(name)
            (session / 'manifest.json').write_text('{"mode":"execute"}')
            with self.assertRaisesRegex(ValueError, 'Incompatible session'):
                sampler.ready_manifest(session, 'prepare-normal')


if __name__ == '__main__':
    unittest.main()
