"""Offline checks for the paired read-only sampler; no Docker or ROS."""
import contextlib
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

    def test_paired_window_records_one_row_per_docker_display_refresh(self):
        cid, clock = 'a' * 64, Mock()
        clock.now = 50.0
        def monotonic():
            clock.now += .00005
            return clock.now
        clock.monotonic = monotonic
        def sleep(seconds):
            clock.now += seconds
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
                    'model_sha256': cid, 'protocol_sha256': cid, 'deadline_plan': {'planned_completion_monotonic_s': 175.0}}
        def heartbeat(_path, _limit):
            seq = int(clock.now / .05)
            return {'run_id': manifest['run_id'], 'seq': seq, 'monotonic_s': seq * .05}
        info = {'Id': cid, 'Image': manifest['image_id'], 'State': {'Running': True},
                'HostConfig': {'NetworkMode': 'none'}, 'Config': {'Labels': {
                    'project': 'nav2-phase-a', 'nav2.phase_a.run_id': manifest['run_id'],
                    'nav2.phase_a.role': 'commissioning'}}}
        with tempfile.TemporaryDirectory() as name, contextlib.ExitStack() as mocks:
            root = Path(name)
            (root / 'baseline-normal').mkdir()
            (root / 'baseline-normal/container.id').write_text(cid)
            worker = Mock()
            worker.stdout = mocks.enter_context(open(os.devnull, 'rb'))
            worker.wait.return_value = -15
            worker.poll.return_value = None
            mocks.enter_context(patch.object(sampler, 'time', clock))
            mocks.enter_context(patch.object(sampler, 'ready_manifest', return_value=(manifest, {'adapter_pid': 81})))
            mocks.enter_context(patch.object(sampler.subprocess, 'check_output', side_effect=[json.dumps(info), 'top', 'top', 'top']))
            mocks.enter_context(patch.object(sampler.subprocess, 'Popen', return_value=worker))
            mocks.enter_context(patch.object(sampler, 'select_processes', return_value={'gzserver': 51, 'commissioning_adapter': 53}))
            mocks.enter_context(patch.object(sampler, 'process_stat', return_value=(1, 4096)))
            mocks.enter_context(patch.object(sampler.os, 'read', read_cpu))
            mocks.enter_context(patch.object(sampler, 'read_json', heartbeat))
            report = {}
            sampler.measure(root, 'baseline-normal', root, report)
            rows = [json.loads(line) for line in (root / 'docker-stats.jsonl').read_text().splitlines()]
            self.assertEqual(len(rows), 100)
            self.assertTrue(sampler.cpu_coverage(rows, 55, 155))
            self.assertEqual(report['cpu_mean_percent'], 163.5)
            self.assertEqual(report['peak_summed_rss_bytes'], 8192)
            self.assertEqual(report['adapter_namespace_pid'], 81)
            self.assertTrue(report['heartbeat_sequence_complete_in_observed_window'])
            worker.terminate.assert_called_once_with()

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
