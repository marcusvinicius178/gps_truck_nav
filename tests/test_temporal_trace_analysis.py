"""Synthetic binary trace archives only: no ROS, Gazebo, authorization or motion."""

import contextlib
import hashlib
import io
import json
import os
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import unittest
import zlib

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools/auto_tuning'))
import analyze_temporal_trace as analysis


RUN = 'a' * 32


def write_number(data, at, fmt, value):
    struct.pack_into('<' + fmt, data, at, value)


def finish_record(data):
    write_number(data, 760, 'I', zlib.crc32(data[:760]))
    write_number(data, 764, 'I', 0xC04D17ED)
    return bytes(data)


def make_header():
    data = bytearray(512)
    data[:8] = b'N2TRACE1'
    for offset, value in ((8, 1), (12, 512), (16, 768), (20, 8192), (220, 1), (224, 1)):
        write_number(data, offset, 'I', value)
    write_number(data, 24, 'Q', 256 * 1024 * 1024)
    write_number(data, 32, 'q', 100)
    write_number(data, 40, 'Q', 4242)
    data[48:80] = RUN.encode()
    write_number(data, 296, 'Q', 1_000_000)
    write_number(data, 504, 'I', zlib.crc32(data[:504]))
    write_number(data, 508, 'I', 0x48445231)
    return bytes(data)


def make_record(seq=1, kind=3, phase=0, mono=None, flags=0, **fields):
    data = bytearray(768)
    data[:8] = b'N2TRREC1'
    for offset, value in ((8, 1), (12, kind), (128, phase), (132, 1), (136, 1), (140, flags)):
        write_number(data, offset, 'I', value)
    write_number(data, 16, 'Q', seq)
    write_number(data, 48, 'q', 100 + seq * 10 if mono is None else mono)
    offsets = {'cycle': (24, 'Q'), 'callback': (32, 'Q'), 'topic_seq': (40, 'Q'),
               'begin': (56, 'q'), 'end': (64, 'q'), 'guard_time': (72, 'q'),
               'source_time': (80, 'q'), 'received_time': (88, 'q'),
               'pub_seq': (96, 'Q'), 'recv_seq': (104, 'Q'), 'sec': (112, 'i'),
               'nsec': (116, 'I'), 'origin': (120, 'I'), 'topic': (124, 'I'),
               'before': (132, 'I'), 'after': (136, 'I'), 'metadata': (144, 'I'),
               'domain': (148, 'I'), 'episode': (296, 'Q'), 'attempted': (304, 'Q'),
               'dropped': (312, 'Q'), 'committed': (320, 'Q'), 'first': (328, 'Q'),
               'last': (336, 'Q'), 'writer_error': (344, 'I'), 'status': (348, 'I'),
               'gid_size': (356, 'I'), 'recoveries': (488, 'Q')}
    for name, value in fields.items():
        if name == 'reason':
            encoded = value if isinstance(value, bytes) else value.encode()
            data[360:360 + len(encoded)] = encoded
            write_number(data, 352, 'I', len(encoded))
        elif name == 'gid':
            data[152:152 + len(value)] = value
        elif name == 'snapshots':
            for index, values in enumerate(value):
                struct.pack_into('<qqqQII', data, 176 + index * 40, *values, 0)
        else:
            write_number(data, *offsets[name], value)
    return finish_record(data)


def make_footer(attempted, committed, dropped=0, first=1, last=None, status=8, writer_error=0):
    return make_record(0, kind=11, attempted=attempted, committed=committed, dropped=dropped,
                       first=first, last=attempted if last is None else last,
                       status=status, writer_error=writer_error)


class TemporalTraceAnalysisTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name)
        self.archive = self.root / 'preserved'
        self.archive.mkdir()
        self.path = self.archive / 'temporal_trace.bin'

    def trace(self, records=(), fault=None, footer=None, extra=b'', head=None):
        self.path.write_bytes((head or make_header()) + (fault or bytes(768)) + b''.join(records)
                              + (footer or b'') + extra)
        return self.path

    def report(self):
        return analysis.analyze(self.path, RUN)

    def test_complete_trace_preserves_identity_hash_and_gates(self):
        self.trace([make_record()], footer=make_footer(1, 1))
        before = self.path.read_bytes()
        report = self.report()
        self.assertEqual(report['status'], 'TRACE_COMPLETE')
        self.assertEqual(report['header']['run_id'], RUN)
        self.assertEqual(report['input']['sha256'], hashlib.sha256(before).hexdigest())
        self.assertEqual(self.path.read_bytes(), before)
        self.assertTrue(report['clean_close'])
        self.assertEqual(report['records_dropped_reported'], 0)
        self.assertFalse(report['motion_authorized'])
        self.assertFalse(report['dynamic_validation_complete'])
        self.assertEqual(report['gate0'], 'NOT_YET_VERIFIED')
        self.assertEqual(report['gate1'], 'NOT_YET_VERIFIED')

    def test_abrupt_end_has_unknown_total_loss_even_without_visible_gap(self):
        self.trace([make_record()])
        report = self.report()
        self.assertEqual(report['status'], 'TRACE_INCOMPLETE')
        self.assertIsNone(report['clean_close'])
        self.assertIsNone(report['records_dropped_reported'])
        self.assertFalse(report['total_loss_known'])
        self.assertFalse(report['first_fault_absence_proven_in_capture'])
        self.assertEqual(report['observed_missing_sequence_positions_through_last_retained'], 0)

    def test_truncated_final_record_excluded_without_resynchronizing(self):
        self.trace([make_record()], extra=make_record(2)[:400])
        report = self.report()
        self.assertEqual(report['normal_records_decoded'], 1)
        self.assertEqual(report['status'], 'TRACE_INCOMPLETE')
        self.assertIn('TRUNCATED_FINAL_RECORD_EXCLUDED', [x['reason'] for x in report['issues']])

    def test_corrupt_checksum_stops_at_valid_prefix_and_cannot_use_later_footer(self):
        broken = bytearray(make_record(2))
        broken[112] ^= 1
        self.trace([make_record(), bytes(broken), make_record(3)], footer=make_footer(3, 3))
        report = self.report()
        self.assertEqual(report['status'], 'TRACE_CORRUPT')
        self.assertEqual(report['normal_records_decoded'], 1)
        self.assertIsNone(report['footer'])
        self.assertIsNone(report['records_dropped_reported'])

    def test_out_of_order_global_sequence_is_not_sorted_into_success(self):
        self.trace([make_record(2), make_record(1, mono=130)], footer=make_footer(2, 2))
        report = self.report()
        self.assertEqual(report['status'], 'TRACE_CORRUPT')
        self.assertEqual(report['normal_records_decoded'], 1)

    def test_duplicate_global_sequence_is_rejected(self):
        self.trace([make_record(), make_record(1, mono=120)])
        self.assertEqual(self.report()['status'], 'TRACE_CORRUPT')

    def test_monotonic_regression_is_reported_without_comparing_rmw_domains(self):
        self.trace([make_record(mono=1000), make_record(2, mono=999)])
        self.assertEqual(self.report()['status'], 'TRACE_CORRUPT')

    def test_overflow_and_reported_gap_remain_incomplete_with_clean_footer(self):
        self.trace([make_record(1), make_record(3)], footer=make_footer(4, 2, dropped=2, last=3, status=9))
        report = self.report()
        self.assertEqual(report['status'], 'TRACE_INCOMPLETE')
        self.assertTrue(report['clean_close'])
        self.assertTrue(report['total_loss_known'])
        self.assertEqual(report['records_dropped_reported'], 2)
        self.assertEqual(report['observed_missing_sequence_positions_through_last_retained'], 1)

    def test_file_cap_and_writer_error_do_not_become_complete(self):
        self.trace([make_record()], footer=make_footer(3, 1, dropped=2, last=1, status=14, writer_error=2))
        report = self.report()
        self.assertEqual(report['status'], 'TRACE_INCOMPLETE')
        self.assertEqual(report['footer']['writer_error'], 2)
        self.assertIn('FILE_CAP', report['footer']['status_flags'])

    def test_footer_without_clean_close_does_not_establish_total_losses(self):
        self.trace([make_record()], footer=make_footer(1, 1, status=0))
        report = self.report()
        self.assertEqual(report['status'], 'TRACE_INCOMPLETE')
        self.assertFalse(report['clean_close'])
        self.assertFalse(report['total_loss_known'])

    def test_first_fault_reserved_position_is_not_event_order(self):
        fault = make_record(2, kind=9, phase=3, flags=2048 | 4096, begin=110, end=120,
                            after=4, reason='SENSOR_STAMP_OUTSIDE_CLOCK_WINDOW', origin=3)
        self.trace([make_record(1), make_record(3)], fault=fault,
                   footer=make_footer(3, 2, status=8 | 16 | 32))
        report = self.report()
        self.assertEqual(report['status'], 'TRACE_COMPLETE')
        self.assertEqual(report['observed_missing_sequence_positions_through_last_retained'], 0)
        self.assertEqual(report['first_fault_observed']['seq'], 2)
        self.assertEqual(report['first_fault_observed']['call_begin_monotonic_ns'], 110)
        self.assertIn('NOT_EXACT_INTERNAL_LATCH', report['first_fault_observed']['observation_scope'])

    def test_reserved_fault_survives_corrupt_stream_as_independent_valid_record(self):
        fault = make_record(2, kind=9, phase=3, flags=2048 | 4096, begin=110, end=120, after=4)
        self.trace([make_record()], fault=fault, extra=b'corrupt')
        report = self.report()
        self.assertEqual(report['status'], 'TRACE_INCOMPLETE')
        self.assertEqual(report['first_fault_observed']['seq'], 2)
        self.assertFalse(report['total_loss_known'])

    def test_partial_reserved_fault_never_becomes_zero_fault(self):
        fault = bytearray(make_record(1, kind=9))
        fault[50] ^= 1
        self.trace(fault=bytes(fault))
        report = self.report()
        self.assertEqual(report['status'], 'TRACE_CORRUPT')
        self.assertIsNone(report['first_fault_observed'])
        self.assertFalse(report['first_fault_absence_proven_in_capture'])

    def test_false_footer_first_fault_and_accounting_claims_are_corrupt(self):
        for footer in (make_footer(1, 2), make_footer(2, 1), make_footer(1, 1, first=2),
                       make_footer(2, 1, status=8 | 16 | 32)):
            with self.subTest(footer=footer[-8:].hex()):
                self.trace([make_record()], footer=footer)
                self.assertEqual(self.report()['status'], 'TRACE_CORRUPT')

    def test_clean_footer_cannot_prove_absence_when_stream_observed_fault(self):
        self.trace([make_record(kind=2, phase=2, flags=6144, begin=100, end=110, after=4)],
                   footer=make_footer(1, 1))
        report = self.report()
        self.assertEqual(report['status'], 'TRACE_CORRUPT')
        self.assertFalse(report['first_fault_absence_proven_in_capture'])
        self.assertIn('FOOTER_OMITS_OBSERVED_FAULT', [x['reason'] for x in report['issues']])

    def test_reserved_slot_cannot_contradict_observed_guard_call_reason(self):
        common = dict(phase=2, mono=120, flags=6144, begin=110, end=120, after=4, origin=3)
        guard = make_record(1, kind=2, reason='ORIGINAL', **common)
        fault = make_record(2, kind=9, reason='DIFFERENT', **common)
        self.trace([guard], fault=fault, footer=make_footer(2, 1, status=8 | 16 | 32))
        self.assertEqual(self.report()['status'], 'TRACE_CORRUPT')

    def test_reserved_fault_seq_and_bracket_agree_with_monotonic_order(self):
        common = dict(kind=9, phase=2, mono=120, flags=6144, begin=110, end=120, after=4)
        for before, after, change in ((121, 130, {}), (110, 119, {}), (110, 130, {'end': 118}),
                                      (110, 130, {'before': 4})):
            with self.subTest(before=before, after=after, change=change):
                self.trace([make_record(1, mono=before), make_record(3, mono=after)],
                           fault=make_record(2, **{**common, **change}),
                           footer=make_footer(3, 2, status=8 | 16 | 32))
                self.assertEqual(self.report()['status'], 'TRACE_CORRUPT')

    def test_footer_after_bytes_is_corrupt_and_is_not_clean_validation(self):
        self.trace([make_record()], footer=make_footer(1, 1), extra=b'x')
        report = self.report()
        self.assertEqual(report['status'], 'TRACE_CORRUPT')
        self.assertFalse(report['total_loss_known'])

    def test_callback_cadence_and_costs_keep_simulation_and_monotonic_separate(self):
        records = []
        for number in range(2):
            common = dict(kind=1, callback=number + 1, topic_seq=number + 1, topic=1,
                          origin=1, sec=10, nsec=number * 100_000_000)
            begin = 1_000_000_000 + number * 200_000_000
            records.append(make_record(number * 2 + 1, phase=1, mono=begin, flags=3, **common))
            records.append(make_record(number * 2 + 2, phase=2, mono=begin + 5000,
                                       begin=begin, end=begin + 5000, flags=3 | 2048 | 4096, **common))
        self.trace(records, footer=make_footer(4, 4))
        report = self.report()
        self.assertEqual(report['status'], 'TRACE_COMPLETE')
        cadence = report['callback_cadence']['/clock']
        self.assertEqual(cadence['simulation_stamp']['rate_hz'], 10)
        self.assertEqual(cadence['processing_monotonic']['rate_hz'], 5)
        self.assertEqual(report['duration_ns_by_kind_origin_topic']['CALLBACK:CALLBACK:/clock']['max'], 5000)
        self.assertEqual(report['callback_duration_ns'], analysis.distribution([5000, 5000]))

    def test_callback_durations_pool_samples_across_topics(self):
        records = []
        for i, (topic, duration) in enumerate(((1, 3), (2, 6), (2, 25))):
            start = 1000 + i * 100
            common = dict(kind=1, origin=1, callback=i + 1, topic=topic, topic_seq=(1, 1, 2)[i])
            records.append(make_record(2 * i + 1, phase=1, mono=start, **common))
            records.append(make_record(2 * i + 2, phase=2, mono=start + duration, begin=start,
                                       end=start + duration, flags=6144, **common))
        self.trace(records, footer=make_footer(6, 6))
        report = self.report()
        self.assertEqual(report['status'], 'TRACE_COMPLETE')
        self.assertEqual(report['callback_duration_ns'], analysis.distribution([3, 6, 25]))

    def test_no_aggregate_cadence_across_simulated_clock_regression(self):
        result = analysis.series([100, 50, 200])
        self.assertEqual(result['regressions'], 1)
        self.assertIsNone(result['rate_hz'])
        self.assertEqual(result['interval_ns']['min'], -50)

    def test_unidentified_callback_end_cannot_pair_with_absent_begin(self):
        self.trace([make_record(kind=1, phase=2)], footer=make_footer(1, 1))
        self.assertEqual(self.report()['status'], 'TRACE_CORRUPT')

    def test_callback_end_requires_same_topic_generation_cycle_and_boundaries(self):
        common = dict(kind=1, callback=1, topic=1, topic_seq=1, cycle=1)
        begin = make_record(1, phase=1, mono=110, **common)
        end = dict(**common, phase=2, mono=120, flags=6144, begin=110, end=120)
        for field in ('topic', 'topic_seq', 'cycle', 'begin', 'end'):
            with self.subTest(field=field):
                damaged = {**end, field: end[field] - 1 if field == 'end' else end[field] + 1}
                self.trace([begin, make_record(2, **damaged)], footer=make_footer(2, 2))
                report = self.report()
                self.assertEqual(report['status'], 'TRACE_CORRUPT')
                self.assertEqual(report['callback_duration_ns']['count'], 0)

    def test_planned_capture_marker_is_distinct_from_clean_footer(self):
        self.trace([make_record()], footer=make_footer(1, 1))
        self.assertIsNone(self.report()['planned_capture_end_monotonic_ns'])
        marker = make_record(2, kind=10, origin=22, reason='PLANNED_CAPTURE_END')
        self.trace([make_record(), marker], footer=make_footer(2, 2))
        report = self.report()
        self.assertEqual(report['status'], 'TRACE_COMPLETE')
        self.assertEqual(report['planned_capture_end_monotonic_ns'], 120)
        self.trace([make_record(), marker])
        self.assertEqual(self.report()['status'], 'TRACE_INCOMPLETE')

    def test_planned_capture_marker_must_be_valid_and_last(self):
        good = dict(kind=10, phase=0, origin=22, reason='PLANNED_CAPTURE_END')
        for changed in ({'kind': 3}, {'phase': 2}, {'reason': 'OTHER'}, {'topic': 1}, {'mono': 0}):
            with self.subTest(changed=changed):
                self.trace([make_record(1, **{**good, **changed})], footer=make_footer(1, 1))
                report = self.report()
                self.assertEqual(report['status'], 'TRACE_CORRUPT')
                self.assertIsNone(report['planned_capture_end_monotonic_ns'])
        self.trace([make_record(1, **good), make_record(2)], footer=make_footer(2, 2))
        self.assertEqual(self.report()['status'], 'TRACE_CORRUPT')

    def test_missing_callback_boundary_is_explicit_even_if_footer_counts_match(self):
        self.trace([make_record(kind=1, phase=2, callback=1, topic=1, topic_seq=1)],
                   footer=make_footer(1, 1))
        report = self.report()
        self.assertEqual(report['status'], 'TRACE_INCOMPLETE')
        self.assertEqual(report['callback_boundaries']['unmatched_ends'], 1)

    def test_per_topic_regression_is_not_hidden_by_global_advancement(self):
        common = dict(kind=1, phase=1, topic=1, topic_seq=1)
        self.trace([make_record(1, callback=1, **common), make_record(2, callback=2, **common)])
        self.assertEqual(self.report()['status'], 'TRACE_CORRUPT')

    def test_rmw_raw_values_have_explicit_unknown_domain_and_no_fabricated_latency(self):
        item = make_record(flags=4 | 8 | 16 | 32 | 64, metadata=31, gid=bytes(range(16)), gid_size=16,
                           source_time=1_600_000_000_000_000_001, received_time=1_600_000_000_000_002_000,
                           pub_seq=99, recv_seq=103)
        value = analysis.record(item)
        self.assertEqual(value['rmw_source_timestamp_ns'], 1_600_000_000_000_000_001)
        self.assertEqual(value['publisher_gid_hex'], bytes(range(16)).hex())
        self.assertEqual(value['publisher_gid_size'], 16)
        self.assertFalse(value['publisher_gid_truncated'])
        self.assertIn('UNKNOWN', value['rmw_timestamp_domain'])
        self.assertFalse(any('latency' in key for key in value))
        absent = analysis.record(make_record())
        self.assertIsNone(absent['rmw_source_timestamp_ns'])
        self.assertIsNone(absent['publisher_gid_hex'])
        truncated = analysis.record(make_record(flags=4 | 32768, metadata=16,
                                                 gid=bytes(range(24)), gid_size=24))
        self.assertTrue(truncated['publisher_gid_truncated'])
        self.assertEqual(len(truncated['publisher_gid_hex']), 48)

    def test_metadata_presence_without_support_or_invalid_gid_size_is_rejected(self):
        for item in (make_record(flags=8, source_time=1), make_record(flags=4, metadata=16, gid_size=25),
                     make_record(gid_size=16)):
            with self.assertRaises(analysis.AnalysisError):
                analysis.record(item)

    def test_intra_process_availability_and_recovery_count_are_explicit(self):
        self.assertIsNone(analysis.record(make_record())['from_intra_process'])
        self.assertFalse(analysis.record(make_record(flags=16384))['from_intra_process'])
        value = analysis.record(make_record(flags=8192 | 16384, recoveries=13))
        self.assertTrue(value['from_intra_process'])
        self.assertEqual(value['clock_sync_recoveries'], 13)
        with self.assertRaises(analysis.AnalysisError):
            analysis.record(make_record(flags=8192))

    def test_invalid_original_stamp_preserved_when_flagged_invalid(self):
        item = analysis.record(make_record(flags=1, sec=-1, nsec=1_000_000_001))
        self.assertEqual(item['stamp_sec'], -1)
        self.assertEqual(item['stamp_nanosec'], 1_000_000_001)
        self.assertFalse(item['stamp_valid'])
        with self.assertRaises(analysis.AnalysisError):
            analysis.record(make_record(flags=3, sec=-1, nsec=0))

    def test_snapshots_and_requalification_episode_are_preserved(self):
        snapshots = [(22_617_738_000, 27522087154093, 27522087154093, 4, 15),
                     (22_731_060_000, 27522169120482, 27522169120482, 7, 15), (0, 0, 0, 0, 0)]
        item = make_record(kind=8, flags=256, episode=13, snapshots=snapshots)
        self.trace([item], footer=make_footer(1, 1))
        decoded = analysis.record(item)
        self.assertEqual(decoded['snapshots']['odom']['stamp_ns'], 22_731_060_000)
        self.assertIsNone(decoded['snapshots']['joints']['stamp_ns'])
        self.assertEqual(self.report()['clock_sync_episodes_observed'], [13])

    def test_bounded_reason_preserves_truncation_and_non_utf8_bytes(self):
        reason = b'\xff' * 128
        item = analysis.record(make_record(reason=reason, flags=512))
        self.assertTrue(item['reason_truncated'])
        self.assertFalse(item['reason_utf8_valid'])
        self.assertEqual(item['reason'], reason.hex())

    def test_header_identity_checksum_mode_and_version_fail_closed(self):
        for offset, fmt, value in ((8, 'I', 2), (12, 'I', 256), (220, 'I', 2),
                                    (224, 'I', 0), (40, 'Q', 0), (24, 'Q', 1024)):
            head = bytearray(make_header())
            write_number(head, offset, fmt, value)
            write_number(head, 504, 'I', zlib.crc32(head[:504]))
            self.trace(head=bytes(head))
            with self.assertRaises(analysis.AnalysisError):
                self.report()
        self.trace()
        with self.assertRaises(analysis.AnalysisError):
            analysis.analyze(self.path, 'b' * 32)
        data = bytearray(self.path.read_bytes())
        data[50] ^= 1
        self.path.write_bytes(data)
        with self.assertRaises(analysis.AnalysisError):
            self.report()

    def test_oversized_file_and_symlinks_are_refused(self):
        self.trace()
        link = self.root / 'linked.bin'
        link.symlink_to(self.path)
        with self.assertRaises(analysis.AnalysisError):
            analysis.analyze(link)
        with self.path.open('r+b') as stream:
            stream.truncate(analysis.MAX_FILE_BYTES + 1)
        with self.assertRaises(analysis.AnalysisError):
            self.report()

    def test_cli_exports_new_private_files_and_refuses_overwrite_or_archive_output(self):
        self.trace([make_record()], footer=make_footer(1, 1))
        output, decoded = self.root / 'summary.json', self.root / 'decoded.jsonl'
        args = ['--trace', str(self.path), '--run-id', RUN, '--output', str(output), '--decoded-jsonl', str(decoded)]
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            self.assertEqual(analysis.main(args), 0)
            original = output.read_bytes()
            self.assertEqual(analysis.main(args), 3)
            self.assertEqual(analysis.main(['--trace', str(self.path), '--output', str(self.archive / 'new.json')]), 3)
        self.assertEqual(output.read_bytes(), original)
        self.assertEqual(output.stat().st_mode & 0o777, 0o600)
        self.assertEqual(decoded.stat().st_mode & 0o777, 0o600)
        rows = [json.loads(line) for line in decoded.read_text().splitlines()]
        self.assertEqual([row['storage'] for row in rows], ['NORMAL_STREAM', 'FOOTER'])

    def test_cli_incomplete_report_is_written_but_returns_nonzero(self):
        self.trace([make_record()])
        output = self.root / 'incomplete.json'
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(analysis.main(['--trace', str(self.path), '--output', str(output)]), 2)
        self.assertEqual(json.loads(output.read_text())['status'], 'TRACE_INCOMPLETE')

    def test_cli_cannot_use_same_path_for_summary_and_decoded_export(self):
        self.trace([make_record()], footer=make_footer(1, 1))
        output = self.root / 'same.json'
        with contextlib.redirect_stderr(io.StringIO()):
            status = analysis.main(['--trace', str(self.path), '--output', str(output),
                                    '--decoded-jsonl', str(output)])
        self.assertEqual(status, 3)
        self.assertFalse(output.exists())


class TemporalTraceCppContractTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temporary = tempfile.TemporaryDirectory()
        cls.addClassCleanup(cls.temporary.cleanup)
        cls.directory = Path(cls.temporary.name)
        source = cls.directory / 'writer_contract.cpp'
        source.write_text(r'''
#include "temporal_trace.hpp"
#include <chrono>
#include <thread>
int main(int argc, char **argv) {
  using namespace commissioning::trace;
  if (argc != 2) return 2;
  Config config;
  config.directory=argv[1]; config.run_id=std::string(32,'a');
  config.source_commit=std::string(40,'b'); config.image_id="sha256:"+std::string(64,'c');
  config.host_boot_id="01234567-89ab-cdef-0123-456789abcdef";
  config.rmw_implementation="synthetic_rmw_not_host_evidence";
  config.process_id=::getpid(); config.started_monotonic_ns=100000;
  Trace trace(config);
  Record r;
  r.kind=Kind::CALLBACK; r.origin=Origin::CALLBACK; r.topic=Topic::CLOCK;
  r.phase=Phase::BEGIN; r.callback_seq=1; r.topic_seq=1; r.monotonic_ns=100100;
  r.state_before=r.state_after=State::ARMING;
  r.flags=STAMP_PRESENT|STAMP_VALID|RMW_SOURCE_PRESENT|GID_PRESENT;
  r.metadata_support=METADATA_SOURCE|METADATA_GID;
  r.stamp_sec=22; r.stamp_nanosec=617738000; r.rmw_source_ns=1600000000000000001LL;
  r.gid_size=16; r.gid[0]=42;
  r.snapshots[0].stamp_ns=22617738000LL; r.snapshots[0].generation=1;
  r.snapshots[0].flags=SNAPSHOT_STAMP_PRESENT|SNAPSHOT_STAMP_VALID;
  trace.capture(r);
  r.kind=Kind::GUARD_CALL; r.origin=Origin::OBSERVE_CLOCK; r.phase=Phase::END;
  r.monotonic_ns=100250; r.call_begin_ns=100200; r.call_end_ns=100250;
  r.flags|=CALL_BEGIN_PRESENT|CALL_END_PRESENT; r.state_after=State::FAULT;
  copy_reason(r,"SYNTHETIC_FAULT",15);
  trace.capture(r);
  trace.first_fault(r);
  r.kind=Kind::CALLBACK; r.origin=Origin::CALLBACK;
  r.monotonic_ns=100300; r.call_begin_ns=100100; r.call_end_ns=100300;
  trace.capture(r);
  trace.request_stop();
  const auto limit=std::chrono::steady_clock::now()+std::chrono::seconds(2);
  while (!trace.status().clean_close && std::chrono::steady_clock::now()<limit)
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  return trace.status().clean_close ? 0 : 3;
}
''')
        cls.program = cls.directory / 'writer_contract'
        subprocess.run(['g++', '-std=c++17', '-pthread', '-O2', '-Wall', '-Wextra', '-Werror',
                        '-I', str(ROOT / 'tools/auto_tuning/commissioning_adapter'),
                        str(source), '-o', str(cls.program)], check=True, capture_output=True, timeout=30)

    def test_actual_cpp_writer_bytes_round_trip_with_python_decoder(self):
        output = self.directory / 'actual_cpp_output'
        output.mkdir()
        subprocess.run([str(self.program), str(output)], check=True, timeout=5, capture_output=True)
        rows = []
        report = analysis.analyze(output / 'temporal_trace.bin', RUN, rows.append)
        self.assertEqual(report['status'], 'TRACE_COMPLETE')
        self.assertEqual(report['normal_records_decoded'], 3)
        self.assertEqual(report['footer']['records_attempted'], 4)
        self.assertEqual(report['first_fault_observed']['seq'], 3)
        self.assertEqual(report['first_fault_observed']['call_end_monotonic_ns'], 100250)
        self.assertEqual(report['header']['source_commit'], 'b' * 40)
        self.assertEqual(report['header']['image_id'], 'c' * 64)
        self.assertEqual(report['header']['rmw_implementation'], 'synthetic_rmw_not_host_evidence')
        callback = next(row for row in rows if row['kind'] == 'CALLBACK')
        self.assertEqual(callback['publisher_gid_size'], 16)
        self.assertEqual(callback['rmw_source_timestamp_ns'], 1600000000000000001)
        self.assertEqual(callback['snapshots']['clock']['stamp_ns'], 22617738000)


if __name__ == '__main__':
    unittest.main()
