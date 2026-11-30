"""Synthetic /proc, image and ELF provenance tests; no ROS or container runs."""

import contextlib
from dataclasses import replace
import hashlib
import io
import json
import os
from pathlib import Path
import struct
import sys
import tempfile
import unittest
from unittest import mock


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools/auto_tuning'))
import collect_temporal_runtime_identity as identity


def elf_fixture(bits=64, endian='<', value=b'\x12\x34\x56\x78'):
    encoding = 1 if endian == '<' else 2
    ident = b'\x7fELF' + bytes([1 if bits == 32 else 2, encoding, 1]) + bytes(9)
    note = struct.pack(endian + 'III', 4, len(value), 3) + b'GNU\0' + value
    note += bytes((-len(note)) % 4)
    if bits == 32:
        header = struct.pack(endian + 'HHIIIIIHHHHHH', 3, 3, 1, 0, 52, 0, 0, 52, 32, 1, 0, 0, 0)
        ph = struct.pack(endian + 'IIIIIIII', 4, 84, 0, 0, len(note), len(note), 4, 4)
    else:
        header = struct.pack(endian + 'HHIQQQIHHHHHH', 3, 62, 1, 0, 64, 0, 0, 64, 56, 1, 0, 0, 0)
        ph = struct.pack(endian + 'IIQQQQQQ', 4, 4, 120, 0, 0, len(note), len(note), 4)
    return ident + header + ph + note


class TemporalRuntimeIdentityTests(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.tmp = Path(temporary.name)
        self.proc, self.image = self.tmp / 'proc', self.tmp / 'image'
        self.proc.mkdir()
        (self.image / 'opt/ros/iron/lib').mkdir(parents=True)

    @staticmethod
    def stat_text(pid, start=123):
        return f'{pid} (fixture (name)) ' + ' '.join(['S', '1'] + ['0'] * 17 + [str(start)]) + '\n'

    def process(self, pid=77):
        directory = self.proc / str(pid)
        directory.mkdir()
        (directory / 'root/opt/ros/iron/lib').mkdir(parents=True)
        (directory / 'stat').write_text(self.stat_text(pid))
        (directory / 'maps').write_text('')
        (directory / 'environ').write_bytes(b'RMW_IMPLEMENTATION=rmw_fastrtps_cpp\0SECRET=never_export\0')
        return directory

    def library(self, root, name='libgazebo_ros_init.so', payload=None):
        path = root / 'opt/ros/iron/lib' / name
        path.write_bytes(elf_fixture() if payload is None else payload)
        return path

    def mapping(self, directory, library, *, path=None, inode=None, deleted=False, append=False):
        info = library.stat()
        namespace = path or '/' + str(library.relative_to(directory / 'root'))
        text = ('1000-2000 r-xp 00000000 '
                f'{os.major(info.st_dev):02x}:{os.minor(info.st_dev):02x} '
                f'{info.st_ino if inode is None else inode} {namespace}'
                + (' (deleted)' if deleted else '') + '\n')
        maps = directory / 'maps'
        maps.write_text((maps.read_text() if append else '') + text)

    def collect(self, pids=(77,), **kwargs):
        return identity.collect_identity(pids, proc_root=self.proc, **kwargs)

    def test_installed_and_mapped_files_are_distinct_not_runtime_selection(self):
        directory = self.process()
        mapped = self.library(directory / 'root')
        installed = self.library(self.image, payload=elf_fixture(value=b'installed'))
        backend = self.library(directory / 'root', 'librmw_fastrtps_cpp.so')
        self.mapping(directory, mapped)
        self.mapping(directory, backend, append=True)
        result = self.collect(installed_root=self.image)
        self.assertEqual(result['status'], 'PROVENANCE_COLLECTED')
        self.assertTrue(result['synthetic_proc_fixture'])
        process = result['processes'][0]
        self.assertEqual(process['libraries'][0]['sha256'], hashlib.sha256(mapped.read_bytes()).hexdigest())
        self.assertEqual(result['installed']['libraries'][0]['sha256'], hashlib.sha256(installed.read_bytes()).hexdigest())
        self.assertTrue(process['libraries'][0]['mapping_identity_verified'])
        self.assertEqual(process['rmw']['environment_hint'], 'rmw_fastrtps_cpp')
        self.assertEqual(process['rmw']['mapped_backend_candidates'], ['/opt/ros/iron/lib/librmw_fastrtps_cpp.so'])
        self.assertIsNone(process['rmw']['selected_implementation'])
        self.assertFalse(result['selected_rmw_verified'])
        self.assertFalse(result['plugin_execution_verified'])
        self.assertNotIn('never_export', json.dumps(result))

    def test_absolute_library_symlink_is_resolved_inside_process_root(self):
        directory = self.process()
        target = self.library(directory / 'root', 'libgazebo_ros_init.so.1')
        link = target.with_name('libgazebo_ros_init.so')
        link.symlink_to('/opt/ros/iron/lib/libgazebo_ros_init.so.1')
        self.mapping(directory, target, path='/opt/ros/iron/lib/libgazebo_ros_init.so')
        record = self.collect()['processes'][0]['libraries'][0]
        self.assertEqual(record['resolved_path'], '/opt/ros/iron/lib/libgazebo_ros_init.so.1')
        self.assertTrue(record['mapping_identity_verified'])

    def test_relative_parent_symlink_cannot_escape_namespace_root(self):
        link = self.image / 'opt/ros/iron/lib/libgazebo_ros_init.so'
        link.symlink_to('../../../../../outside')
        result = self.collect((), installed_root=self.image)
        self.assertEqual(result['installed']['libraries'][0]['status'], 'FILE_READ_ERROR')
        self.assertEqual(result['status'], 'PROVENANCE_PARTIAL')

    def test_symlink_loop_is_bounded(self):
        link = self.image / 'opt/ros/iron/lib/libgazebo_ros_init.so'
        link.symlink_to(link.name)
        result = self.collect((), installed_root=self.image)
        self.assertEqual(result['installed']['libraries'][0]['error']['type'], 'IdentityError')

    def test_fixture_process_root_symlink_is_refused(self):
        directory = self.process()
        root = directory / 'root'
        root.rename(directory / 'original-root')
        root.symlink_to(self.image)
        self.assertEqual(self.collect()['processes'][0]['status'], 'PROCESS_READ_ERROR')

    def test_installed_root_symlink_is_refused(self):
        link = self.tmp / 'image-link'
        link.symlink_to(self.image)
        result = self.collect((), installed_root=link)
        self.assertEqual(result['installed']['status'], 'UNAVAILABLE')

    def test_deleted_mapping_does_not_hash_replacement_path(self):
        directory = self.process()
        library = self.library(directory / 'root')
        self.mapping(directory, library, deleted=True)
        with mock.patch.object(identity, 'identify_file', side_effect=AssertionError('Must not reopen deleted file')):
            record = self.collect()['processes'][0]['libraries'][0]
        self.assertEqual(record['status'], 'DELETED_MAPPING')
        self.assertIsNone(record['sha256'])
        self.assertFalse(record['mapping_identity_verified'])

    def test_inode_mismatch_is_not_a_valid_mapping_identity(self):
        directory = self.process()
        library = self.library(directory / 'root')
        self.mapping(directory, library, inode=library.stat().st_ino + 1)
        record = self.collect()['processes'][0]['libraries'][0]
        self.assertEqual(record['status'], 'MAPPING_IDENTITY_MISMATCH')
        self.assertIsNone(record['sha256'])

    def test_pid_starttime_change_invalidates_mapped_identity(self):
        directory = self.process()
        library = self.library(directory / 'root')
        self.mapping(directory, library)
        identities = [{'pid': 77, 'start_time_ticks': 1}, {'pid': 77, 'start_time_ticks': 2}]
        with mock.patch.object(identity, 'process_identity', side_effect=identities):
            result = self.collect()['processes'][0]
        self.assertFalse(result['process_identity_stable'])
        self.assertFalse(result['libraries'][0]['mapping_identity_verified'])

    def test_maps_changed_while_hashing_is_explicit(self):
        directory = self.process()
        library = self.library(directory / 'root')
        self.mapping(directory, library)
        original = identity.read_relative
        calls = 0

        def changing(fd, path, limit):
            nonlocal calls
            data = original(fd, path, limit)
            if path == '/maps':
                calls += 1
                if calls == 2:
                    return data + b'2000-3000 rw-p 00000000 00:00 0\n'
            return data

        with mock.patch.object(identity, 'read_relative', side_effect=changing):
            result = self.collect()['processes'][0]
        self.assertFalse(result['maps_unchanged'])
        self.assertFalse(result['libraries'][0]['mapping_identity_verified'])

    def test_process_exit_after_file_read_cannot_leave_verified_mapping(self):
        directory = self.process()
        library = self.library(directory / 'root')
        self.mapping(directory, library)
        with mock.patch.object(identity, 'process_identity', side_effect=[
                {'pid': 77, 'start_time_ticks': 1}, FileNotFoundError(2, 'gone')]):
            result = self.collect()['processes'][0]
        self.assertEqual(result['status'], 'PROCESS_READ_ERROR')
        self.assertFalse(result['libraries'][0]['mapping_identity_verified'])

    def test_permission_denied_is_unknown_without_environment_leakage(self):
        self.process()
        original = identity.read_relative

        def deny(fd, path, limit):
            if path == '/maps':
                raise PermissionError(13, 'private info must not be exported')
            return original(fd, path, limit)

        with mock.patch.object(identity, 'read_relative', side_effect=deny):
            result = self.collect()
        self.assertEqual(result['processes'][0]['errors'][0], {'type': 'PermissionError', 'errno': 13})
        self.assertNotIn('private info', json.dumps(result))
        self.assertEqual(result['processes'][0]['target_presence']['gazebo_init'], 'MAPS_UNAVAILABLE')

    def test_unknown_and_ambiguous_rmw_hints_are_not_invented(self):
        directory = self.process()
        for raw in (b'SECRET=value\0', b'RMW_IMPLEMENTATION=one\0RMW_IMPLEMENTATION=two\0',
                    b'RMW_IMPLEMENTATION=bad value\0'):
            with self.subTest(raw=raw):
                (directory / 'environ').write_bytes(raw)
                result = self.collect()['processes'][0]['rmw']
                self.assertIsNone(result['environment_hint'])
                self.assertIsNone(result['selected_implementation'])

    def test_package_ownership_and_version_are_metadata_not_byte_verification(self):
        library = self.library(self.image)
        database = self.image / 'var/lib/dpkg'
        (database / 'info').mkdir(parents=True)
        (database / 'status').write_text('Package: ros-iron-gazebo-ros\nStatus: install ok installed\nVersion: 3.7.0-3\n\n')
        (database / 'info/ros-iron-gazebo-ros.list').write_text('/opt/ros/iron/lib/' + library.name + '\n')
        package = self.collect((), installed_root=self.image)['installed']['libraries'][0]['package']
        self.assertEqual(package['status'], 'OWNERSHIP_LIST_MATCH')
        self.assertEqual(package['installed_version'], '3.7.0-3')
        self.assertFalse(package['package_bytes_verified'])

    def test_missing_package_metadata_remains_unavailable(self):
        self.library(self.image)
        package = self.collect((), installed_root=self.image)['installed']['libraries'][0]['package']
        self.assertEqual(package['status_database'], 'UNAVAILABLE')
        self.assertEqual(package['status'], 'NOT_VERIFIED')
        self.assertIsNone(package['installed_version'])

    def test_missing_library_roles_are_explicit_even_in_valid_empty_maps(self):
        self.process()
        result = self.collect()['processes'][0]
        self.assertEqual(result['target_presence']['gazebo_init'], 'NOT_IN_MAPS_SNAPSHOT')
        self.assertEqual(result['rmw']['mapped_backend_candidates'], [])

    def test_per_process_mapped_file_limit_is_not_silent(self):
        directory = self.process()
        for index, name in enumerate(('libgazebo_ros_init.so', 'librclcpp.so')):
            library = self.library(directory / 'root', name)
            self.mapping(directory, library, append=bool(index))
        limits = replace(identity.Limits(), max_files_per_process=1)
        result = self.collect(limits=limits)['processes'][0]
        self.assertEqual(len(result['libraries']), 1)
        self.assertEqual(result['errors'][0]['status'], 'MAPPED_FILE_LIMIT')
        self.assertEqual(result['target_presence']['rclcpp'], 'UNKNOWN_IN_INCOMPLETE_MAPS')

    def test_file_size_and_aggregate_budgets_prevent_hashing(self):
        self.library(self.image)
        for limits, reason in ((replace(identity.Limits(), max_file_bytes=1), 'FILE_SIZE_LIMIT'),
                               (replace(identity.Limits(), max_total_bytes=1), 'BYTE_BUDGET_LIMIT'),
                               (replace(identity.Limits(), max_bytes_per_process=1), 'BYTE_BUDGET_LIMIT')):
            with self.subTest(reason=reason):
                result = self.collect((), installed_root=self.image, limits=limits)
                self.assertEqual(result['installed']['libraries'][0]['status'], reason)
                self.assertEqual(result['hashed_bytes'], 0)

    def test_maps_size_limit_refuses_partial_parse(self):
        directory = self.process()
        (directory / 'maps').write_bytes(b'x' * 40)
        result = self.collect(limits=replace(identity.Limits(), max_maps_bytes=8))
        self.assertEqual(result['processes'][0]['status'], 'PROCESS_READ_ERROR')
        self.assertEqual(result['processes'][0]['libraries'], [])

    def test_malformed_maps_cannot_claim_library_absence(self):
        directory = self.process()
        (directory / 'maps').write_text('broken /opt/ros/iron/lib/libgazebo_ros_init.so\n')
        process = self.collect()['processes'][0]
        self.assertEqual(process['status'], 'PARTIAL_OR_CHANGED')
        self.assertEqual(process['target_presence']['gazebo_init'], 'UNKNOWN_IN_INCOMPLETE_MAPS')
        self.assertEqual(process['errors'][0]['status'], 'MALFORMED_MAPS_LINE')

    def test_directory_enumeration_limit_is_reported(self):
        for name in ('libgazebo_ros_init.so', 'librclcpp.so'):
            self.library(self.image, name)
        result = self.collect((), installed_root=self.image,
                              limits=replace(identity.Limits(), max_directory_entries=1))
        self.assertEqual(result['installed']['errors'][0]['status'], 'DIRECTORY_ENTRY_LIMIT')
        self.assertEqual(result['status'], 'PROVENANCE_PARTIAL')

    def test_binary_modification_during_identification_invalidates_hash(self):
        library = self.library(self.image)
        original = identity.elf_build_ids

        def change(fd, size):
            parsed = original(fd, size)
            with library.open('ab') as stream:
                stream.write(b'changed')
            return parsed

        with mock.patch.object(identity, 'elf_build_ids', side_effect=change):
            record = self.collect((), installed_root=self.image)['installed']['libraries'][0]
        self.assertEqual(record['status'], 'FILE_CHANGED_DURING_READ')
        self.assertIsNone(record['sha256'])

    def test_growing_file_cannot_exceed_initial_hash_budget(self):
        library = self.library(self.image)
        size = library.stat().st_size
        original = identity.os.read
        changed = False

        def growing(fd, requested):
            nonlocal changed
            if not changed and os.fstat(fd).st_ino == library.stat().st_ino:
                changed = True
                with library.open('ab') as stream:
                    stream.write(b'x' * 1000)
            return original(fd, requested)

        with mock.patch.object(identity.os, 'read', side_effect=growing):
            result = self.collect((), installed_root=self.image,
                                  limits=replace(identity.Limits(), max_total_bytes=size))
        self.assertEqual(result['hashed_bytes'], size)
        self.assertEqual(result['installed']['libraries'][0]['status'], 'FILE_CHANGED_DURING_READ')

    def test_nonregular_library_is_not_read(self):
        fifo = self.image / 'opt/ros/iron/lib/libgazebo_ros_init.so'
        os.mkfifo(fifo)
        record = self.collect((), installed_root=self.image)['installed']['libraries'][0]
        self.assertEqual(record['status'], 'NOT_REGULAR_FILE')

    def test_gnu_build_ids_in_32_and_64_bit_both_endiannesses(self):
        for bits in (32, 64):
            for endian in ('<', '>'):
                with self.subTest(bits=bits, endian=endian):
                    self.library(self.image, payload=elf_fixture(bits, endian))
                    record = self.collect((), installed_root=self.image)['installed']['libraries'][0]
                    self.assertEqual(record['elf_build_id'], {'status': 'GNU_BUILD_ID', 'values': ['12345678']})

    def test_malformed_elf_has_hash_but_no_invented_build_id(self):
        self.library(self.image, payload=elf_fixture()[:80])
        record = self.collect((), installed_root=self.image)['installed']['libraries'][0]
        self.assertEqual(record['status'], 'FILE_IDENTIFIED')
        self.assertEqual(record['elf_build_id']['status'], 'MALFORMED_ELF')
        self.assertEqual(record['elf_build_id']['values'], [])

    def test_absent_program_note_build_id_is_scoped(self):
        data = bytearray(elf_fixture())
        struct.pack_into('<H', data, 56, 0)  # e_phnum
        self.library(self.image, payload=bytes(data))
        record = self.collect((), installed_root=self.image)['installed']['libraries'][0]
        self.assertEqual(record['elf_build_id']['status'], 'ABSENT_IN_PROGRAM_NOTES')

    def test_input_limits_and_invalid_pids_are_rejected(self):
        for pids in ([], [0], [True], [-1], [77, 77], list(range(1, 10)), [[]]):
            with self.subTest(pids=pids), self.assertRaises(identity.IdentityError):
                self.collect(pids)
        for value in (0, -1, True, identity.Limits().max_processes + 1):
            with self.subTest(value=value), self.assertRaises(identity.IdentityError):
                self.collect((), installed_root=self.image,
                             limits=replace(identity.Limits(), max_processes=value))

    def test_output_is_exclusive_private_and_never_overwrites(self):
        output = self.tmp / 'report.json'
        identity.save_report({'status': 'fixture'}, output)
        self.assertEqual(output.stat().st_mode & 0o777, 0o600)
        before = output.read_bytes()
        with self.assertRaises(FileExistsError):
            identity.save_report({'replacement': True}, output)
        self.assertEqual(output.read_bytes(), before)

    def test_output_inherits_parent_owner_for_host_readable_bind_mount(self):
        output = self.tmp / 'owned.json'
        original = identity.os.fstat
        target_owner = self.tmp.stat().st_uid + 1, self.tmp.stat().st_gid + 1
        calls = 0

        def ownership(fd):
            nonlocal calls
            calls += 1
            info = list(original(fd))
            if calls in (1, 3):
                info[4], info[5] = target_owner
            return os.stat_result(info)

        with mock.patch.object(identity.os, 'fstat', side_effect=ownership), \
                mock.patch.object(identity.os, 'fchown') as change_owner:
            identity.save_report({'status': 'fixture'}, output)
        self.assertEqual(change_owner.call_count, 1)
        self.assertEqual(change_owner.call_args.args[1:], target_owner)
        self.assertEqual(output.stat().st_mode & 0o777, 0o600)

    def test_failed_owner_inheritance_does_not_write_report_contents(self):
        output = self.tmp / 'refused.json'
        original = identity.os.fstat
        calls = 0

        def different_owner(fd):
            nonlocal calls
            calls += 1
            info = list(original(fd))
            if calls == 1:
                info[4] += 1
            return os.stat_result(info)

        with mock.patch.object(identity.os, 'fstat', side_effect=different_owner), \
                mock.patch.object(identity.os, 'fchown', side_effect=PermissionError(1, 'refused')), \
                self.assertRaises(PermissionError):
            identity.save_report({'private': 'report'}, output)
        self.assertEqual(output.read_bytes(), b'')
        with self.assertRaises(FileExistsError):
            identity.save_report({}, output)

    def test_output_symlink_and_symlink_ancestor_are_refused(self):
        target = self.tmp / 'target'
        target.write_text('keep')
        link = self.tmp / 'report-link'
        link.symlink_to(target)
        with self.assertRaises(FileExistsError):
            identity.save_report({}, link)
        directory_link = self.tmp / 'dir-link'
        directory_link.symlink_to(self.image)
        with self.assertRaises(OSError):
            identity.save_report({}, directory_link / 'report.json')
        self.assertEqual(target.read_text(), 'keep')
        self.assertFalse((self.image / 'report.json').exists())

    def test_output_inside_archive_or_parent_traversal_is_refused(self):
        with self.assertRaises(identity.IdentityError):
            identity.save_report({}, self.image / 'report.json', input_roots=[self.image])
        with self.assertRaises(identity.IdentityError):
            identity.save_report({}, self.tmp / 'image/../report.json')
        self.assertFalse((self.image / 'report.json').exists())

    def test_cli_installed_only_has_no_process_or_command_launch(self):
        self.library(self.image)
        output = self.tmp / 'cli.json'
        with mock.patch('subprocess.run', side_effect=AssertionError('No subprocess allowed')), \
                mock.patch('subprocess.Popen', side_effect=AssertionError('No subprocess allowed')), \
                contextlib.redirect_stdout(io.StringIO()) as capture:
            code = identity.main(['--installed-root', str(self.image), '--output', str(output)])
        self.assertEqual(code, 0)
        result = json.loads(output.read_text())
        self.assertEqual(result['processes'], [])
        self.assertFalse(result['dynamic_validation_complete'])
        self.assertNotIn('never_export', capture.getvalue())


if __name__ == '__main__':
    unittest.main()
