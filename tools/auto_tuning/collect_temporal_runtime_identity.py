#!/usr/bin/env python3
"""Bounded filesystem-only provenance; never starts ROS, a container or a process.

Run separately from the adapter, only against an already authorized read-only
session. Installed files, mapped files and the selected RMW are different facts.
No process memory, command line or unrestricted environment is exported.
"""

import argparse
from dataclasses import asdict, dataclass
import hashlib
import json
import os
from pathlib import Path, PurePosixPath
import re
import stat
import struct
import time


class IdentityError(ValueError):
    pass


@dataclass(frozen=True)
class Limits:
    max_processes: int = 8
    max_files_per_process: int = 32
    max_file_bytes: int = 64 * 1024 * 1024
    max_bytes_per_process: int = 128 * 1024 * 1024
    max_total_bytes: int = 256 * 1024 * 1024
    max_maps_bytes: int = 1024 * 1024
    max_proc_bytes: int = 256 * 1024
    max_directory_entries: int = 4096
    max_segments_per_file: int = 32
    max_package_bytes: int = 8 * 1024 * 1024


ROLES = {
    'libgazebo_ros_init.so': ('gazebo_init', 'ros-iron-gazebo-ros'),
    'libgazebo_ros_joint_state_publisher.so': ('gazebo_joints', 'ros-iron-gazebo-plugins'),
    'libgazebo_ros_ackermann_drive.so': ('gazebo_ackermann', 'ros-iron-gazebo-plugins'),
    'libgazebo_ros_node.so': ('gazebo_node', 'ros-iron-gazebo-ros'),
    'librclcpp.so': ('rclcpp', 'ros-iron-rclcpp'),
    'librmw.so': ('rmw_api', 'ros-iron-rmw'),
    'librmw_implementation.so': ('rmw_dispatch', 'ros-iron-rmw-implementation'),
}
BACKENDS = {'fastrtps_cpp', 'fastrtps_dynamic_cpp', 'cyclonedds_cpp', 'connext_cpp',
            'connextdds', 'zenoh_cpp', 'gurumdds_cpp'}
TARGET_ROLES = tuple(role for role, _ in ROLES.values()) + ('rmw_backend', 'rmw_support')


def error_record(error):
    return {'type': type(error).__name__, 'errno': getattr(error, 'errno', None)}


def validated_limits(limits):
    for name, ceiling in asdict(Limits()).items():
        value = getattr(limits, name)
        if type(value) is not int or not 0 < value <= ceiling:
            raise IdentityError('Invalid limit: ' + name)
    return limits


def absolute_path(path):
    path = Path(path)
    if not path.is_absolute() or '..' in path.parts:
        raise IdentityError('An absolute path without parent traversal is required')
    return path


def open_directory(path):
    """No symlink may occur in a caller-supplied directory path."""
    path = absolute_path(path)
    fd = os.open('/', os.O_RDONLY | os.O_DIRECTORY | os.O_CLOEXEC)
    try:
        for part in path.parts[1:]:
            next_fd = os.open(part, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW | os.O_CLOEXEC,
                              dir_fd=fd)
            os.close(fd)
            fd = next_fd
        return fd
    except BaseException:
        os.close(fd)
        raise


def open_beneath(root_fd, path, *, directory=False):
    """Resolve library symlinks in the target root, including absolute links.

    Kernel /proc/PID/root is opened by the caller. Following ordinary absolute
    symlinks with openat would use the collector's root; this resolver does not.
    O_NOFOLLOW on each open closes symlink-swap escapes. Device/inode checks
    separately decide whether an opened file matches the recorded mapping.
    """
    if not isinstance(path, str) or not path.startswith('/') or len(path) > 4096:
        raise IdentityError('Invalid namespace path')
    queue = path.split('/')[1:]
    stack, names, links = [os.dup(root_fd)], [], 0
    try:
        while queue:
            part = queue.pop(0)
            if not part or part == '.':
                continue
            if part == '..':
                if len(stack) == 1:
                    raise IdentityError('Symlink escapes target root')
                os.close(stack.pop())
                names.pop()
                continue
            info = os.stat(part, dir_fd=stack[-1], follow_symlinks=False)
            if stat.S_ISLNK(info.st_mode):
                links += 1
                if links > 16:
                    raise IdentityError('Symlink limit')
                target = os.readlink(part, dir_fd=stack[-1])
                if len(target) > 4096:
                    raise IdentityError('Symlink target limit')
                if target.startswith('/'):
                    while len(stack) > 1:
                        os.close(stack.pop())
                    names.clear()
                queue = target.split('/') + queue
                continue
            flags = os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK | os.O_CLOEXEC
            if queue or directory:
                flags |= os.O_DIRECTORY
            fd = os.open(part, flags, dir_fd=stack[-1])
            if not queue:
                return fd, '/' + '/'.join(names + [part])
            stack.append(fd)
            names.append(part)
        if directory:
            return os.dup(stack[-1]), '/' + '/'.join(names)
        raise IdentityError('File path resolves to a directory')
    finally:
        for fd in stack:
            os.close(fd)


def read_fd(fd, limit):
    chunks, size = [], 0
    while size <= limit:
        block = os.read(fd, min(65536, limit + 1 - size))
        if not block:
            return b''.join(chunks)
        chunks.append(block)
        size += len(block)
    raise IdentityError('Read size limit')


def read_relative(root_fd, path, limit):
    fd, _ = open_beneath(root_fd, path)
    try:
        if not stat.S_ISREG(os.fstat(fd).st_mode):
            raise IdentityError('Input is not a regular file')
        return read_fd(fd, limit)
    finally:
        os.close(fd)


def selected_library(path):
    name = PurePosixPath(path).name
    for basename, value in ROLES.items():
        if re.fullmatch(re.escape(basename) + r'(?:\.\d+)*', name):
            return value
    match = re.fullmatch(r'librmw_([a-z0-9_]+)\.so(?:\.\d+)*', name)
    if match:
        suffix = match.group(1)
        return ('rmw_backend' if suffix in BACKENDS else 'rmw_support',
                'ros-iron-rmw-' + suffix.replace('_', '-'))
    return None


def file_stat(info):
    return {'device_major': os.major(info.st_dev), 'device_minor': os.minor(info.st_dev),
            'inode': info.st_ino, 'size': info.st_size,
            'mtime_ns': info.st_mtime_ns, 'ctime_ns': info.st_ctime_ns}


def elf_build_ids(fd, size):
    """GNU build IDs in PT_NOTE only; no executable or external parser is run."""
    ident = os.pread(fd, 16, 0)
    if len(ident) < 16 or ident[:4] != b'\x7fELF':
        return {'status': 'NOT_ELF', 'values': []}
    if ident[4] not in (1, 2) or ident[5] not in (1, 2) or ident[6] != 1:
        return {'status': 'UNSUPPORTED_ELF', 'values': []}
    endian = '<' if ident[5] == 1 else '>'
    fmt = endian + ('HHIIIIIHHHHHH' if ident[4] == 1 else 'HHIQQQIHHHHHH')
    try:
        header = struct.unpack(fmt, os.pread(fd, struct.calcsize(fmt), 16))
        phoff, phsize, phnum = header[4], header[8], header[9]
        pfmt = endian + ('IIIIIIII' if ident[4] == 1 else 'IIQQQQQQ')
        expected = struct.calcsize(pfmt)
        if phnum > 128 or phsize > 256 or phnum and phsize < expected:
            return {'status': 'PROGRAM_HEADER_LIMIT', 'values': []}
        if phoff + phsize * phnum > size:
            raise ValueError('Program headers outside file')
        values, note_bytes = [], 0
        for index in range(phnum):
            ph = struct.unpack(pfmt, os.pread(fd, expected, phoff + index * phsize))
            if ph[0] != 4:
                continue
            offset, length = (ph[1], ph[4]) if ident[4] == 1 else (ph[2], ph[5])
            note_bytes += length
            if note_bytes > 1024 * 1024:
                return {'status': 'NOTE_SIZE_LIMIT', 'values': []}
            if offset + length > size:
                raise ValueError('Notes outside file')
            notes, pos = os.pread(fd, length, offset), 0
            if len(notes) != length:
                raise ValueError('Short notes')
            while pos < length:
                namesz, descsz, kind = struct.unpack_from(endian + 'III', notes, pos)
                pos += 12
                name_end = pos + namesz
                desc_start = pos + ((namesz + 3) & ~3)
                end = desc_start + ((descsz + 3) & ~3)
                if end > length or name_end > length:
                    raise ValueError('Truncated note')
                if kind == 3 and notes[pos:name_end].rstrip(b'\0') == b'GNU':
                    if not 0 < descsz <= 128 or len(values) >= 8:
                        return {'status': 'BUILD_ID_LIMIT', 'values': []}
                    value = notes[desc_start:desc_start + descsz].hex()
                    if value not in values:
                        values.append(value)
                pos = end
        return {'status': 'GNU_BUILD_ID' if values else 'ABSENT_IN_PROGRAM_NOTES', 'values': values}
    except (ValueError, struct.error, OverflowError):
        return {'status': 'MALFORMED_ELF', 'values': []}


class Packages:
    def __init__(self, root_fd, limits):
        self.root_fd, self.limits, self.cache = root_fd, limits, {}
        self.versions, self.status = {}, 'UNAVAILABLE'
        try:
            data = read_relative(root_fd, '/var/lib/dpkg/status', limits.max_package_bytes)
            for stanza in data.decode('utf-8', 'replace').split('\n\n'):
                fields = dict(line.split(': ', 1) for line in stanza.splitlines() if ': ' in line)
                name = fields.get('Package', '')
                if name.startswith('ros-iron-') and fields.get('Status') == 'install ok installed':
                    self.versions[name] = fields.get('Version')
            self.status = 'READ'
        except (OSError, IdentityError):
            pass

    def owner(self, package, paths):
        if package not in self.cache:
            names, errors = set(), []
            for suffix in ('.list', ':amd64.list'):
                try:
                    data = read_relative(self.root_fd, '/var/lib/dpkg/info/' + package + suffix,
                                         min(self.limits.max_package_bytes, 1024 * 1024))
                    names.update(data.decode('utf-8', 'replace').splitlines())
                except (OSError, IdentityError) as error:
                    errors.append(error_record(error))
            self.cache[package] = names, errors
        names, errors = self.cache[package]
        matched = sorted(set(paths) & names)
        return {'status': 'OWNERSHIP_LIST_MATCH' if matched else 'NOT_VERIFIED',
                'package_candidate': package, 'installed_version': self.versions.get(package),
                'status_database': self.status, 'matched_paths': matched,
                'metadata_errors': errors, 'package_bytes_verified': False}


def identify_file(root_fd, path, role, package, limits, budgets, packages, expected=None):
    result = {'path': path, 'role': role, 'status': 'UNAVAILABLE', 'sha256': None}
    fd = None
    try:
        fd, resolved = open_beneath(root_fd, path)
        info = os.fstat(fd)
        before = file_stat(info)
        result.update(resolved_path=resolved, file_stat=before)
        if not stat.S_ISREG(info.st_mode):
            result['status'] = 'NOT_REGULAR_FILE'
            return result
        if expected is not None:
            match = (before['device_major'], before['device_minor'], before['inode']) == expected
            result['device_inode_match'] = match
            if not match:
                result['status'] = 'MAPPING_IDENTITY_MISMATCH'
                return result
        if before['size'] > limits.max_file_bytes:
            result['status'] = 'FILE_SIZE_LIMIT'
            return result
        if any(before['size'] > budget['remaining'] for budget in budgets):
            result['status'] = 'BYTE_BUDGET_LIMIT'
            return result
        digest, size = hashlib.sha256(), 0
        # The initial regular-file size already fits both budgets. Never chase
        # growth or consume a sentinel byte past a budget; fstat below detects
        # size/metadata changes and short reads invalidate the result.
        while size < before['size']:
            block = os.read(fd, min(65536, before['size'] - size))
            if not block:
                break
            size += len(block)
            for budget in budgets:
                budget['remaining'] -= len(block)
            if size > limits.max_file_bytes or any(b['remaining'] < 0 for b in budgets):
                result['status'] = 'BYTE_BUDGET_LIMIT'
                return result
            digest.update(block)
        build_id = elf_build_ids(fd, before['size'])
        after = file_stat(os.fstat(fd))
        result['file_stat_after'] = after
        if before != after or size != before['size']:
            result['status'] = 'FILE_CHANGED_DURING_READ'
            return result
        result.update(status='FILE_IDENTIFIED', sha256=digest.hexdigest(), elf_build_id=build_id,
                      package=packages.owner(package, (path, resolved)))
    except (OSError, IdentityError) as error:
        result.update(status='FILE_READ_ERROR', error=error_record(error))
    finally:
        if fd is not None:
            os.close(fd)
    return result


def process_identity(pid_fd, pid, limit):
    data = read_relative(pid_fd, '/stat', limit).decode('utf-8')
    prefix, delimiter, tail = data.rpartition(')')
    number, opening, _ = prefix.partition(' (')
    fields = tail.split()
    if not delimiter or not opening or int(number) != pid or len(fields) < 20:
        raise IdentityError('Malformed process identity')
    start = int(fields[19])
    if start < 0:
        raise IdentityError('Negative process start time')
    return {'pid': pid, 'start_time_ticks': start}


def parse_maps(data, limits):
    groups, errors = {}, []
    for index, line in enumerate(data.decode('utf-8', 'replace').splitlines(), 1):
        fields = line.split(maxsplit=5)
        if fields and len(fields) < 5:
            errors.append({'status': 'MALFORMED_MAPS_LINE', 'line': index})
            if len(errors) >= limits.max_files_per_process:
                errors.append({'status': 'MAPPING_ERROR_LIMIT'})
                break
            continue
        if len(fields) < 6:
            continue
        address, permissions, offset, device, inode, raw = fields
        deleted = raw.endswith(' (deleted)')
        path = raw[:-10] if deleted else raw
        # Linux maps escapes newlines as octal; preserve the raw field as well.
        path = re.sub(r'\\([0-7]{3})', lambda m: chr(int(m.group(1), 8)), path)
        selected = selected_library(path)
        if selected is None:
            continue
        try:
            major, minor = (int(x, 16) for x in device.split(':'))
            number = int(inode)
            begin, end = (int(x, 16) for x in address.split('-'))
            if (not path.startswith('/') or '..' in PurePosixPath(path).parts or number <= 0
                    or major < 0 or minor < 0
                    or begin >= end or int(offset, 16) < 0 or len(path) > 4096
                    or not re.fullmatch(r'[r-][w-][x-][ps]', permissions)):
                raise ValueError('Invalid mapping')
        except ValueError:
            errors.append({'status': 'MALFORMED_SELECTED_MAPPING', 'line': index})
            if len(errors) >= limits.max_files_per_process:
                errors.append({'status': 'MAPPING_ERROR_LIMIT'})
                break
            continue
        key = (path, major, minor, number, deleted)
        if key not in groups:
            if len(groups) >= limits.max_files_per_process:
                errors.append({'status': 'MAPPED_FILE_LIMIT', 'line': index})
                break
            groups[key] = {'path': path, 'raw_maps_path': raw, 'role': selected[0],
                           'package_candidate': selected[1], 'expected_identity': [major, minor, number],
                           'deleted': deleted, 'segments': [], 'executable_mapping': False}
        item = groups[key]
        item['executable_mapping'] |= 'x' in permissions
        if len(item['segments']) < limits.max_segments_per_file:
            item['segments'].append({'range': address, 'permissions': permissions, 'offset': offset})
        else:
            item['segments_truncated'] = True
    return list(groups.values()), errors


def inspect_process(proc_fd, pid, limits, total_budget, synthetic):
    result = {'pid': pid, 'status': 'UNAVAILABLE', 'libraries': [], 'errors': [],
              'target_presence': {role: 'MAPS_UNAVAILABLE' for role in TARGET_ROLES},
              'rmw': {'selected_implementation': None, 'selection_status': 'NOT_OBSERVED',
                      'environment_hint': None, 'mapped_backend_candidates': []}}
    pid_fd = root_fd = None
    try:
        pid_fd = os.open(str(pid), os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW | os.O_CLOEXEC,
                         dir_fd=proc_fd)
        before = process_identity(pid_fd, pid, limits.max_proc_bytes)
        result['kernel_identity_before'] = before
        try:
            environment = read_relative(pid_fd, '/environ', limits.max_proc_bytes)
            hints = [v.partition(b'=')[2] for v in environment.split(b'\0')
                     if v.startswith(b'RMW_IMPLEMENTATION=')]
            hint = hints[0].decode('ascii') if len(hints) == 1 else None
            if hint is not None and not re.fullmatch(r'[a-zA-Z0-9_]{1,128}', hint):
                hint = None
            result['rmw'].update(environment_hint=hint, environment_status='ALLOWLIST_READ',
                                 environment_scope='HINT_ONLY_NOT_RUNTIME_SELECTION')
        except (OSError, IdentityError, UnicodeError) as error:
            result['rmw'].update(environment_status='UNAVAILABLE', environment_error=error_record(error))
        maps = read_relative(pid_fd, '/maps', limits.max_maps_bytes)
        result['maps_sha256'] = hashlib.sha256(maps).hexdigest()
        entries, errors = parse_maps(maps, limits)
        result['errors'].extend(errors)
        result['target_presence'] = {role: 'MAPPED_ENTRY_OBSERVED' if any(
            e['role'] == role for e in entries) else 'UNKNOWN_IN_INCOMPLETE_MAPS' if errors
            else 'NOT_IN_MAPS_SNAPSHOT' for role in TARGET_ROLES}
        # Only the genuine kernel magic link is followed intentionally. Fixture
        # roots must be ordinary directories, never links to the collector host.
        flags = os.O_RDONLY | os.O_DIRECTORY | os.O_CLOEXEC
        if synthetic:
            flags |= os.O_NOFOLLOW
        root_fd = os.open('root', flags, dir_fd=pid_fd)
        packages = Packages(root_fd, limits)
        budget = {'remaining': limits.max_bytes_per_process}
        for entry in entries:
            if entry['deleted']:
                identity = {'status': 'DELETED_MAPPING', 'sha256': None, 'device_inode_match': False}
            else:
                identity = identify_file(root_fd, entry['path'], entry['role'], entry['package_candidate'],
                                         limits, (budget, total_budget), packages,
                                         tuple(entry['expected_identity']))
            entry.update(identity)
            entry['mapping_identity_verified'] = False
            result['libraries'].append(entry)
            if entry['role'] == 'rmw_backend':
                result['rmw']['mapped_backend_candidates'].append(entry['path'])
        after = process_identity(pid_fd, pid, limits.max_proc_bytes)
        maps_after = read_relative(pid_fd, '/maps', limits.max_maps_bytes)
        stable, unchanged = before == after, maps == maps_after
        result.update(kernel_identity_after=after, process_identity_stable=stable,
                      maps_unchanged=unchanged, maps_after_sha256=hashlib.sha256(maps_after).hexdigest())
        for entry in result['libraries']:
            entry['mapping_identity_verified'] = bool(stable and unchanged
                and entry.get('device_inode_match') and entry['status'] == 'FILE_IDENTIFIED')
        complete = stable and unchanged and not errors and all(
            entry['mapping_identity_verified'] and not entry.get('segments_truncated') for entry in entries)
        result['status'] = 'SNAPSHOT_COLLECTED' if complete else 'PARTIAL_OR_CHANGED'
    except (OSError, IdentityError, ValueError, UnicodeError) as error:
        result['errors'].append(error_record(error))
        result['status'] = 'PROCESS_READ_ERROR'
        for entry in result['libraries']:
            entry['mapping_identity_verified'] = False
    finally:
        for fd in (root_fd, pid_fd):
            if fd is not None:
                os.close(fd)
    return result


def inspect_installed(root, limits, total_budget):
    result = {'root': str(root), 'scope': 'INSTALLED_FILES_NOT_RUNTIME_MAPPINGS',
              'status': 'UNAVAILABLE', 'libraries': [], 'errors': [],
              'target_presence': {role: 'DIRECTORY_UNAVAILABLE' for role in TARGET_ROLES}}
    root_fd = lib_fd = None
    try:
        root_fd = open_directory(root)
        lib_fd, _ = open_beneath(root_fd, '/opt/ros/iron/lib', directory=True)
        candidates, count = [], 0
        with os.scandir(lib_fd) as entries:
            for entry in entries:
                count += 1
                if count > limits.max_directory_entries:
                    result['errors'].append({'status': 'DIRECTORY_ENTRY_LIMIT'})
                    break
                if selected_library(entry.name):
                    if len(candidates) >= limits.max_files_per_process:
                        result['errors'].append({'status': 'INSTALLED_FILE_LIMIT'})
                        break
                    candidates.append('/opt/ros/iron/lib/' + entry.name)
        packages = Packages(root_fd, limits)
        result['target_presence'] = {role: 'FILE_ENTRY_OBSERVED' if any(
            selected_library(path)[0] == role for path in candidates)
            else 'UNKNOWN_IN_INCOMPLETE_SCAN' if result['errors']
            else 'NOT_IN_INSTALLED_DIRECTORY' for role in TARGET_ROLES}
        budget = {'remaining': limits.max_bytes_per_process}
        for path in sorted(candidates):
            role, package = selected_library(path)
            result['libraries'].append(identify_file(root_fd, path, role, package, limits,
                                                     (budget, total_budget), packages))
        result['status'] = 'SNAPSHOT_COLLECTED' if not result['errors'] and all(
            x['status'] == 'FILE_IDENTIFIED' for x in result['libraries']) else 'PARTIAL'
    except (OSError, IdentityError) as error:
        result['errors'].append(error_record(error))
    finally:
        for fd in (lib_fd, root_fd):
            if fd is not None:
                os.close(fd)
    return result


def collect_identity(pids, *, proc_root=Path('/proc'), installed_root=None, limits=Limits()):
    limits = validated_limits(limits)
    pids = list(pids)
    if (len(pids) > limits.max_processes
            or any(type(pid) is not int or not 0 < pid <= 4194304 for pid in pids)
            or len(pids) != len(set(pids))
            or not pids and installed_root is None):
        raise IdentityError('Explicit unique bounded PIDs or installed root required')
    proc_root = absolute_path(proc_root)
    synthetic = proc_root != Path('/proc')
    total_budget = {'remaining': limits.max_total_bytes}
    report = {'schema_version': 1, 'scope': 'READ_ONLY_FILESYSTEM_PROVENANCE',
              'proc_root': str(proc_root), 'synthetic_proc_fixture': synthetic,
              'limits': asdict(limits), 'started_monotonic_s': time.monotonic(),
              'processes': [], 'errors': [], 'installed': None,
              'selected_rmw_verified': False, 'upstream_binary_equivalence_verified': False,
              'plugin_execution_verified': False, 'dynamic_validation_complete': False,
              'limitations': [
                  'Mapped identity matches file device/inode and stable before/after snapshots; not method execution.',
                  'Installed files and package metadata do not establish runtime loading or package byte equivalence.',
                  'Mapped RMW candidates and environment hints do not prove the selected implementation.',
                  'File and process snapshots can race; mapping identity is not the content of process memory.',
                  'Byte/count limits do not impose a hard deadline on a blocked filesystem syscall.',
                  'max_total_bytes and max_bytes_per_process bound hashing; metadata and ELF notes have separate bounded reads.',
                  'GNU build IDs are inspected in ELF program notes only; absence there is explicitly scoped.',
                  'No publish_rate, QoS or producer/callback timing is measured by this collector.']}
    if pids:
        proc_fd = None
        try:
            proc_fd = open_directory(proc_root)
            for pid in pids:
                report['processes'].append(inspect_process(proc_fd, pid, limits, total_budget, synthetic))
        except (OSError, IdentityError) as error:
            report['errors'].append(error_record(error))
        finally:
            if proc_fd is not None:
                os.close(proc_fd)
    if installed_root is not None:
        report['installed'] = inspect_installed(absolute_path(installed_root), limits, total_budget)
    report['hashed_bytes'] = limits.max_total_bytes - total_budget['remaining']
    report['finished_monotonic_s'] = time.monotonic()
    report['status'] = 'PROVENANCE_COLLECTED' if not report['errors'] and all(
        p['status'] == 'SNAPSHOT_COLLECTED' for p in report['processes']) and (
        report['installed'] is None or report['installed']['status'] == 'SNAPSHOT_COLLECTED') else 'PROVENANCE_PARTIAL'
    return report


def save_report(report, output, *, input_roots=()):
    output = absolute_path(output)
    for root in input_roots:
        root = absolute_path(root)
        if output == root or root in output.parents:
            raise IdentityError('Output must be outside input roots')
    data = (json.dumps(report, indent=2, sort_keys=True, allow_nan=False) + '\n').encode('utf-8')
    if len(data) > 4 * 1024 * 1024:
        raise IdentityError('Report size limit')
    parent = open_directory(output.parent)
    try:
        parent_info = os.fstat(parent)
        owner = parent_info.st_uid, parent_info.st_gid
        fd = os.open(output.name, os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW | os.O_CLOEXEC,
                     0o600, dir_fd=parent)
        with os.fdopen(fd, 'wb') as stream:
            created = os.fstat(stream.fileno())
            if (created.st_uid, created.st_gid) != owner:
                os.fchown(stream.fileno(), *owner)
            os.fchmod(stream.fileno(), 0o600)
            private = os.fstat(stream.fileno())
            if ((private.st_uid, private.st_gid) != owner
                    or stat.S_IMODE(private.st_mode) != 0o600 or not stat.S_ISREG(private.st_mode)):
                raise IdentityError('Output ownership or private mode could not be established')
            stream.write(data)
    finally:
        os.close(parent)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--pid', type=int, action='append', default=[])
    parser.add_argument('--proc-root', type=Path, default=Path('/proc'),
                        help='Alternate fixtures are explicitly marked synthetic, never live-host proof')
    parser.add_argument('--installed-root', type=Path,
                        help='Optional existing extracted image root; no container is started')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args(argv)
    try:
        report = collect_identity(args.pid, proc_root=args.proc_root, installed_root=args.installed_root)
        roots = [args.proc_root] + ([args.installed_root] if args.installed_root is not None else [])
        save_report(report, args.output, input_roots=roots)
    except (OSError, IdentityError, ValueError) as error:
        print(json.dumps({'status': 'PROVENANCE_REFUSED', 'error': error_record(error)}))
        return 2
    print(json.dumps({'status': report['status'], 'synthetic_proc_fixture': report['synthetic_proc_fixture'],
                      'dynamic_validation_complete': False}))
    return 0 if report['status'] == 'PROVENANCE_COLLECTED' else 2


if __name__ == '__main__':
    raise SystemExit(main())
