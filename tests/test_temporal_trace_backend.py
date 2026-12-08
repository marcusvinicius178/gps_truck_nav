"""Compile the real ROS-independent trace backend; synthetic processes only.

SIGKILL terminates the synthetic producer process and its writer thread. A
thread cannot safely be independently killed, so writer loss/blocking uses
compile-time-only fault injection. Waiting here is test coordination, never an
adapter shutdown requirement or a demonstrated operating-system deadline.
The errno-path test ignores SIGXFSZ only in its child process; a separate test
preserves the default action and confirms process loss/incomplete evidence.
"""

import json
import os
from pathlib import Path
import select
import resource
import shutil
import signal
import stat
import struct
import subprocess
import tempfile
import time
import unittest
import zlib


ROOT = Path(__file__).resolve().parents[1]
HEADER, RECORD, START = 512, 768, 1280
CPP = r'''
#define COMMISSIONING_TRACE_TESTING
#include "temporal_trace.hpp"
#include <cstdlib>
#include <iostream>
#include <new>
#include <csignal>
#include <sys/resource.h>
#include <sys/stat.h>
thread_local bool allocations_forbidden=false;
void * operator new(std::size_t size) {
  if(allocations_forbidden) {std::abort();}
  if(void * p=std::malloc(size)) {return p;} throw std::bad_alloc();
}
void operator delete(void * p) noexcept {std::free(p);}
void operator delete(void * p,std::size_t) noexcept {std::free(p);}
using namespace commissioning::trace;
bool wait_closed(Trace & trace) {
  for(int n=0;n<2000;++n) {
    if(trace.status().clean_close) {return true;}
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  return false;
}
Record record(int n) {
  Record r;r.kind=Kind::CALLBACK;r.origin=Origin::OBSERVE_ODOM;r.topic=Topic::ODOM;r.phase=Phase::END;
  r.monotonic_ns=1000000000LL+n;r.cycle_seq=1;r.callback_seq=n+1;r.topic_seq=n+1;
  r.state_before=State::ARMING;r.state_after=State::ARMING;
  r.call_begin_ns=r.monotonic_ns-1;r.call_end_ns=r.monotonic_ns;r.guard_observation_ns=r.monotonic_ns;
  r.flags=STAMP_PRESENT|CALL_BEGIN_PRESENT|CALL_END_PRESENT|GUARD_TIME_PRESENT;
  r.stamp_sec=-1;r.stamp_nanosec=1000000000U;
  r.rmw_source_ns=1796068882923847280LL;r.rmw_received_ns=1796068882923877080LL;
  r.publication_sequence=UINT64_MAX;r.reception_sequence=UINT64_MAX;
  r.gid_size=16;for(unsigned i=0;i<16;++i) {r.gid[i]=static_cast<std::uint8_t>(i+1);}
  r.sync_episode=3;r.sync_recoveries=2;
  r.snapshots[0]={1000000000LL,2000000000LL,2000000000LL,8,15};
  return r;
}
int main(int argc,char ** argv) {
  if(argc!=3) {return 99;}const std::string mode=argv[1];
  Config c;c.directory=argv[2];c.run_id=std::string(32,'a');c.source_commit=std::string(40,'b');
  c.image_id="sha256:"+std::string(64,'c');c.host_boot_id="12345678-1234-1234-1234-123456789abc";
  c.rmw_implementation="rmw_fastrtps_cpp";c.started_monotonic_ns=1000000000;c.process_id=::getpid();
  c.capacity_records=64;
  if(mode=="full"||mode=="blocked"||mode=="noalloc") {c.capacity_records=2;c.test_writer_paused=true;}
  if(mode=="cap") {c.max_bytes=stream_offset+3*record_bytes;}
  if(mode=="partial") {c.test_fail_after_worker_bytes=record_bytes+100;}
  if(mode=="writer_error") {c.test_fail_after_worker_bytes=0;}
  const bool limit_file_growth = mode=="kernel_error" || mode=="kernel_signal" || mode=="fault_after_growth_error";
  if(limit_file_growth || mode=="stop_boundary") {c.test_writer_paused=true;}
  if(mode=="partial_fault") {c.test_fail_after_worker_bytes=100;c.test_writer_paused=true;}
  if(mode=="bad_boot") {c.host_boot_id="invalid";}
  if(mode=="bad_cap") {c.max_bytes=256ULL*1024*1024+1;}
  try {
    if(mode=="lifetime") {
      auto trace=std::make_unique<Trace>(c);
      for(int i=0;i<16;++i) {trace->capture(record(i));}
      trace.reset(); // Only stop request; writer owns storage/fds after this.
      struct stat info{};
      const auto path=c.directory+"/temporal_trace.bin";
      for(int i=0;i<2000;++i) {
        if(::stat(path.c_str(),&info)==0&&static_cast<std::uint64_t>(info.st_size)>=stream_offset+17*record_bytes) {return 0;}
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
      return 40;
    }
    Trace trace(c);
    if(mode=="stop_boundary") {
      trace.capture(record(0));
      trace.request_stop();
      auto late=record(1);
      late.state_after=State::FAULT;
      if(trace.capture(late)!=0 || trace.first_fault(late)!=0) {return 51;}
      trace.test_pause_writer(false);
      return wait_closed(trace)?0:52;
    }
    if(limit_file_growth) {
      ::signal(SIGXFSZ,mode=="kernel_signal"?SIG_DFL:SIG_IGN);
      const struct rlimit bound{stream_offset,stream_offset};
      if(::setrlimit(RLIMIT_FSIZE,&bound)!=0) {return 47;}
      trace.test_pause_writer(false);
    }
    if(mode=="fault_after_growth_error") {
      trace.capture(record(0));
      for(int i=0;i<2000&&trace.status().writer_error==WriterError::NONE;++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
      if(trace.status().writer_error!=WriterError::WRITE) {return 48;}
      auto fault=record(1);
      fault.state_after=State::FAULT;
      copy_reason(fault,"AFTER_GROWTH_ERROR",18);
      trace.first_fault(fault);
      trace.request_stop();
      for(int i=0;i<2000&&!trace.status().first_fault_persisted;++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
      const auto status=trace.status();
      const bool preserved=status.first_fault_persisted && !status.clean_close && status.writer_error==WriterError::WRITE;
      return preserved?0:49;
    }
    if(mode=="exclusive") {try {Trace second(c);} catch(const std::exception &) {trace.request_stop();return wait_closed(trace)?0:41;}return 42;}
    if(mode=="blocked"||mode=="noalloc") {
      allocations_forbidden=true;
      for(int i=0;i<100000;++i) {trace.capture(record(i));}
      auto r=record(0);copy_reason(r,"FIRST",5);trace.first_fault(r);trace.request_stop();
      allocations_forbidden=false;
      const auto s=trace.status();
      std::cout<<s.records_attempted<<" "<<s.records_dropped<<" "<<s.first_fault_seq<<"\n";
      return 0; // Destructor cannot wait for the deliberately blocked writer.
    }
    if(mode=="kill") {
      for(int i=0;i<16;++i) {trace.capture(record(i));}
      for(int i=0;i<2000&&trace.status().records_committed<16;++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
      std::cout<<"READY"<<std::endl;
      while(true) {::pause();}
    }
    const int count=mode=="full"?10:mode=="cap"?8:mode=="partial"?3:mode=="writer_error"?4:16;
    for(int i=0;i<count;++i) {trace.capture(record(i));}
    if(mode=="full"||mode=="cap"||mode=="fault"||mode=="partial_fault") {
      auto r=record(19);r.state_after=State::FAULT;copy_reason(r,"IMMUTABLE_FIRST",15);
      const auto seq=trace.first_fault(r);copy_reason(r,"SECOND_MUST_NOT_REPLACE",23);
      if(trace.first_fault(r)!=seq) {return 43;}
    }
    if(mode=="truncated_reason") {
      auto r=record(20);const std::string reason(300,'X');copy_reason(r,reason);trace.capture(r);
    }
    if(mode=="full"||mode=="partial_fault") {trace.test_pause_writer(false);}
    trace.request_stop();
    if(mode=="writer_error"||mode=="partial"||mode=="kernel_error"||mode=="partial_fault") {
      for(int i=0;i<2000&&trace.status().writer_error==WriterError::NONE;++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
      const auto s=trace.status();std::cout<<static_cast<unsigned>(s.writer_error)<<" "<<s.clean_close<<"\n";
      return s.writer_error==WriterError::WRITE&&!s.clean_close?0:44;
    }
    if(!wait_closed(trace)) {return 45;}
    if(trace.capture(record(55))!=0) {return 46;}
    return 0;
  } catch(const std::exception &) {
    if(mode=="bad_boot"||mode=="bad_cap"||mode=="symlink_file"||mode=="symlink_dir"||mode=="low_inherited_limit") {return 0;}
    return 50;
  }
}
'''


def u32(block, offset):
    return struct.unpack_from('<I', block, offset)[0]


def u64(block, offset):
    return struct.unpack_from('<Q', block, offset)[0]


def decode_record(block):
    if len(block) != RECORD or block[:8] != b'N2TRREC1':
        raise ValueError('incomplete record')
    if u32(block, 764) != 0xC04D17ED or u32(block, 760) != zlib.crc32(block[:760]):
        raise ValueError('record integrity failed')
    return {'kind': u32(block, 12), 'seq': u64(block, 16), 'attempted': u64(block, 304),
            'dropped': u64(block, 312), 'committed': u64(block, 320),
            'first': u64(block, 328), 'last': u64(block, 336),
            'writer_error': u32(block, 344), 'status': u32(block, 348),
            'reason': block[360:360 + u32(block, 352)], 'raw': block}


class TraceBackendTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        compiler = shutil.which('g++')
        if compiler is None:
            raise RuntimeError('g++ is required for real trace-backend regressions')
        cls.compile_directory = tempfile.TemporaryDirectory()
        cls.addClassCleanup(cls.compile_directory.cleanup)
        source = Path(cls.compile_directory.name) / 'backend.cpp'
        cls.binary = source.with_suffix('')
        source.write_text(CPP)
        subprocess.run([compiler, '-std=c++17', '-O2', '-Wall', '-Wextra', '-Werror', '-pedantic', '-pthread',
                        '-I', str(ROOT / 'tools/auto_tuning/commissioning_adapter'), str(source), '-o', str(cls.binary)],
                       check=True, capture_output=True, text=True)

    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.directory = Path(self.temporary.name)

    def run_case(self, mode, directory=None):
        return subprocess.run([str(self.binary), mode, str(directory or self.directory)],
                              check=True, capture_output=True, text=True, timeout=5)

    def read(self):
        data = (self.directory / 'temporal_trace.bin').read_bytes()
        self.assertEqual(data[:8], b'N2TRACE1')
        self.assertEqual(u32(data, 504), zlib.crc32(data[:504]))
        self.assertEqual(u32(data, 508), 0x48445231)
        self.assertEqual(u32(data, 12), HEADER)
        self.assertEqual(u32(data, 16), RECORD)
        reserved = data[HEADER:START]
        fault = decode_record(reserved) if any(reserved) else None
        rows = [decode_record(data[offset:offset + RECORD]) for offset in range(START, len(data), RECORD)]
        return data, fault, rows

    def test_complete_stream_checksums_sequences_and_footer(self):
        self.run_case('normal')
        data, fault, rows = self.read()
        self.assertIsNone(fault)
        self.assertEqual([row['seq'] for row in rows[:-1]], list(range(1, 17)))
        footer = rows[-1]
        self.assertEqual((footer['kind'], footer['seq']), (11, 0))
        self.assertEqual((footer['attempted'], footer['committed'], footer['dropped']), (16, 16, 0))
        self.assertEqual(footer['status'], 8)
        self.assertLessEqual(len(data), u64(data, 24))

    def test_first_fault_is_immutable_and_physically_separate(self):
        self.run_case('fault')
        _, fault, rows = self.read()
        self.assertEqual(fault['kind'], 9)
        self.assertEqual(fault['seq'], 17)
        self.assertEqual(fault['reason'], b'IMMUTABLE_FIRST')
        self.assertEqual(rows[-1]['attempted'], 17)
        self.assertEqual(rows[-1]['status'], 8 | 16 | 32)
        self.assertEqual(rows[-1]['last'], 17)

    def test_stop_boundary_rejects_new_events_and_fault_while_writer_has_backlog(self):
        self.run_case('stop_boundary')
        _, fault, rows = self.read()
        self.assertIsNone(fault)
        self.assertEqual([row['seq'] for row in rows[:-1]], [1])
        self.assertEqual((rows[-1]['attempted'], rows[-1]['committed'], rows[-1]['dropped']), (1, 1, 0))

    def test_full_ring_drops_regular_events_but_reserves_first_fault(self):
        self.run_case('full')
        _, fault, rows = self.read()
        self.assertEqual(fault['seq'], 11)
        self.assertEqual([row['seq'] for row in rows[:-1]], [1, 2])
        footer = rows[-1]
        self.assertEqual((footer['attempted'], footer['committed'], footer['dropped']), (11, 2, 8))
        self.assertEqual(footer['status'], 1 | 8 | 16 | 32)

    def test_bounded_file_retains_fault_and_error_footer(self):
        self.run_case('cap')
        data, fault, rows = self.read()
        self.assertEqual(len(data), START + 3 * RECORD)
        self.assertEqual(fault['seq'], 9)
        footer = rows[-1]
        self.assertEqual((footer['committed'], footer['dropped']), (2, 6))
        self.assertEqual(footer['writer_error'], 2)
        self.assertTrue(footer['status'] & 2)
        self.assertTrue(footer['status'] & 4)

    def test_blocked_writer_cannot_delay_destructor_until_flush(self):
        started = time.monotonic()
        result = self.run_case('blocked')
        self.assertLess(time.monotonic() - started, 2.)
        self.assertEqual(result.stdout.strip(), '100001 99998 100001')
        self.assertEqual((self.directory / 'temporal_trace.bin').stat().st_size, START)

    def test_capture_and_first_fault_allocate_nothing_on_producer_thread(self):
        self.run_case('noalloc')

    def test_writer_error_is_not_reported_as_clean_close(self):
        result = self.run_case('writer_error')
        self.assertEqual(result.stdout.strip(), '1 0')
        _, fault, rows = self.read()
        self.assertIsNone(fault)
        self.assertEqual(rows, [])

    def test_kernel_errno_failure_is_reported_when_signal_ignored_by_test_child(self):
        result = self.run_case('kernel_error')
        self.assertEqual(result.stdout.strip(), '1 0')
        _, _, rows = self.read()
        self.assertEqual(rows, [])

    def test_default_file_size_signal_can_terminate_process_without_clean_footer(self):
        result = subprocess.run([str(self.binary), 'kernel_signal', str(self.directory)],
                                capture_output=True, text=True, timeout=5)
        self.assertEqual(result.returncode, -signal.SIGXFSZ)
        _, _, rows = self.read()
        self.assertEqual(rows, [])

    def test_preallocated_first_fault_slot_still_writable_after_stream_growth_error(self):
        self.run_case('fault_after_growth_error')
        data, fault, rows = self.read()
        self.assertEqual(len(data), START)
        self.assertEqual((fault['kind'], fault['seq'], fault['reason']), (9, 2, b'AFTER_GROWTH_ERROR'))
        self.assertEqual(rows, [])

    def test_first_fault_reservation_does_not_claim_survival_of_partial_write(self):
        self.run_case('partial_fault')
        data = (self.directory / 'temporal_trace.bin').read_bytes()
        self.assertEqual(len(data), START)
        self.assertNotEqual(data[HEADER:HEADER + 100], bytes(100))
        with self.assertRaises(ValueError):
            decode_record(data[HEADER:START])

    def test_partial_record_retains_prefix_but_has_no_false_footer(self):
        self.run_case('partial')
        data = (self.directory / 'temporal_trace.bin').read_bytes()
        self.assertEqual(len(data), START + RECORD + 100)
        self.assertEqual(decode_record(data[START:START + RECORD])['seq'], 1)
        with self.assertRaises(ValueError):
            decode_record(data[START + RECORD:])

    def test_sigkill_preserves_only_written_prefix_without_clean_close(self):
        process = subprocess.Popen([str(self.binary), 'kill', str(self.directory)], stdout=subprocess.PIPE, text=True)
        self.addCleanup(lambda: process.kill() if process.poll() is None else None)
        self.addCleanup(process.stdout.close)
        ready, _, _ = select.select([process.stdout], [], [], 4.)
        self.assertTrue(ready)
        self.assertEqual(process.stdout.readline().strip(), 'READY')
        process.send_signal(signal.SIGKILL)
        self.assertEqual(process.wait(timeout=3), -signal.SIGKILL)
        _, _, rows = self.read()
        self.assertEqual(len(rows), 16)
        self.assertTrue(all(row['kind'] != 11 for row in rows))

    def test_shared_writer_lifetime_outlives_trace_object(self):
        self.run_case('lifetime')
        _, _, rows = self.read()
        self.assertEqual(rows[-1]['kind'], 11)
        self.assertEqual(rows[-1]['committed'], 16)

    def test_raw_invalid_stamp_epoch_metadata_and_gid_size_survive_exactly(self):
        self.run_case('normal')
        data, _, rows = self.read()
        record = rows[0]['raw']
        self.assertEqual(struct.unpack_from('<i', record, 112)[0], -1)
        self.assertEqual(u32(record, 116), 1_000_000_000)
        self.assertEqual(struct.unpack_from('<q', record, 80)[0], 1796068882923847280)
        self.assertEqual(u64(record, 96), 2**64 - 1)
        self.assertEqual(u32(record, 148), 0)
        self.assertEqual(u32(record, 356), 16)
        self.assertEqual(record[152:168], bytes(range(1, 17)))
        self.assertEqual(u64(record, 488), 2)
        self.assertGreater(u64(data, 40), 0)

    def test_reason_truncation_is_explicit(self):
        self.run_case('truncated_reason')
        _, _, rows = self.read()
        row = rows[-2]
        self.assertEqual(len(row['reason']), 128)
        self.assertTrue(u32(row['raw'], 140) & 512)

    def test_exclusive_create_preserves_original_file(self):
        self.run_case('exclusive')
        _, _, rows = self.read()
        self.assertEqual(rows[-1]['attempted'], 0)

    def test_private_file_mode_and_directory_owner_preserved(self):
        self.run_case('normal')
        file = (self.directory / 'temporal_trace.bin').stat()
        directory = self.directory.stat()
        self.assertEqual(stat.S_IMODE(file.st_mode), 0o600)
        self.assertEqual((file.st_uid, file.st_gid), (directory.st_uid, directory.st_gid))

    def test_symlink_file_and_directory_are_rejected(self):
        original = self.directory / 'original'
        original.write_text('preserve')
        (self.directory / 'temporal_trace.bin').symlink_to(original)
        self.run_case('symlink_file')
        self.assertEqual(original.read_text(), 'preserve')
        link = self.directory / 'link'
        link.symlink_to(self.directory, target_is_directory=True)
        self.run_case('symlink_dir', link)

    def test_ancestor_symlink_cannot_redirect_trace_creation(self):
        real = self.directory / 'real'
        real.mkdir()
        child = real / 'child'
        child.mkdir()
        alias = self.directory / 'alias'
        alias.symlink_to(real, target_is_directory=True)
        self.run_case('symlink_dir', alias / 'child')
        self.assertFalse((child / 'temporal_trace.bin').exists())

    def test_invalid_boot_and_excessive_capacity_fail_before_capture(self):
        for mode in ('bad_boot', 'bad_cap'):
            with self.subTest(mode=mode):
                self.run_case(mode)
                self.assertFalse((self.directory / 'temporal_trace.bin').exists())

    def test_inherited_low_file_size_limit_rejected_before_file_creation(self):
        # Only this fresh synthetic subprocess receives the lowered soft limit.
        # No signal mask or parent-process resource limit is changed.
        def inherited_limit():
            resource.setrlimit(resource.RLIMIT_FSIZE, (2048, 2048))
        subprocess.run([str(self.binary), 'low_inherited_limit', str(self.directory)],
                       check=True, capture_output=True, timeout=5, preexec_fn=inherited_limit)
        self.assertFalse((self.directory / 'temporal_trace.bin').exists())

    def test_checksum_detects_corruption_in_snapshot_and_footer(self):
        self.run_case('normal')
        data, _, rows = self.read()
        for original, offset in ((rows[0]['raw'], 200), (rows[-1]['raw'], 304)):
            corrupt = bytearray(original)
            corrupt[offset] ^= 1
            with self.assertRaises(ValueError):
                decode_record(bytes(corrupt))


if __name__ == '__main__':
    unittest.main()
