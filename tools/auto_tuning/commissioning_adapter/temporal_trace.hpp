// Bounded diagnostic trace only. No values from this backend may control Guard.
#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <type_traits>
#include <vector>
#include <fcntl.h>
#include <pthread.h>
#include <sys/resource.h>
#include <sys/stat.h>
#include <unistd.h>

namespace commissioning::trace
{
constexpr std::size_t header_bytes = 512, record_bytes = 768;
constexpr std::size_t first_fault_offset = header_bytes;
constexpr std::size_t stream_offset = header_bytes + record_bytes;
constexpr std::uint32_t version = 1, header_marker = 0x48445231, record_marker = 0xC04D17ED;
constexpr std::uint64_t worker_poll_ns = 1000000;

enum class Kind : std::uint32_t {
  CALLBACK=1, GUARD_CALL=2, SPIN=3, GRAPH=4, LEASE=5, EVIDENCE=6,
  HEARTBEAT=7, SYNC_PENDING=8, FIRST_FAULT=9, TERMINAL=10, FOOTER=11
};
enum class Topic : std::uint32_t {
  NONE=0, CLOCK=1, ODOM=2, JOINTS=3, INPUT=4, QNAV2=5, QBEHAVIOR=6, QCMDVEL=7, QCMDVELNAV=8
};
enum class Origin : std::uint32_t {
  UNKNOWN=0, CALLBACK=1, OBSERVE_CLOCK=2, OBSERVE_ODOM=3, OBSERVE_JOINTS=4,
  COMMAND=5, FAULT_INVALID_ODOM=6, FAULT_JOINTS=7, QUARANTINE=8,
  GRAPH_QUERY_INPUT=9, GRAPH_QUERY_OUTPUT=10, GRAPH_QUERY_SUBSCRIBER=11,
  GRAPH_ASSESS=12, GRAPH_OBSERVE=13, GRAPH_FAULT=14, POLL=15, LEASE=16,
  HEARTBEAT=17, EVIDENCE=18, SPIN=19, CONTEXT_STOP=20, EXCEPTION=21
};
enum class Phase : std::uint32_t {INSTANT=0, BEGIN=1, END=2, TRANSITION=3};
enum class State : std::uint32_t {UNKNOWN=0, ARMING=1, ARMED=2, READY_READ_ONLY=3, FAULT=4};
enum Flags : std::uint32_t {
  STAMP_PRESENT=1, STAMP_VALID=2, GID_PRESENT=4, RMW_SOURCE_PRESENT=8,
  RMW_RECEIVED_PRESENT=16, PUBSEQ_PRESENT=32, RECSEQ_PRESENT=64,
  MOTION_COMMITTED=128, CLOCK_SYNC_PENDING=256, REASON_TRUNCATED=512,
  GUARD_TIME_PRESENT=1024, CALL_BEGIN_PRESENT=2048, CALL_END_PRESENT=4096,
  FROM_INTRA_PROCESS=8192, INTRA_PROCESS_AVAILABLE=16384, GID_TRUNCATED=32768
};
enum SnapshotFlags : std::uint32_t {
  SNAPSHOT_STAMP_PRESENT=1, SNAPSHOT_STAMP_VALID=2,
  SNAPSHOT_RECEIVED_PRESENT=4, SNAPSHOT_PROGRESSED_PRESENT=8
};
enum MetadataSupport : std::uint32_t {
  METADATA_SOURCE=1, METADATA_RECEIVED=2, METADATA_PUBSEQ=4,
  METADATA_RECSEQ=8, METADATA_GID=16
};
enum StatusFlags : std::uint32_t {
  OVERFLOW=1, FILE_CAP=2, WRITER_ERROR=4, CLEAN_CLOSE=8,
  FIRST_FAULT_CAPTURED=16, FIRST_FAULT_PERSISTED=32
};
enum class WriterError : std::uint32_t {NONE=0, WRITE=1, FILE_LIMIT=2, INTERNAL=3};

struct Snapshot {
  std::int64_t stamp_ns=0, received_ns=0, progressed_ns=0;
  std::uint64_t generation=0;
  std::uint32_t flags=0;
};
struct Record {
  Kind kind=Kind::CALLBACK;
  std::uint64_t seq=0, cycle_seq=0, callback_seq=0, topic_seq=0;
  std::int64_t monotonic_ns=0, call_begin_ns=0, call_end_ns=0, guard_observation_ns=0;
  std::int64_t rmw_source_ns=0, rmw_received_ns=0;
  std::uint64_t publication_sequence=0, reception_sequence=0;
  std::int32_t stamp_sec=0;
  std::uint32_t stamp_nanosec=0;
  Origin origin=Origin::UNKNOWN;
  Topic topic=Topic::NONE;
  Phase phase=Phase::INSTANT;
  State state_before=State::UNKNOWN, state_after=State::UNKNOWN;
  std::uint32_t flags=0, metadata_support=0, rmw_clock_domain=0;
  std::array<std::uint8_t,24> gid{};
  std::array<Snapshot,3> snapshots{};
  std::uint64_t sync_episode=0;
  std::uint64_t records_attempted=0, records_dropped=0, records_committed=0;
  std::uint64_t first_retained_seq=0, last_retained_seq=0;
  WriterError writer_error=WriterError::NONE;
  std::uint32_t status_flags=0, reason_size=0, gid_size=0;
  std::array<char,128> reason{};
  std::uint64_t sync_recoveries=0;
};
static_assert(std::is_trivially_copyable<Record>::value, "Capture records must be fixed POD values");

inline void copy_reason(Record & record, const char * text, std::size_t size) noexcept
{
  record.reason.fill(0);
  record.flags&=~static_cast<std::uint32_t>(REASON_TRUNCATED);
  record.reason_size=static_cast<std::uint32_t>(std::min(size,record.reason.size()));
  if (record.reason_size && text) {std::memcpy(record.reason.data(),text,record.reason_size);}
  if (size>record.reason.size()) {record.flags|=REASON_TRUNCATED;}
}
inline void copy_reason(Record & record, const std::string & text) noexcept
{copy_reason(record,text.data(),text.size());}

struct Config {
  std::string directory, run_id, source_commit, image_id, host_boot_id, rmw_implementation;
  std::int64_t started_monotonic_ns=0;
  std::uint64_t process_id=0;
  std::uint32_t capacity_records=8192;
  std::uint64_t max_bytes=256ULL*1024*1024;
#ifdef COMMISSIONING_TRACE_TESTING
  bool test_writer_paused=false;
  std::int64_t test_fail_after_worker_bytes=-1;
#endif
};
struct Status {
  std::uint64_t records_attempted=0, records_dropped=0, records_committed=0;
  std::uint64_t first_fault_seq=0;
  WriterError writer_error=WriterError::NONE;
  bool overflow=false, file_cap=false, first_fault_persisted=false;
  bool stop_requested=false, clean_close=false;
};

class Trace
{
public:
  // Exactly one producer thread owns capture/first_fault/request_stop. Status
  // may be sampled elsewhere, but is not a coherent live-state transaction.
  // Destruction never joins, flushes, or waits for diagnostic persistence.
  explicit Trace(const Config & config);
  ~Trace() noexcept;
  Trace(const Trace &)=delete;
  Trace & operator=(const Trace &)=delete;
  Trace(Trace &&)=delete;
  Trace & operator=(Trace &&)=delete;
  std::uint64_t capture(Record record) noexcept;
  std::uint64_t first_fault(Record record) noexcept;
  void request_stop() noexcept;
  Status status() const noexcept;
#ifdef COMMISSIONING_TRACE_TESTING
  void test_pause_writer(bool paused) noexcept;
#endif
private:
  struct Shared;
  std::shared_ptr<Shared> shared_;
  Shared * state_=nullptr;
  static void writer(std::shared_ptr<Shared> state) noexcept;
  static void * writer_entry(void * holder) noexcept;
};

// Implementation below deliberately serializes fixed wire offsets instead of
// writing native structs (padding, host endian and bool representations differ).
namespace detail
{
inline std::uint32_t crc32(const std::uint8_t * data,std::size_t size) noexcept
{
  std::uint32_t crc=0xffffffffU;
  for(std::size_t n=0;n<size;++n) {
    crc^=data[n];
    for(unsigned bit=0;bit<8;++bit) {crc=(crc>>1)^((0U-(crc&1U))&0xedb88320U);}
  }
  return ~crc;
}
template<std::size_t N> inline void u32(std::array<std::uint8_t,N> & out,std::size_t at,std::uint32_t v) noexcept
{for(unsigned n=0;n<4;++n) {out[at+n]=static_cast<std::uint8_t>(v>>(8*n));}}
template<std::size_t N> inline void u64(std::array<std::uint8_t,N> & out,std::size_t at,std::uint64_t v) noexcept
{for(unsigned n=0;n<8;++n) {out[at+n]=static_cast<std::uint8_t>(v>>(8*n));}}
inline std::array<std::uint8_t,record_bytes> encode(const Record & r) noexcept
{
  std::array<std::uint8_t,record_bytes> b{};
  std::memcpy(b.data(),"N2TRREC1",8);u32(b,8,version);u32(b,12,static_cast<std::uint32_t>(r.kind));
  u64(b,16,r.seq);u64(b,24,r.cycle_seq);u64(b,32,r.callback_seq);u64(b,40,r.topic_seq);
  u64(b,48,r.monotonic_ns);u64(b,56,r.call_begin_ns);u64(b,64,r.call_end_ns);u64(b,72,r.guard_observation_ns);
  u64(b,80,r.rmw_source_ns);u64(b,88,r.rmw_received_ns);u64(b,96,r.publication_sequence);u64(b,104,r.reception_sequence);
  u32(b,112,static_cast<std::uint32_t>(r.stamp_sec));u32(b,116,r.stamp_nanosec);
  u32(b,120,static_cast<std::uint32_t>(r.origin));u32(b,124,static_cast<std::uint32_t>(r.topic));
  u32(b,128,static_cast<std::uint32_t>(r.phase));u32(b,132,static_cast<std::uint32_t>(r.state_before));
  u32(b,136,static_cast<std::uint32_t>(r.state_after));u32(b,140,r.flags);u32(b,144,r.metadata_support);u32(b,148,r.rmw_clock_domain);
  std::memcpy(b.data()+152,r.gid.data(),r.gid.size());
  for(std::size_t n=0;n<3;++n) {
    const auto at=176+40*n;const auto & s=r.snapshots[n];
    u64(b,at,s.stamp_ns);u64(b,at+8,s.received_ns);u64(b,at+16,s.progressed_ns);
    u64(b,at+24,s.generation);u32(b,at+32,s.flags);
  }
  u64(b,296,r.sync_episode);u64(b,304,r.records_attempted);u64(b,312,r.records_dropped);u64(b,320,r.records_committed);
  u64(b,328,r.first_retained_seq);u64(b,336,r.last_retained_seq);u32(b,344,static_cast<std::uint32_t>(r.writer_error));
  u32(b,348,r.status_flags);u32(b,352,r.reason_size);u32(b,356,r.gid_size);
  std::memcpy(b.data()+360,r.reason.data(),r.reason.size());u64(b,488,r.sync_recoveries);
  u32(b,760,crc32(b.data(),760));u32(b,764,record_marker);return b;
}
inline bool hex(const std::string & value,std::size_t size) noexcept
{
  return value.size()==size && std::all_of(value.begin(),value.end(),[](char c) {
    return (c>='0'&&c<='9')||(c>='a'&&c<='f');});
}
inline bool boot_uuid(const std::string & value) noexcept
{
  if(value.empty()) {return true;}
  if(value.size()!=36) {return false;}
  for(std::size_t n=0;n<value.size();++n) {
    if(n==8||n==13||n==18||n==23) {if(value[n]!='-') {return false;}}
    else if(!((value[n]>='0'&&value[n]<='9')||(value[n]>='a'&&value[n]<='f'))) {return false;}
  }
  return true;
}
inline int open_directory(const std::string & path)
{
  // Resolve each component relative to an already-open directory. O_NOFOLLOW
  // on only the final directory would still permit an ancestor symlink.
  if(path.empty()||path.front()!='/'||path.size()>4096||path.find('\0')!=std::string::npos) {
    throw std::invalid_argument("Absolute bounded evidence directory required");
  }
  int directory=::open("/",O_RDONLY|O_DIRECTORY|O_NOFOLLOW);
  if(directory<0) {throw std::runtime_error("Cannot open root directory for temporal trace");}
  try {
    for(std::size_t start=1;start<path.size();) {
      auto end=path.find('/',start);if(end==std::string::npos) {end=path.size();}
      const auto component=path.substr(start,end-start);start=end+1;
      if(component.empty()) {continue;}
      if(component=="."||component==".."||component.size()>255) {
        throw std::invalid_argument("Unsafe temporal trace directory component");
      }
      const int next=::openat(directory,component.c_str(),O_RDONLY|O_DIRECTORY|O_NOFOLLOW);
      if(next<0) {throw std::runtime_error("Temporal trace directory component unavailable or symlinked");}
      ::close(directory);directory=next;
    }
  } catch(...) {::close(directory);throw;}
  return directory;
}
inline void initial_write(int fd,const std::uint8_t * data,std::size_t size,std::uint64_t offset)
{
  std::size_t done=0;
  while(done<size) {
    const auto n=::pwrite(fd,data+done,size-done,static_cast<off_t>(offset+done));
    if(n<0&&errno==EINTR) {continue;}
    if(n<=0) {throw std::runtime_error("Cannot initialize exclusive temporal trace");}
    done+=static_cast<std::size_t>(n);
  }
}
}  // namespace detail

struct Trace::Shared
{
  explicit Shared(std::size_t capacity):ring(capacity) {}
  ~Shared() {if(fd>=0) {::close(fd);} if(directory_fd>=0) {::close(directory_fd);}}
  std::vector<Record> ring;
  Record first_fault_record{};
  int fd=-1,directory_fd=-1;
  std::uint64_t max_bytes=0;
  std::atomic<std::uint64_t> head{0},tail{0},attempted{0},dropped{0},committed{0},fault_seq{0};
  std::atomic<std::uint32_t> error{0};
  std::atomic<bool> stop{false},overflow{false},cap{false},fault_ready{false},fault_written{false},closed{false};
#ifdef COMMISSIONING_TRACE_TESTING
  std::atomic<bool> test_paused{false};
  std::int64_t test_remaining=-1;  // Worker-only after construction.
#endif
};

inline Trace::Trace(const Config & config)
{
  if(!detail::hex(config.run_id,32)||config.directory.empty()||config.directory.front()!='/'||
    (!config.source_commit.empty()&&!detail::hex(config.source_commit,40))||!detail::boot_uuid(config.host_boot_id)||
    config.rmw_implementation.size()>63||config.started_monotonic_ns<0||
    config.capacity_records<2||config.capacity_records>65536||
    config.max_bytes<stream_offset+record_bytes||config.max_bytes>256ULL*1024*1024) {
    throw std::invalid_argument("Invalid bounded temporal trace configuration");
  }
  std::string image=config.image_id;
  if(image.compare(0,7,"sha256:")==0) {image.erase(0,7);}
  if(!image.empty()&&!detail::hex(image,64)) {throw std::invalid_argument("Invalid trace image identity");}
  struct rlimit file_limit{};
  if(::getrlimit(RLIMIT_FSIZE,&file_limit)!=0) {throw std::runtime_error("Cannot inspect diagnostic file-size limit");}
  if(file_limit.rlim_cur!=RLIM_INFINITY&&file_limit.rlim_cur<config.max_bytes) {
    throw std::runtime_error("Diagnostic file cap exceeds inherited file-size limit");
  }
  // This startup check does not mask SIGXFSZ or other process signals. A limit
  // lowered later or another fatal OS event can still kill the adapter; the
  // existing independent supervisor remains mandatory for containment.
  auto shared=std::make_shared<Shared>(config.capacity_records);
  if(!shared->head.is_lock_free()||!shared->tail.is_lock_free()||!shared->attempted.is_lock_free()||
    !shared->error.is_lock_free()||!shared->stop.is_lock_free()) {
    throw std::runtime_error("Temporal capture requires lock-free atomics");
  }
  shared->max_bytes=config.max_bytes;
#ifdef COMMISSIONING_TRACE_TESTING
  shared->test_paused.store(config.test_writer_paused);
  shared->test_remaining=config.test_fail_after_worker_bytes;
#endif
  shared->directory_fd=detail::open_directory(config.directory);
  struct stat owner{};
  if(shared->directory_fd<0||::fstat(shared->directory_fd,&owner)!=0) {
    throw std::runtime_error("Temporal trace requires an existing real evidence directory");
  }
  shared->fd=::openat(shared->directory_fd,"temporal_trace.bin",O_WRONLY|O_CREAT|O_EXCL|O_NOFOLLOW,0600);
  if(shared->fd<0) {throw std::runtime_error("Cannot create fresh temporal trace file");}
  struct stat file{};
  if(::fstat(shared->fd,&file)!=0||
    ((file.st_uid!=owner.st_uid||file.st_gid!=owner.st_gid)&&::fchown(shared->fd,owner.st_uid,owner.st_gid)!=0)||
    ::fchmod(shared->fd,0600)!=0) {throw std::runtime_error("Cannot preserve temporal trace ownership");}
  std::array<std::uint8_t,header_bytes> header{};
  std::memcpy(header.data(),"N2TRACE1",8);detail::u32(header,8,version);detail::u32(header,12,header_bytes);
  detail::u32(header,16,record_bytes);detail::u32(header,20,config.capacity_records);detail::u64(header,24,config.max_bytes);
  detail::u64(header,32,config.started_monotonic_ns);
  detail::u64(header,40,config.process_id?config.process_id:static_cast<std::uint64_t>(::getpid()));
  std::memcpy(header.data()+48,config.run_id.data(),32);
  std::memcpy(header.data()+80,config.source_commit.data(),config.source_commit.size());
  std::memcpy(header.data()+120,image.data(),image.size());
  std::memcpy(header.data()+184,config.host_boot_id.data(),config.host_boot_id.size());
  detail::u32(header,220,1);detail::u32(header,224,1);
  detail::u32(header,228,(!config.source_commit.empty()?1U:0U)|(!image.empty()?2U:0U)|(!config.host_boot_id.empty()?4U:0U));
  std::memcpy(header.data()+232,config.rmw_implementation.data(),config.rmw_implementation.size());
  detail::u64(header,296,worker_poll_ns);detail::u32(header,504,detail::crc32(header.data(),504));detail::u32(header,508,header_marker);
  detail::initial_write(shared->fd,header.data(),header.size(),0);
  std::array<std::uint8_t,record_bytes> reserved{};
  detail::initial_write(shared->fd,reserved.data(),reserved.size(),first_fault_offset);
  shared_=shared;state_=shared.get();
  // Detached at creation: there is no joinable std::thread temporary whose
  // destructor could terminate the process if a later detach call failed.
  pthread_attr_t attributes;
  if(::pthread_attr_init(&attributes)!=0) {throw std::runtime_error("Cannot initialize diagnostic writer attributes");}
  if(::pthread_attr_setdetachstate(&attributes,PTHREAD_CREATE_DETACHED)!=0) {
    ::pthread_attr_destroy(&attributes);throw std::runtime_error("Cannot request detached diagnostic writer");
  }
  std::unique_ptr<std::shared_ptr<Shared>> holder;
  try {holder=std::make_unique<std::shared_ptr<Shared>>(shared);}
  catch(...) {::pthread_attr_destroy(&attributes);throw;}
  pthread_t thread;
  const int started=::pthread_create(&thread,&attributes,&Trace::writer_entry,holder.get());
  ::pthread_attr_destroy(&attributes);
  if(started!=0) {throw std::runtime_error("Cannot start detached temporal trace writer");}
  (void)holder.release(); // The worker owns this startup-only holder now.
}

inline void * Trace::writer_entry(void * raw) noexcept
{
  std::unique_ptr<std::shared_ptr<Shared>> holder(static_cast<std::shared_ptr<Shared> *>(raw));
  auto shared=std::move(*holder);holder.reset();writer(std::move(shared));return nullptr;
}

inline Trace::~Trace() noexcept {request_stop();}
inline void Trace::request_stop() noexcept {state_->stop.store(true,std::memory_order_release);}
inline std::uint64_t Trace::capture(Record record) noexcept
{
  auto & s=*state_;
  if(s.stop.load(std::memory_order_relaxed)) {return 0;}
  record.seq=s.attempted.fetch_add(1,std::memory_order_relaxed)+1;
  const auto head=s.head.load(std::memory_order_relaxed),tail=s.tail.load(std::memory_order_acquire);
  if(s.error.load(std::memory_order_relaxed)||head-tail>=s.ring.size()) {
    if(head-tail>=s.ring.size()) {s.overflow.store(true,std::memory_order_relaxed);}
    s.dropped.fetch_add(1,std::memory_order_relaxed);return record.seq;
  }
  s.ring[head%s.ring.size()]=record;
  s.head.store(head+1,std::memory_order_release);return record.seq;
}
inline std::uint64_t Trace::first_fault(Record record) noexcept
{
  auto & s=*state_;
  if(s.fault_ready.load(std::memory_order_relaxed)) {return s.fault_seq.load(std::memory_order_relaxed);}
  if(s.stop.load(std::memory_order_relaxed)) {return 0;}
  record.seq=s.attempted.fetch_add(1,std::memory_order_relaxed)+1;record.kind=Kind::FIRST_FAULT;
  s.first_fault_record=record;s.fault_seq.store(record.seq,std::memory_order_relaxed);
  s.fault_ready.store(true,std::memory_order_release);return record.seq;
}
inline Status Trace::status() const noexcept
{
  const auto & s=*state_;Status r;
  // If closure is observed, this acquire precedes the counter reads and makes
  // the consumer's final counts visible. While false, this is an explicitly
  // nontransactional progress snapshot, never an input to Guard decisions.
  r.clean_close=s.closed.load(std::memory_order_acquire);
  r.records_attempted=s.attempted.load(std::memory_order_relaxed);r.records_dropped=s.dropped.load(std::memory_order_relaxed);
  r.records_committed=s.committed.load(std::memory_order_relaxed);r.first_fault_seq=s.fault_seq.load(std::memory_order_relaxed);
  r.writer_error=static_cast<WriterError>(s.error.load(std::memory_order_relaxed));
  r.overflow=s.overflow.load(std::memory_order_relaxed);r.file_cap=s.cap.load(std::memory_order_relaxed);
  r.first_fault_persisted=s.fault_written.load(std::memory_order_relaxed);
  r.stop_requested=s.stop.load(std::memory_order_relaxed);return r;
}
#ifdef COMMISSIONING_TRACE_TESTING
inline void Trace::test_pause_writer(bool paused) noexcept {state_->test_paused.store(paused,std::memory_order_relaxed);}
#endif

inline void Trace::writer(std::shared_ptr<Shared> shared) noexcept
{
  auto & s=*shared;
  struct CloseInWriter {
    Shared & state;
    ~CloseInWriter() {
      if(state.fd>=0) {::close(state.fd);state.fd=-1;}
      if(state.directory_fd>=0) {::close(state.directory_fd);state.directory_fd=-1;}
    }
  } close_in_writer{s};
  std::uint64_t offset=stream_offset,first=0,last=0;
  auto persist=[&](const Record & record,std::uint64_t where) noexcept {
      const auto bytes=detail::encode(record);std::size_t done=0;
      while(done<bytes.size()) {
        std::size_t count=bytes.size()-done;
#ifdef COMMISSIONING_TRACE_TESTING
        if(s.test_remaining==0) {s.error.store(static_cast<std::uint32_t>(WriterError::WRITE),std::memory_order_relaxed);return false;}
        if(s.test_remaining>0) {count=std::min<std::size_t>(count,static_cast<std::size_t>(s.test_remaining));}
#endif
        const auto n=::pwrite(s.fd,bytes.data()+done,count,static_cast<off_t>(where+done));
        if(n<0&&errno==EINTR) {continue;}
        if(n<=0) {s.error.store(static_cast<std::uint32_t>(WriterError::WRITE),std::memory_order_relaxed);return false;}
        done+=static_cast<std::size_t>(n);
#ifdef COMMISSIONING_TRACE_TESTING
        if(s.test_remaining>0) {s.test_remaining-=n;}
#endif
      }
      return true;
    };
  auto retained=[&](std::uint64_t seq) noexcept {if(first==0||seq<first) {first=seq;} last=std::max(last,seq);};
  try {
    while(true) {
#ifdef COMMISSIONING_TRACE_TESTING
      if(s.test_paused.load(std::memory_order_relaxed)) {
        std::this_thread::sleep_for(std::chrono::nanoseconds(worker_poll_ns));continue;
      }
#endif
      if(s.fault_ready.load(std::memory_order_acquire)&&!s.fault_written.load(std::memory_order_relaxed)&&
        s.error.load(std::memory_order_relaxed)!=static_cast<std::uint32_t>(WriterError::WRITE)) {
        if(persist(s.first_fault_record,first_fault_offset)) {
          retained(s.first_fault_record.seq);s.fault_written.store(true,std::memory_order_relaxed);
        }
      }
      auto tail=s.tail.load(std::memory_order_relaxed);
      const auto head=s.head.load(std::memory_order_acquire);
      if(tail<head) {
        const auto record=s.ring[tail%s.ring.size()];
        bool saved=false;
        if(!s.error.load(std::memory_order_relaxed)) {
          if(offset+2*record_bytes>s.max_bytes) {
            s.cap.store(true,std::memory_order_relaxed);
            s.error.store(static_cast<std::uint32_t>(WriterError::FILE_LIMIT),std::memory_order_relaxed);
          } else if(persist(record,offset)) {
            saved=true;offset+=record_bytes;retained(record.seq);
            s.committed.fetch_add(1,std::memory_order_relaxed);
          }
        }
        if(!saved) {s.dropped.fetch_add(1,std::memory_order_relaxed);}
        s.tail.store(tail+1,std::memory_order_release);continue;
      }
      if(s.stop.load(std::memory_order_acquire)) {
        // Acquire stop after the empty observation, then recheck the producer
        // head: its final event may have preceded stop but followed the earlier
        // head load. Never commit a footer while an event remains queued.
        if(s.tail.load(std::memory_order_relaxed)!=s.head.load(std::memory_order_acquire)) {continue;}
        if(s.fault_ready.load(std::memory_order_acquire)&&!s.fault_written.load(std::memory_order_relaxed)&&
          s.error.load(std::memory_order_relaxed)!=static_cast<std::uint32_t>(WriterError::WRITE)) {continue;}
        if(s.error.load(std::memory_order_relaxed)==static_cast<std::uint32_t>(WriterError::WRITE)) {return;}
        Record footer;footer.kind=Kind::FOOTER;footer.origin=Origin::CONTEXT_STOP;
        footer.records_attempted=s.attempted.load(std::memory_order_relaxed);
        footer.records_dropped=s.dropped.load(std::memory_order_relaxed);
        footer.records_committed=s.committed.load(std::memory_order_relaxed);
        footer.first_retained_seq=first;footer.last_retained_seq=last;
        footer.writer_error=static_cast<WriterError>(s.error.load(std::memory_order_relaxed));
        footer.status_flags=CLEAN_CLOSE|(s.overflow.load()?OVERFLOW:0U)|(s.cap.load()?FILE_CAP:0U)|
          (footer.writer_error!=WriterError::NONE?WRITER_ERROR:0U)|(s.fault_ready.load()?FIRST_FAULT_CAPTURED:0U)|
          (s.fault_written.load()?FIRST_FAULT_PERSISTED:0U);
        if(persist(footer,offset)) {s.closed.store(true,std::memory_order_release);} return;
      }
      std::this_thread::sleep_for(std::chrono::nanoseconds(worker_poll_ns));
    }
  } catch(...) {s.error.store(static_cast<std::uint32_t>(WriterError::INTERNAL),std::memory_order_relaxed);}
}
}  // namespace commissioning::trace
