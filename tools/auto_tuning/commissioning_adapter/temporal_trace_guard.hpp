// Observation-only bridge: never supplies a value used by the commissioning guard.
#pragma once

#include "guard.hpp"
#include "temporal_trace.hpp"

#include <array>
#include <chrono>
#include <cstdint>
#include <limits>
#include <optional>
#include <type_traits>

namespace commissioning::trace
{
// Raw message fields. Availability is independent from numeric value: a zero
// RMW timestamp is preserved, but is not declared a usable time measurement.
struct MessageMetadata
{
  std::int32_t stamp_sec = 0;
  std::uint32_t stamp_nanosec = 0;
  bool stamp_present = false;
  bool stamp_valid = false;
  std::int64_t rmw_source_ns = 0;
  std::int64_t rmw_received_ns = 0;
  std::uint64_t publication_sequence = 0;
  std::uint64_t reception_sequence = 0;
  std::uint32_t metadata_support = 0;
  std::uint32_t rmw_clock_domain = 0;
  std::array<std::uint8_t, 24> publisher_gid{};
  std::uint32_t publisher_gid_size = 0;
  bool from_intra_process = false;
  bool intra_process_available = false;
};

inline std::int64_t wrapper_monotonic_ns() noexcept
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

// Snapshot times are derived from the guard's doubles. They are not substitutes
// for raw sec/nanosec fields and never flow back into any guard call.
inline bool representable_ns(double seconds) noexcept
{
  const long double value = static_cast<long double>(seconds) * 1000000000.L;
  return std::isfinite(seconds) && value > static_cast<long double>(INT64_MIN) + 1.L &&
         value < static_cast<long double>(INT64_MAX) - 1.L;
}

inline std::int64_t observed_ns(double seconds) noexcept
{
  return representable_ns(seconds) ? static_cast<std::int64_t>(
    std::round(static_cast<long double>(seconds) * 1000000000.L)) : 0;
}

template<class Sink = Trace>
class BasicContext
{
public:
  using Clock = std::int64_t (*)() noexcept;
  explicit BasicContext(Sink * sink = nullptr, const commissioning::Guard * guard = nullptr,
    Clock clock = wrapper_monotonic_ns) noexcept
  : sink_(sink), guard_(guard), clock_(clock) {}

  void bind(Sink * sink, const commissioning::Guard * guard) noexcept
  {sink_ = sink; guard_ = guard;}

  bool enabled() const noexcept {return sink_ != nullptr && guard_ != nullptr;}
  // The adapter enters here between executor cycles, with every prior scope
  // closed. A planned cutoff seals only the diagnostic producer. The control
  // loop and independent containment keep their original termination paths.
  void begin_cycle(std::int64_t cutoff_ns = 0) noexcept
  {
    if (!enabled()) {return;}
    if (cutoff_ns > 0) {
      const auto now = clock_();
      if (now >= cutoff_ns) {
        Record end;
        end.kind = Kind::TERMINAL;
        end.origin = Origin::PLANNED_CAPTURE_END;
        end.cycle_seq = cycle_seq_;
        end.monotonic_ns = now;
        snapshot(end);
        end.state_before = end.state_after;
        constexpr char reason[] = "PLANNED_CAPTURE_END";
        copy_reason(end, reason, sizeof(reason) - 1);
        sink_->capture(end);
        sink_->request_stop();
        bind(nullptr, nullptr);
        return;
      }
    }
    ++cycle_seq_;
  }

  class Scope
  {
  public:
    Scope(BasicContext & context, Kind kind, Origin origin, Topic topic = Topic::NONE,
      const MessageMetadata * metadata = nullptr,
      std::optional<std::int64_t> entered_ns = std::nullopt) noexcept
    : context_(context), callback_(metadata != nullptr), guard_call_(kind == Kind::GUARD_CALL)
    {
      if (!context_.enabled()) {return;}
      if (callback_) {
        prior_active_ = context_.active_;
        context_.active_.emplace();
        context_.active_->topic = topic;
        context_.active_->callback_seq = ++context_.callback_seq_;
        const auto index = static_cast<std::size_t>(topic);
        if (index < context_.topic_seq_.size()) {
          context_.active_->topic_seq = ++context_.topic_seq_[index];
        }
        context_.active_->stamp_sec = metadata->stamp_sec;
        context_.active_->stamp_nanosec = metadata->stamp_nanosec;
        context_.active_->rmw_source_ns = metadata->rmw_source_ns;
        context_.active_->rmw_received_ns = metadata->rmw_received_ns;
        context_.active_->publication_sequence = metadata->publication_sequence;
        context_.active_->reception_sequence = metadata->reception_sequence;
        context_.active_->metadata_support = metadata->metadata_support;
        context_.active_->rmw_clock_domain = metadata->rmw_clock_domain;
        const auto gid_bytes = std::min<std::size_t>(metadata->publisher_gid_size,
          metadata->publisher_gid.size());
        std::copy_n(metadata->publisher_gid.begin(), gid_bytes, context_.active_->gid.begin());
        if (metadata->stamp_present) {context_.active_->flags |= STAMP_PRESENT;}
        if (metadata->stamp_valid) {context_.active_->flags |= STAMP_VALID;}
        // All-zero RMW GIDs carry no usable identity. The wire width is zero in
        // that case, even though the RMW structure exposes a fixed-size array.
        const bool gid_present = std::any_of(context_.active_->gid.begin(), context_.active_->gid.end(),
          [](std::uint8_t byte) {return byte != 0;});
        context_.active_->gid_size = gid_present ? static_cast<std::uint32_t>(gid_bytes) : 0;
        if (gid_present) {context_.active_->flags |= GID_PRESENT;}
        if ((metadata->metadata_support & METADATA_SOURCE) && metadata->rmw_source_ns != 0) {
          context_.active_->flags |= RMW_SOURCE_PRESENT;
        }
        if ((metadata->metadata_support & METADATA_RECEIVED) && metadata->rmw_received_ns != 0) {
          context_.active_->flags |= RMW_RECEIVED_PRESENT;
        }
        if ((metadata->metadata_support & METADATA_PUBSEQ) &&
          metadata->publication_sequence != UINT64_MAX) {context_.active_->flags |= PUBSEQ_PRESENT;}
        if ((metadata->metadata_support & METADATA_RECSEQ) &&
          metadata->reception_sequence != UINT64_MAX) {context_.active_->flags |= RECSEQ_PRESENT;}
        if (metadata->intra_process_available) {context_.active_->flags |= INTRA_PROCESS_AVAILABLE;}
        if (metadata->from_intra_process) {context_.active_->flags |= FROM_INTRA_PROCESS;}
        if (metadata->publisher_gid_size > metadata->publisher_gid.size()) {
          context_.active_->flags |= GID_TRUNCATED;
        }
      }
      record_.emplace();
      if (context_.active_) {*record_ = *context_.active_;}
      record_->kind = kind;
      record_->origin = origin;
      record_->phase = Phase::BEGIN;
      record_->cycle_seq = context_.cycle_seq_;
      record_->call_begin_ns = record_->monotonic_ns = entered_ns ? *entered_ns : context_.clock_();
      record_->flags |= CALL_BEGIN_PRESENT;
      context_.snapshot(*record_);
      record_->state_before = record_->state_after;
      before_pending_ = context_.guard_->clock_sync_pending;
      before_episode_ = context_.guard_->clock_sync_episodes;
      before_recovery_ = context_.guard_->clock_sync_recoveries;
      record_->seq = context_.sink_->capture(*record_);
    }

    Scope(const Scope &) = delete;
    Scope & operator=(const Scope &) = delete;
    Scope(Scope &&) = delete;
    Scope & operator=(Scope &&) = delete;
    ~Scope() noexcept {end();}

    // Keep the original sampling site and exact double passed to the guard.
    double time(double original_now) noexcept
    {
      if (record_ && representable_ns(original_now)) {
        record_->guard_observation_ns = observed_ns(original_now);
        record_->flags |= GUARD_TIME_PRESENT;
      }
      return original_now;
    }

    void end() noexcept
    {
      if (!record_) {return;}
      record_->call_end_ns = record_->monotonic_ns = context_.clock_();
      record_->flags |= CALL_END_PRESENT;
      record_->phase = Phase::END;
      context_.snapshot(*record_);
      record_->seq = context_.sink_->capture(*record_);
      if (guard_call_ && record_->state_before != State::FAULT &&
        record_->state_after == State::FAULT) {
        context_.sink_->first_fault(*record_);
      }
      if (guard_call_ && (before_pending_ != context_.guard_->clock_sync_pending ||
        before_episode_ != context_.guard_->clock_sync_episodes ||
        before_recovery_ != context_.guard_->clock_sync_recoveries)) {
        record_->kind = Kind::SYNC_PENDING;
        record_->phase = Phase::TRANSITION;
        context_.sink_->capture(*record_);
      }
      if (callback_) {context_.active_ = prior_active_;}
      record_.reset();
    }

  private:
    BasicContext & context_;
    bool callback_, guard_call_;
    bool before_pending_ = false;
    unsigned long before_episode_ = 0, before_recovery_ = 0;
    std::optional<Record> record_, prior_active_;
  };

  Scope callback(Topic topic, const MessageMetadata & metadata) noexcept
  {return Scope(*this, Kind::CALLBACK, Origin::CALLBACK, topic, &metadata);}
  template<class MetadataSupplier>
  Scope callback_lazy(Topic topic, MetadataSupplier && supplier) noexcept
  {
    if (!enabled()) {return Scope(*this, Kind::CALLBACK, Origin::CALLBACK);}
    const auto entered_ns = clock_();
    const auto metadata = supplier();
    return Scope(*this, Kind::CALLBACK, Origin::CALLBACK, topic, &metadata, entered_ns);
  }
  Scope span(Origin origin) noexcept {return Scope(*this, span_kind(origin), origin);}
  Scope guard_call(Origin origin) noexcept {return Scope(*this, Kind::GUARD_CALL, origin);}

private:
  Sink * sink_;
  const commissioning::Guard * guard_;
  Clock clock_;
  std::uint64_t cycle_seq_ = 0, callback_seq_ = 0;
  // Topic enum is bounded; unused slots have zero generation. These count
  // callback observations, including rejected messages, not accepted updates.
  std::array<std::uint64_t, 16> topic_seq_{};
  std::optional<Record> active_;

  static Kind span_kind(Origin origin) noexcept
  {
    switch (origin) {
      case Origin::SPIN: return Kind::SPIN;
      case Origin::LEASE: return Kind::LEASE;
      case Origin::HEARTBEAT: return Kind::HEARTBEAT;
      case Origin::EVIDENCE: return Kind::EVIDENCE;
      case Origin::CONTEXT_STOP:
      case Origin::EXCEPTION: return Kind::TERMINAL;
      default: return Kind::GRAPH;
    }
  }

  static State state(const std::string & value) noexcept
  {
    if (value == "ARMING") {return State::ARMING;}
    if (value == "ARMED") {return State::ARMED;}
    if (value == "READY_READ_ONLY") {return State::READY_READ_ONLY;}
    if (value == "FAULT") {return State::FAULT;}
    return State::UNKNOWN;
  }

  void snapshot(Record & record) const noexcept
  {
    const commissioning::Timed * times[] = {&guard_->clock, &guard_->odom, &guard_->joints};
    const Topic topics[] = {Topic::CLOCK, Topic::ODOM, Topic::JOINTS};
    for (std::size_t i = 0; i < 3; ++i) {
      auto & out = record.snapshots[i];
      const auto & in = *times[i];
      out.flags = 0;
      out.stamp_ns = observed_ns(in.stamp);
      out.received_ns = observed_ns(in.received);
      out.progressed_ns = observed_ns(in.progressed);
      out.generation = topic_seq_[static_cast<std::size_t>(topics[i])];
      if (representable_ns(in.stamp)) {out.flags |= SNAPSHOT_STAMP_PRESENT;}
      if (representable_ns(in.stamp) && in.stamp >= 0) {out.flags |= SNAPSHOT_STAMP_VALID;}
      if (representable_ns(in.received)) {out.flags |= SNAPSHOT_RECEIVED_PRESENT;}
      if (representable_ns(in.progressed)) {out.flags |= SNAPSHOT_PROGRESSED_PRESENT;}
    }
    record.state_after = state(guard_->state);
    record.flags &= ~(MOTION_COMMITTED | CLOCK_SYNC_PENDING | REASON_TRUNCATED);
    if (guard_->motion_committed) {record.flags |= MOTION_COMMITTED;}
    if (guard_->clock_sync_pending) {record.flags |= CLOCK_SYNC_PENDING;}
    record.sync_episode = guard_->clock_sync_episodes;
    record.sync_recoveries = guard_->clock_sync_recoveries;
    copy_reason(record, guard_->fault_reason.data(), guard_->fault_reason.size());
  }
};

using Context = BasicContext<Trace>;
}  // namespace commissioning::trace
