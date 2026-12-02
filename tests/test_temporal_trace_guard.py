"""Observe the actual unchanged Guard through the production trace bridge.

All samples/processes are synthetic. No ROS context or publisher is created.
Equal explicit times prove decision equivalence, not real-time scheduling bounds.
"""
from pathlib import Path
import importlib.util
import json
import shutil
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
SOURCE = r'''
#define COMMISSIONING_TRACE_TESTING
#include "temporal_trace_guard.hpp"
#include <cstdlib>
#include <iostream>
#include <new>
#include <string>
#include <vector>
using namespace commissioning;
using namespace commissioning::trace;
static bool count_allocations=false;
static unsigned allocations=0;
void * operator new(std::size_t n) {
  if(count_allocations) {++allocations;}
  if(void * p=std::malloc(n)) {return p;}
  throw std::bad_alloc();
}
void * operator new[](std::size_t n) {return ::operator new(n);}
void operator delete(void * p) noexcept {std::free(p);}
void operator delete[](void * p) noexcept {std::free(p);}
void operator delete(void * p,std::size_t) noexcept {std::free(p);}
void operator delete[](void * p,std::size_t) noexcept {std::free(p);}
#define CHECK(x) do {if(!(x)) {std::cerr<<__LINE__<<": "<<#x<<"\n";std::exit(1);}} while(0)

Geometry geometry() {return {6.816500073351341,2.598120190224205,-1.299,20,
  .4797896546711007,-.524,.524,-.524,.524};}
std::array<double,6> command(double v=0) {return {v,0,0,0,0,0};}
static std::int64_t ticks=1000000000000LL;
static unsigned clock_calls=0;
std::int64_t fake_clock() noexcept {++clock_calls;return ++ticks;}

struct FixedSink {
  std::array<Record,2048> records{};
  std::size_t size=0;
  std::uint64_t seq=0,dropped=0;
  bool drop=false,failed=false,have_fault=false,stopped=false;
  void request_stop() noexcept {stopped=true;}
  Record fault{};
  std::uint64_t capture(Record r) noexcept {
    r.seq=++seq;
    if(drop||failed||size==records.size()) {++dropped;} else {records[size++]=r;}
    return r.seq;
  }
  std::uint64_t first_fault(Record r) noexcept {
    if(have_fault) {return fault.seq;}
    r.seq=++seq;r.kind=Kind::FIRST_FAULT;fault=r;have_fault=true;return r.seq;
  }
};
void same(const Timed & a,const Timed & b) {
  CHECK(a.stamp==b.stamp && a.received==b.received && a.progressed==b.progressed);
}
void same(const Guard & a,const Guard & b) {
  CHECK(a.state==b.state && a.fault_reason==b.fault_reason && a.waiting_reason==b.waiting_reason);
  CHECK(a.input_gid==b.input_gid && a.output_gid==b.output_gid && a.subscriber_gid==b.subscriber_gid);
  same(a.clock,b.clock);same(a.odom,b.odom);same(a.joints,b.joints);
  CHECK(a.speed==b.speed && a.lateral_speed==b.lateral_speed && a.yaw_rate==b.yaw_rate);
  CHECK(a.left==b.left && a.right==b.right && a.travel==b.travel && a.displacement==b.displacement);
  CHECK(a.command_count==b.command_count && a.rejected_count==b.rejected_count && a.stop_count==b.stop_count);
  CHECK(a.clock_sync_pending==b.clock_sync_pending && a.clock_sync_started==b.clock_sync_started);
  CHECK(a.sync_initial_clock==b.sync_initial_clock && a.sync_initial_odom==b.sync_initial_odom);
  CHECK(a.sync_initial_joints==b.sync_initial_joints && a.sync_initial_state==b.sync_initial_state);
  CHECK(a.clock_sync_episodes==b.clock_sync_episodes && a.clock_sync_recoveries==b.clock_sync_recoveries);
  CHECK(a.motion_committed==b.motion_committed && a.arming_deadline()==b.arming_deadline());
  CHECK(a.last.status==b.last.status && a.last.reason==b.last.reason);
  CHECK(a.last.rear_speed==b.last.rear_speed && a.last.yaw_rate==b.last.yaw_rate);
  CHECK(a.last.plugin_speed==b.last.plugin_speed && a.last.plugin_angle==b.last.plugin_angle);
  CHECK(a.last.virtual_angle==b.last.virtual_angle && a.last.left_target==b.last.left_target);
  CHECK(a.last.right_target==b.last.right_target && a.last.curvature==b.last.curvature);
}

template<class Sink=FixedSink> struct Replay {
  Guard plain,observed;
  BasicContext<Sink> trace;
  bool execute;
  explicit Replay(Sink * sink,bool execute_=true):plain(geometry(),execute_,98.5,120),
    observed(plain),trace(sink,&observed,fake_clock),execute(execute_) {}
  template<class F> void step(Origin origin,double at,F fn) {
    fn(plain,at);
    {auto call=trace.guard_call(origin);fn(observed,call.time(at));}
    same(plain,observed);
  }
  void sensor(int kind,double at,double sim,double speed=0,double x=0) {
    const Topic topic=kind==0?Topic::CLOCK:kind==1?Topic::ODOM:Topic::JOINTS;
    const Origin origin=kind==0?Origin::OBSERVE_CLOCK:kind==1?Origin::OBSERVE_ODOM:Origin::OBSERVE_JOINTS;
    MessageMetadata metadata;
    metadata.stamp_present=true;metadata.stamp_valid=std::isfinite(sim)&&sim>=0;
    if(metadata.stamp_valid) {
      const auto ns=observed_ns(sim);metadata.stamp_sec=ns/1000000000;
      metadata.stamp_nanosec=ns%1000000000;
    } else {metadata.stamp_sec=-1;metadata.stamp_nanosec=1000000000;}
    auto callback=trace.callback(topic,metadata);
    step(origin,at,[&](Guard & g,double now) {
      if(kind==0) {g.observe_clock(sim,now);}
      if(kind==1) {g.observe_odom(sim,now,speed,0,x,0);}
      if(kind==2) {g.observe_joints(sim,now,speed,0);}
    });
  }
  void graph(double t,const std::string & gid="source") {
    step(Origin::GRAPH_OBSERVE,t,[&](Guard & g,double now) {
      g.observe_graph(now,true,execute?gid:"",execute?"self":"","plugin","");
    });
  }
  void poll(double t,double lease) {
    step(Origin::POLL,t,[&](Guard & g,double now) {g.poll(now,lease);});
    CHECK(plain.health(t,lease)==observed.health(t,lease));
    CHECK(plain.observations_ready(t,lease)==observed.observations_ready(t,lease));
    CHECK(plain.standstill_observed(t)==observed.standstill_observed(t));
  }
  bool cmd(double t,double speed=0,const std::string & gid="source") {
    bool expected=plain.command(command(speed),gid,t,t),actual;
    {auto call=trace.guard_call(Origin::COMMAND);actual=observed.command(command(speed),gid,call.time(t),t);}
    CHECK(expected==actual);same(plain,observed);return actual;
  }
  void warm() {
    for(int n=0;n<=30;++n) {
      const double t=98.5+n*.05;trace.begin_cycle();
      for(int kind=0;kind<3;++kind) {sensor(kind,t,20+t-100);}
      graph(t);if(execute) {cmd(t);}poll(t,t);
    }
    CHECK(observed.state==(execute?"ARMED":"READY_READ_ONLY"));
  }
};

int main(int argc,char ** argv) {
  if(argc<2) {return 2;}
  const std::string test=argv[1];
  auto sink=std::make_unique<FixedSink>();
  if(test=="disabled_has_no_metadata_snapshot_clock_or_allocation") {
    Guard g(geometry(),false,0,120);BasicContext<FixedSink> c(nullptr,&g,fake_clock);
    unsigned suppliers=0;clock_calls=allocations=0;count_allocations=true;
    c.begin_cycle();
    {auto callback=c.callback_lazy(Topic::CLOCK,[&]() noexcept {++suppliers;return MessageMetadata{};});
      auto call=c.guard_call(Origin::OBSERVE_CLOCK);CHECK(call.time(-0.0)==0);CHECK(std::signbit(call.time(-0.0)));
      auto span=c.span(Origin::HEARTBEAT);span.end();span.end();}
    count_allocations=false;CHECK(suppliers==0&&clock_calls==0&&allocations==0&&sink->seq==0);
  } else if(test=="cutoff_between_cycles_seals_only_diagnostic_producer") {
    Guard g(geometry(),false,0,120);BasicContext<FixedSink> c(sink.get(),&g,fake_clock);
    const auto cutoff=ticks+4;c.begin_cycle(cutoff);
    {auto scope=c.span(Origin::SPIN);CHECK(!sink->stopped);}
    CHECK(sink->size==2&&sink->records[1].cycle_seq==1&&c.enabled());
    c.begin_cycle(cutoff);
    CHECK(!c.enabled()&&sink->stopped&&sink->size==3&&!sink->have_fault);
    const auto & end=sink->records[2];
    CHECK(end.kind==Kind::TERMINAL&&end.origin==Origin::PLANNED_CAPTURE_END&&end.phase==Phase::INSTANT);
    CHECK(end.monotonic_ns==cutoff&&end.cycle_seq==1&&end.state_before==State::ARMING&&end.state_after==State::ARMING);
    CHECK(std::string(end.reason.data(),end.reason_size)=="PLANNED_CAPTURE_END");
    const auto calls=clock_calls;c.begin_cycle(cutoff);
    {auto scope=c.guard_call(Origin::OBSERVE_CLOCK);g.observe_clock(-1,scope.time(2));}
    CHECK(g.state=="FAULT"&&sink->size==3&&!sink->have_fault&&calls==clock_calls);
  } else if(test=="callback_entry_precedes_metadata_extraction") {
    Guard g(geometry(),false,0,120);BasicContext<FixedSink> c(sink.get(),&g,fake_clock);
    clock_calls=0;const auto initial=ticks;
    {auto callback=c.callback_lazy(Topic::CLOCK,[&]() noexcept {
        CHECK(clock_calls==1);MessageMetadata metadata;metadata.stamp_present=true;return metadata;
      });}
    CHECK(clock_calls==2&&sink->records[0].call_begin_ns==initial+1);
    CHECK(sink->records[1].call_end_ns==initial+2);
  } else if(test=="enabled_scope_has_no_allocation") {
    Guard g(geometry(),false,0,120);BasicContext<FixedSink> c(sink.get(),&g,fake_clock);
    clock_calls=allocations=0;count_allocations=true;
    {auto callback=c.callback_lazy(Topic::CLOCK,[]() noexcept {return MessageMetadata{};});
      auto call=c.guard_call(Origin::OBSERVE_CLOCK);call.time(0.0);call.end();call.end();}
    count_allocations=false;CHECK(allocations==0 && clock_calls==4 && sink->size==4);
  } else if(test=="coherent_all_callback_command_orders" || test=="future_all_orders_premotion" ||
    test=="future_all_orders_postmotion") {
    std::vector<int> order{0,1,2,3};unsigned cases=0,faults=0;
    do {
      sink=std::make_unique<FixedSink>();Replay r(sink.get());r.warm();
      const bool pre=test=="future_all_orders_premotion";
      if(!pre) {CHECK(r.cmd(100,.3));}
      double at=100.001;const double sim=test=="coherent_all_callback_command_orders"?20.05:20.12;
      for(int kind:order) {
        if(kind==3) {r.cmd(at,pre?0:.3);} else {r.sensor(kind,at,sim);}
        r.poll(at,at);at+=.001;
      }
      faults+=r.observed.state=="FAULT";++cases;
    } while(std::next_permutation(order.begin(),order.end()));
    CHECK(cases==24);CHECK(faults==(test=="future_all_orders_postmotion"?16:0));
  } else if(test=="independent_watchdogs_and_topic_loss") {
    for(int scenario=0;scenario<6;++scenario) {
      sink=std::make_unique<FixedSink>();Replay r(sink.get());r.warm();CHECK(r.cmd(100,.3));
      if(scenario==0) {r.poll(100.1,99.6);}
      if(scenario==1) {r.poll(100.25,100.25);}
      if(scenario>=2&&scenario<=4) {
        for(int n=1;n<=11;++n) {
          const double t=100+n*.05;
          for(int kind=0;kind<3;++kind) {if(kind!=scenario-2) {r.sensor(kind,t,20+n*.05);}}
          r.graph(t);r.cmd(t);r.poll(t,t);
        }
      }
      if(scenario==5) {r.poll(99.999,99.999);}
      CHECK(r.observed.state=="FAULT" && sink->have_fault);
    }
  } else if(test=="invalid_and_regressed_sensor_stamps") {
    for(int kind=0;kind<3;++kind) {for(double sim:{-1.,19.999,
      std::numeric_limits<double>::infinity(),std::numeric_limits<double>::quiet_NaN()}) {
      sink=std::make_unique<FixedSink>();Replay r(sink.get());r.warm();CHECK(r.cmd(100,.3));
      r.sensor(kind,100.001,sim);CHECK(r.observed.state=="FAULT"&&sink->have_fault);
      CHECK(!r.cmd(100.002,.3));
    }}
  } else if(test=="gid_and_physical_limits") {
    for(int scenario=0;scenario<4;++scenario) {
      sink=std::make_unique<FixedSink>();Replay r(sink.get());r.warm();
      if(scenario==0) {r.cmd(100.001,.3,"rogue");}
      if(scenario==1) {r.graph(100.001,"replacement");}
      if(scenario==2) {r.sensor(1,100.001,20,.701);}
      if(scenario==3) {r.sensor(1,100.001,20,0,10.01);}
      CHECK(r.observed.state=="FAULT"&&sink->have_fault);
    }
  } else if(test=="dropping_or_failed_sink_cannot_change_decisions") {
    for(bool failed:{false,true}) {
      sink=std::make_unique<FixedSink>();sink->drop=!failed;sink->failed=failed;
      Replay r(sink.get());r.warm();CHECK(r.cmd(100,.3));r.sensor(1,100.001,20.12);
      CHECK(r.observed.state=="FAULT"&&sink->dropped>0&&sink->size==0&&sink->have_fault);
    }
  } else if(test=="first_fault_frozen_before_later_callbacks") {
    Replay r(sink.get());r.warm();CHECK(r.cmd(100,.3));r.sensor(1,100.001,20.12);
    CHECK(sink->have_fault);const auto first=sink->fault;
    CHECK(first.origin==Origin::OBSERVE_ODOM && first.state_before==State::ARMED && first.state_after==State::FAULT);
    CHECK(first.call_end_ns>=first.call_begin_ns && first.guard_observation_ns==100001000000LL);
    CHECK(first.snapshots[2].stamp_ns==20000000000LL);
    CHECK(first.flags&MOTION_COMMITTED);
    r.sensor(2,100.002,20.12);r.sensor(0,100.003,20.12);r.poll(100.004,100.004);
    CHECK(sink->fault.seq==first.seq&&sink->fault.snapshots[2].stamp_ns==first.snapshots[2].stamp_ns);
    CHECK(r.observed.joints.stamp==20.12&&r.observed.state=="FAULT");
  } else if(test=="requalification_pending_and_recovery_recorded") {
    Replay r(sink.get());r.warm();r.sensor(1,100.001,20.12);
    CHECK(r.observed.clock_sync_pending&&!sink->have_fault);
    r.sensor(0,100.002,20.12);r.sensor(2,100.003,20.12);r.poll(100.004,100.004);
    CHECK(r.observed.clock_sync_episodes==1&&r.observed.clock_sync_recoveries==1&&!r.observed.clock_sync_pending);
    unsigned pending=0,recovered=0;
    for(std::size_t i=0;i<sink->size;++i) {const auto & e=sink->records[i];
      if(e.kind==Kind::SYNC_PENDING) {pending+=bool(e.flags&CLOCK_SYNC_PENDING);recovered+=e.sync_recoveries==1;}}
    CHECK(pending==1&&recovered==1);
  } else if(test=="raw_metadata_domains_and_invalid_stamp_preserved") {
    Guard g(geometry(),false,0,120);BasicContext<FixedSink> c(sink.get(),&g,fake_clock);
    MessageMetadata m;m.stamp_present=true;m.stamp_sec=-5;m.stamp_nanosec=1000000000;
    m.rmw_source_ns=123;m.rmw_received_ns=0;m.publication_sequence=UINT64_MAX;m.reception_sequence=7;
    m.metadata_support=METADATA_SOURCE|METADATA_RECEIVED|METADATA_PUBSEQ|METADATA_RECSEQ|METADATA_GID;
    m.publisher_gid[0]=4;m.publisher_gid_size=16;m.intra_process_available=true;m.from_intra_process=true;
    {auto scope=c.callback(Topic::ODOM,m);}
    const auto & e=sink->records[0];CHECK(e.stamp_sec==-5&&e.stamp_nanosec==1000000000);
    CHECK((e.flags&STAMP_PRESENT)&&!(e.flags&STAMP_VALID));
    CHECK((e.flags&RMW_SOURCE_PRESENT)&&!(e.flags&RMW_RECEIVED_PRESENT));
    CHECK(!(e.flags&PUBSEQ_PRESENT)&&(e.flags&RECSEQ_PRESENT));
    CHECK((e.flags&FROM_INTRA_PROCESS)&&(e.flags&INTRA_PROCESS_AVAILABLE));
    CHECK(e.rmw_clock_domain==0&&e.gid_size==16&&e.gid[0]==4);
  } else if(test=="unavailable_and_truncated_gids_remain_bounded") {
    Guard g(geometry(),false,0,120);BasicContext<FixedSink> c(sink.get(),&g,fake_clock);
    MessageMetadata m;m.metadata_support=METADATA_GID;m.publisher_gid_size=16;
    {auto cb=c.callback(Topic::CLOCK,m);}
    CHECK(sink->records[0].gid_size==0&&!(sink->records[0].flags&GID_PRESENT));
    m.publisher_gid_size=5;m.publisher_gid[10]=9;
    {auto cb=c.callback(Topic::CLOCK,m);}
    CHECK(sink->records[2].gid_size==0&&sink->records[2].gid[10]==0);
    m.publisher_gid_size=40;m.publisher_gid[0]=8;
    {auto cb=c.callback(Topic::CLOCK,m);}
    CHECK(sink->records[4].gid_size==24&&(sink->records[4].flags&GID_PRESENT));
    CHECK(sink->records[4].flags&GID_TRUNCATED);
  } else if(test=="write_read_only_episodes") {
    CHECK(argc==3);
    Config config;
    config.directory=argv[2];
    config.run_id=std::string(32,'d');
    ticks=config.started_monotonic_ns=100000000000LL;
    Trace backend(config);
    Replay<Trace> r(&backend,false);
    r.trace.begin_cycle();
    r.graph(100);
    for(int kind=0;kind<3;++kind) {r.sensor(kind,100,20);}

    ticks=observed_ns(100.015625);
    r.sensor(1,100.015625,20.125);
    r.sensor(2,100.015625,20.125);
    r.trace.begin_cycle();
    ticks=observed_ns(100.03125);
    r.sensor(0,100.03125,20.125);
    r.poll(100.03125,100.03125);
    CHECK(r.observed.clock_sync_recoveries==1);

    ticks=observed_ns(100.046875);
    r.sensor(2,100.046875,20.25);
    r.trace.begin_cycle();
    ticks=observed_ns(100.171875);
    r.poll(100.171875,100.171875);
    CHECK(r.observed.clock_sync_episodes==2 && r.observed.clock_sync_pending);
    CHECK(r.observed.fault_reason=="SENSOR_CLOCK_SYNC_TIMEOUT");
    backend.request_stop();
    for(unsigned n=0;n<2000 && !backend.status().clean_close;++n) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    CHECK(backend.status().clean_close);
  } else if(test=="write_zero_gid_fixture" || test=="write_cutoff_fixture") {
    CHECK(argc==3);Config config;config.directory=argv[2];config.run_id=std::string(32,'d');
    config.source_commit=std::string(40,'e');config.image_id="sha256:"+std::string(64,'f');
    config.process_id=static_cast<std::uint64_t>(::getpid());
    Trace backend(config);Guard g(geometry(),false,0,120);Context c(&backend,&g);
    MessageMetadata m;m.publisher_gid_size=16;m.metadata_support=METADATA_GID;
    {auto cb=c.callback(Topic::CLOCK,m);}
    if(test=="write_cutoff_fixture") {c.begin_cycle(1);CHECK(!c.enabled());}
    else {backend.request_stop();}
    for(unsigned n=0;n<2000&&!backend.status().clean_close;++n) {std::this_thread::sleep_for(std::chrono::milliseconds(1));}
    CHECK(backend.status().clean_close);
  } else if(test=="early_return_and_nested_scope_correlation") {
    Guard g(geometry(),false,0,120);BasicContext<FixedSink> c(sink.get(),&g,fake_clock);c.begin_cycle();
    auto early=[&]() {auto cb=c.callback(Topic::JOINTS,MessageMetadata{});
      {auto call=c.guard_call(Origin::FAULT_JOINTS);g.fault("JOINT_STATE_SHAPE_INVALID");}return;};
    {auto spin=c.span(Origin::SPIN);early();}
    CHECK(sink->size==6&&sink->have_fault);
    CHECK(sink->records[1].callback_seq==1&&sink->records[1].topic_seq==1);
    CHECK(sink->records[2].callback_seq==1&&sink->records[3].callback_seq==1);
    CHECK(sink->records[4].phase==Phase::END&&sink->records[5].callback_seq==0);
    for(std::size_t i=0;i<sink->size;++i) {CHECK(sink->records[i].cycle_seq==1);}
  } else if(test=="real_backend_overflow_cannot_change_decisions") {
    CHECK(argc==3);Config config;config.directory=argv[2];config.run_id=std::string(32,'a');
    config.capacity_records=2;config.test_writer_paused=true;Trace backend(config);
    Replay<Trace> r(&backend);r.warm();CHECK(r.cmd(100,.3));r.sensor(1,100.001,20.12);
    CHECK(r.observed.state=="FAULT"&&backend.status().overflow&&backend.status().records_dropped>0);
    CHECK(backend.status().first_fault_seq>0);backend.test_pause_writer(false);backend.request_stop();
    for(unsigned n=0;n<2000&&!backend.status().clean_close;++n) {std::this_thread::sleep_for(std::chrono::milliseconds(1));}
    CHECK(backend.status().clean_close);
  } else if(test=="real_backend_writer_failure_cannot_change_decisions") {
    CHECK(argc==3);Config config;config.directory=argv[2];config.run_id=std::string(32,'b');
    config.test_fail_after_worker_bytes=0;Trace backend(config);
    Record trigger;backend.capture(trigger);
    for(unsigned n=0;n<2000&&backend.status().writer_error==WriterError::NONE;++n) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    CHECK(backend.status().writer_error!=WriterError::NONE);
    Replay<Trace> r(&backend);r.warm();CHECK(r.cmd(100,.3));r.sensor(1,100.001,20.12);
    CHECK(r.observed.state=="FAULT"&&backend.status().records_dropped>0);
    CHECK(backend.status().first_fault_seq>0&&!backend.status().first_fault_persisted);
    backend.request_stop();CHECK(!backend.status().clean_close);
  } else if(test=="benchmark_real") {
    CHECK(argc==3);Config config;config.directory=argv[2];config.run_id=std::string(32,'c');
    config.test_writer_paused=true;Trace backend(config);
    Guard g(geometry(),false,0,120);BasicContext<Trace> off(nullptr,&g),on(&backend,&g);
    constexpr unsigned count=1000;std::vector<double> disabled,accepted,full;
    disabled.reserve(count);accepted.reserve(count);full.reserve(count);
    MessageMetadata m;m.stamp_present=m.stamp_valid=true;
    auto run=[&](auto & c,auto & times) {for(unsigned n=0;n<count;++n) {
      const auto start=wrapper_monotonic_ns();
      {auto cb=c.callback_lazy(Topic::CLOCK,[&]() noexcept {return m;});
        auto call=c.guard_call(Origin::OBSERVE_CLOCK);call.time(100.0);}
      times.push_back(double(wrapper_monotonic_ns()-start));}};
    run(off,disabled);run(on,accepted);CHECK(backend.status().records_dropped==0);
    Record fill;
    while(backend.status().records_attempted<config.capacity_records) {backend.capture(fill);}
    run(on,full);CHECK(backend.status().records_dropped==count*4);
    for(auto * values:{&disabled,&accepted,&full}) {std::sort(values->begin(),values->end());}
    std::cout<<"{\"samples_per_mode\":"<<count<<",\"disabled_median_ns\":"<<disabled[count/2]
      <<",\"disabled_p99_ns\":"<<disabled[count*99/100]<<",\"disabled_max_ns\":"<<disabled.back()
      <<",\"accepted_median_ns\":"<<accepted[count/2]<<",\"accepted_p99_ns\":"<<accepted[count*99/100]
      <<",\"accepted_max_ns\":"<<accepted.back()<<",\"full_median_ns\":"<<full[count/2]
      <<",\"full_p99_ns\":"<<full[count*99/100]<<",\"full_max_ns\":"<<full.back()
      <<",\"record_size_bytes\":"<<sizeof(Record)<<",\"ring_preallocated_record_bytes\":"<<sizeof(Record)*config.capacity_records
      <<",\"wire_record_bytes\":"<<record_bytes<<",\"capture_calls_per_sample\":4"
      <<",\"scope\":\"SYNTHETIC_REAL_QUEUE_PAUSED_WORKER_NOT_HOST_WCET_OR_WRITER_CPU\"}\n";
    backend.test_pause_writer(false);backend.request_stop();
    for(unsigned n=0;n<5000&&!backend.status().clean_close;++n) {std::this_thread::sleep_for(std::chrono::milliseconds(1));}
    CHECK(backend.status().clean_close);
  } else if(test=="benchmark") {
    Guard g(geometry(),false,0,120);BasicContext<FixedSink> off(nullptr,&g),on(sink.get(),&g);
    sink->drop=true;constexpr unsigned count=50000;std::vector<double> disabled,enabled;
    disabled.reserve(count);enabled.reserve(count);MessageMetadata m;m.stamp_present=m.stamp_valid=true;
    auto run=[&](auto & c,auto & times) {for(unsigned n=0;n<count;++n) {
      const auto start=wrapper_monotonic_ns();
      {auto cb=c.callback_lazy(Topic::CLOCK,[&]() noexcept {return m;});
        auto call=c.guard_call(Origin::OBSERVE_CLOCK);call.time(100.0);}
      times.push_back(double(wrapper_monotonic_ns()-start));}};
    run(off,disabled);run(on,enabled);
    std::sort(disabled.begin(),disabled.end());std::sort(enabled.begin(),enabled.end());
    std::cout<<"{\"samples_per_mode\":"<<count<<",\"disabled_median_ns\":"<<disabled[count/2]
      <<",\"disabled_p99_ns\":"<<disabled[count*99/100]<<",\"enabled_median_ns\":"<<enabled[count/2]
      <<",\"enabled_p99_ns\":"<<enabled[count*99/100]<<",\"scope\":\"SYNTHETIC_BRIDGE_FIXED_DROPPING_SINK_NOT_HOST_WCET\"}\n";
  } else {return 2;}
  return 0;
}
'''

CASES = (
    'disabled_has_no_metadata_snapshot_clock_or_allocation',
    'cutoff_between_cycles_seals_only_diagnostic_producer',
    'callback_entry_precedes_metadata_extraction',
    'enabled_scope_has_no_allocation',
    'coherent_all_callback_command_orders',
    'future_all_orders_premotion',
    'future_all_orders_postmotion',
    'independent_watchdogs_and_topic_loss',
    'invalid_and_regressed_sensor_stamps',
    'gid_and_physical_limits',
    'dropping_or_failed_sink_cannot_change_decisions',
    'first_fault_frozen_before_later_callbacks',
    'requalification_pending_and_recovery_recorded',
    'raw_metadata_domains_and_invalid_stamp_preserved',
    'unavailable_and_truncated_gids_remain_bounded',
    'early_return_and_nested_scope_correlation',
    'real_backend_overflow_cannot_change_decisions',
    'real_backend_writer_failure_cannot_change_decisions',
)


class TemporalTraceGuardTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        compiler = shutil.which('g++')
        if compiler is None:
            raise RuntimeError('g++ is required for actual Guard/trace equivalence checks')
        cls.tmp = tempfile.TemporaryDirectory(prefix='nav2-trace-guard-offline-')
        cls.root = Path(cls.tmp.name)
        source = cls.root / 'guard_trace.cpp'
        source.write_text(SOURCE)
        cls.binary = cls.root / 'guard_trace'
        subprocess.run([compiler, '-std=c++17', '-O2', '-Wall', '-Wextra', '-Wpedantic',
                        '-pthread', '-I', str(ROOT / 'tools/auto_tuning/commissioning_adapter'),
                        str(source), '-o', str(cls.binary)], check=True, capture_output=True, text=True)

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def run_case(self, name):
        with tempfile.TemporaryDirectory(prefix='nav2-trace-bridge-evidence-') as directory:
            result = subprocess.run([str(self.binary), name, directory], capture_output=True,
                                    text=True, timeout=15)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_synthetic_cost_measurement_is_explicitly_not_host_wcet(self):
        result = subprocess.run([str(self.binary), 'benchmark'], capture_output=True, text=True,
                                check=True, timeout=15)
        measurement = json.loads(result.stdout)
        self.assertEqual(measurement['samples_per_mode'], 50000)
        self.assertIn('NOT_HOST_WCET', measurement['scope'])
        for key in ('disabled_median_ns', 'disabled_p99_ns', 'enabled_median_ns', 'enabled_p99_ns'):
            self.assertGreaterEqual(measurement[key], 0)

    def test_zero_gid_actual_bridge_wire_is_accepted_by_decoder(self):
        path = ROOT / 'tools/auto_tuning/analyze_temporal_trace.py'
        spec = importlib.util.spec_from_file_location('trace_bridge_wire_decoder', path)
        decoder = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(decoder)
        with tempfile.TemporaryDirectory(prefix='nav2-trace-zero-gid-') as directory:
            subprocess.run([str(self.binary), 'write_zero_gid_fixture', directory],
                           check=True, capture_output=True, text=True, timeout=15)
            records = []
            result = decoder.analyze(Path(directory) / 'temporal_trace.bin', 'd' * 32,
                                     emit=records.append)
        self.assertEqual(result['status'], 'TRACE_COMPLETE', result['issues'])
        callbacks = [item for item in records if item['kind'] == 'CALLBACK']
        self.assertEqual(len(callbacks), 2)
        for item in callbacks:
            self.assertIsNone(item['publisher_gid_hex'])
            self.assertIsNone(item['publisher_gid_size'])
            self.assertIn('GID', item['rmw_metadata_support'])

    def test_actual_writer_persists_planned_marker_before_footer(self):
        path = ROOT / 'tools/auto_tuning/analyze_temporal_trace.py'
        spec = importlib.util.spec_from_file_location('trace_window_decoder', path)
        decoder = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(decoder)
        with tempfile.TemporaryDirectory(prefix='nav2-trace-cutoff-') as directory:
            subprocess.run([str(self.binary), 'write_cutoff_fixture', directory],
                           check=True, capture_output=True, text=True, timeout=15)
            records = []
            result = decoder.analyze(Path(directory) / 'temporal_trace.bin', 'd' * 32,
                                     emit=records.append)
        self.assertEqual(result['status'], 'TRACE_COMPLETE', result['issues'])
        self.assertEqual(records[-1]['kind'], 'FOOTER')
        marker = records[-2]
        self.assertEqual(marker['kind'], 'TERMINAL')
        self.assertEqual(marker['origin_name'], 'PLANNED_CAPTURE_END')
        self.assertEqual(marker['phase'], 'INSTANT')
        self.assertGreaterEqual(marker['monotonic_ns'], records[-3]['monotonic_ns'])
        self.assertEqual(result['records_dropped_reported'], 0)

    def test_decoder_cli_reconstructs_actual_read_only_guard_recovery_then_timeout(self):
        with tempfile.TemporaryDirectory(prefix='nav2-sync-episodes-') as directory:
            root = Path(directory)
            archive = root / 'archive'
            archive.mkdir()
            subprocess.run([str(self.binary), 'write_read_only_episodes', str(archive)],
                           check=True, capture_output=True, text=True, timeout=15)
            report = root / 'summary.json'
            result = subprocess.run([sys.executable, str(ROOT / 'tools/auto_tuning/analyze_temporal_trace.py'),
                                     '--trace', str(archive / 'temporal_trace.bin'), '--run-id', 'd' * 32,
                                     '--output', str(report)], capture_output=True, text=True, timeout=15)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            summary = json.loads(report.read_text())
        self.assertEqual(summary['status'], 'TRACE_COMPLETE')
        self.assertEqual(summary['clock_sync_episodes_observed'], [1, 2])
        details = summary['clock_sync_reconstruction']
        self.assertEqual(details['coverage'], 'COMPLETE')
        first, second = details['episodes']
        self.assertEqual((first['episode'], first['outcome'], first['complete']), (1, 'RECOVERED', True))
        self.assertEqual((second['episode'], second['outcome'], second['complete']), (2, 'FAULT', True))
        self.assertEqual(first['onset']['origin'], 'OBSERVE_ODOM')
        self.assertEqual(first['first_coherent_clock']['origin'], 'OBSERVE_CLOCK')
        self.assertEqual(first['resolution']['origin'], 'POLL')
        self.assertEqual(second['onset']['origin'], 'OBSERVE_JOINTS')
        self.assertIsNone(second['first_coherent_clock'])
        self.assertEqual(second['resolution']['origin'], 'POLL')
        self.assertEqual(summary['first_fault_observed']['reason'], 'SENSOR_CLOCK_SYNC_TIMEOUT')
        self.assertEqual([e['budget_start_monotonic_ns'] for e in (first, second)],
                         [100_015_625_000, 100_046_875_000])
        self.assertFalse(summary['motion_authorized'])


for _case in CASES:
    setattr(TemporalTraceGuardTests, 'test_' + _case,
            lambda self, name=_case: self.run_case(name))

if __name__ == '__main__':
    unittest.main()
