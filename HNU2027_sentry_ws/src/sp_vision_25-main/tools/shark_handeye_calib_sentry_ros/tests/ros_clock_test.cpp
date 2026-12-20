#include "calibration/ros_time_mapper.hpp"
#include "calibration/pose_record.hpp"
#include <iostream>
#include <stdexcept>
using Mapper=calibration::RosTimeMapper;
void check(bool ok,const char * message) { if(!ok)throw std::runtime_error(message); }
int main()
{
  try {
    constexpr std::int64_t ms=1000000, ros=1700000000000000000LL, steady=10000000000LL;
    Mapper map;
    auto r=map.observe(ros-20*ms,ros,steady);
    check(r.state==Mapper::State::accepted && r.pose_steady_ns==steady-20*ms,
          "publisher stamp must survive 20ms callback delay");
    r=map.observe(ros+20*ms,ros+35*ms,steady+35*ms);
    check(r.state==Mapper::State::accepted && r.pose_steady_ns==steady+20*ms,
          "unequal callback delays must not become pose time");
    check(map.observe(ros+20*ms,ros+40*ms,steady+40*ms).state==Mapper::State::duplicate,
          "duplicate headers cannot refresh pose age");
    check(map.observe(ros-500*ms,ros+50*ms,steady+50*ms).state==Mapper::State::stale,
          "queued stale message rejected even if just delivered");
    check(map.observe(ros+100*ms,ros+50*ms,steady+50*ms).state==Mapper::State::future,
          "future stamp rejected");
    check(map.observe(0,ros+50*ms,steady+50*ms).state==Mapper::State::invalid,"zero stamp rejected");
    check(map.observe(ros+10*ms,ros+50*ms,steady+50*ms).state==Mapper::State::reference_lost,
          "non-stale timestamp rollback must latch");
    check(map.observe(ros+60*ms,ros+70*ms,steady+70*ms).state==Mapper::State::reference_lost,
          "cannot resume another clock epoch in same dataset");
    Mapper jump;
    jump.observe(ros,ros,steady);
    check(jump.observe(ros+2000*ms,ros+2000*ms,steady+20*ms).state==Mapper::State::reference_lost,
          "system/ROS clock jump relative to steady detected");
    Mapper gap;
    gap.observe(ros,ros,steady);
    check(gap.check_silence(steady+1001*ms),"silent source loses reference");
    Mapper frozen;
    frozen.observe(ros,ros,steady);
    frozen.observe(ros,ros+90*ms,steady+90*ms);
    check(frozen.check_silence(steady+1001*ms),"duplicates cannot conceal silence");
    calibration::PoseSample sample;
    sample.raw.q_wxyz={1,0,0,0};sample.q=Eigen::Quaterniond::Identity();
    sample.received_at=calibration::Clock::time_point(std::chrono::nanoseconds(steady-20*ms));
    sample.callback_steady_ns=steady;sample.callback_ros_stamp_ns=ros;
    sample.ros_header_stamp_ns=ros-20*ms;sample.topic="/serial/auto_aim";
    const auto record=calibration::ros_pose_record(sample,false);
    check(record["sample_time_ms"].is_null() && record["crc8"].is_null(),
          "no fake MCU time or CRC statistics");
    check(record["ros_header_stamp_ns"]==ros-20*ms &&
          record["received_steady_timestamp_ns"]==steady &&
          record["pose_steady_timestamp_ns"]==steady-20*ms,"three distinct times preserved");
    check(calibration::quaternion_from_record(record).angularDistance(sample.q)<1e-12,"ROS JSON q roundtrip");
    auto invalid=record;invalid["sample_time_ms"]=123;
    bool rejected=false;
    try{calibration::quaternion_from_record(invalid);}catch(...){rejected=true;}
    check(rejected,"invented MCU timestamp must fail ROS schema validation");
    std::cout<<"PASS: ROS/steady mapping, delay, stale/future/zero/duplicate/reset, silence, schema3\n";
    return 0;
  }catch(const std::exception & e){std::cerr<<"FAIL: "<<e.what()<<'\n';return 1;}
}
