#include "imu_pose_protocol.hpp"
#include "pose_record.hpp"
#include "pose_stream.hpp"
#include "pose_buffer.hpp"
#include <cmath>
#include <cstring>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <vector>

namespace {
void check(bool ok, const char * message) { if (!ok) throw std::runtime_error(message); }
void put_u32(std::vector<std::uint8_t> & v, std::size_t offset, std::uint32_t n)
{ for (int i=0; i<4; ++i) v[offset+i] = n >> (8*i); }
void put_f32(std::vector<std::uint8_t> & v, std::size_t offset, float f)
{ std::uint32_t bits; std::memcpy(&bits,&f,4); put_u32(v,offset,bits); }
void checksum(std::vector<std::uint8_t> & v)
{
  v[3] = calibration::crc8(v.data(),3);
  const auto crc = calibration::crc16(v.data(),v.size()-2);
  v[v.size()-2]=crc; v.back()=crc>>8;
}
std::vector<std::uint8_t> frame(std::uint32_t timestamp=100)
{
  std::vector<std::uint8_t> v(46);
  v[0]=0x5A; v[1]=40; v[2]=2;
  put_u32(v,4,timestamp);
  put_f32(v,8,1); put_f32(v,24,0.25); put_f32(v,28,0.5);
  put_f32(v,32,-0.125); put_f32(v,36,-0.25); put_f32(v,40,0);
  checksum(v);
  return v;
}
}
int main()
{
  try {
    const auto v=frame();
    calibration::ImuPoseParser p;
    std::vector<calibration::ImuPose> poses;
    for (const auto byte:v) p.push(&byte,1,poses);
    check(poses.size()==1 && poses[0].sample_time_ms==100, "fragmented frame/timestamp");
    check(poses[0].q_wxyz[0]==1 && poses[0].yaw_rad==0.25F, "field offsets");
    check(poses[0].pitch_velocity_rad_s==-0.25F && poses[0].bullet_speed_m_s==0, "zero speed legal");
    // Every split point must reconstruct exactly once.
    for (std::size_t split=0; split<=v.size(); ++split) {
      p.reset(); poses.clear();
      p.push(v.data(),split,poses); p.push(v.data()+split,v.size()-split,poses);
      check(poses.size()==1,"split point");
    }
    std::vector<std::uint8_t> other(22);
    other[0]=0x5A; other[1]=16; other[2]=8; put_u32(other,4,0x5B5A5B5A); checksum(other);
    auto embedded=frame(0x5B5A5B5A);
    std::vector<std::uint8_t> stream{0,0xFF,0x72,0x5A,0xFF,0,0};
    stream.insert(stream.end(),other.begin(),other.end());
    stream.insert(stream.end(),embedded.begin(),embedded.end());
    stream.insert(stream.end(),v.begin(),v.end());
    p.reset(); poses.clear(); p.push(stream,poses);
    check(poses.size()==2 && p.stats().other_frames==1,"mixed frames, embedded SOF, garbage");
    auto bad=v; bad.back()^=1;
    p.reset(); poses.clear(); p.push(bad,poses); p.push(v,poses);
    check(poses.size()==1 && p.stats().bad_crc16>0,"CRC16 recovery");
    bad=v; bad[3]^=1;
    p.reset(); poses.clear(); p.push(bad,poses); p.push(v,poses);
    check(poses.size()==1 && p.stats().bad_crc8>0,"CRC8 recovery");
    bad=v; bad[1]=29; bad[3]=calibration::crc8(bad.data(),3);
    p.reset(); poses.clear(); p.push(bad,poses); p.push(v,poses);
    check(poses.size()==1 && p.stats().invalid_length>0,"wrong downlink length");
    for (const auto f:{0.F,2.F,std::numeric_limits<float>::quiet_NaN()}) {
      bad=v; put_f32(bad,8,f); checksum(bad);
      p.reset(); poses.clear(); p.push(bad,poses);
      check(poses.empty() && p.stats().invalid_payload==1,"invalid quaternion accepted");
    }
    // Direct q must win; the receive-boundary record converts q/scalars to SP FLU once.
    calibration::ImuPose raw; raw.q_wxyz={0.9238795F,0,0.3826834F,0};
    raw.pitch_rad=-1;
    const auto q=calibration::mcu_quaternion_to_sp(calibration::pose_quaternion(raw));
    const auto json=calibration::pose_record(raw,12,345,false);
    check(q.angularDistance(calibration::quaternion_from_record(json))<1e-12,"JSON quaternion roundtrip");
    check(json["attitude_frame"].get<std::string>()=="sp_flu","missing SP frame marker");
    check(std::abs(json["pitch_rad"].get<double>()-1.0)<1e-9,"SP scalar pitch sign");
    check(calibration::display_ypr(q)[1]<0,"SP pitch sign was reapplied");
    auto invalid=json; invalid["attitude_source"]="euler_rad";
    bool rejected=false; try { calibration::quaternion_from_record(invalid); } catch (...) { rejected=true; }
    check(rejected,"wrong schema accepted");
    using Guard=calibration::PoseStreamGuard;
    const auto t=Guard::Clock::now();
    Guard guard;
    check(guard.observe(0xFFFFFFF0U,t)==Guard::Result::accepted,"initial clock");
    check(guard.observe(4,t+std::chrono::milliseconds(20))==Guard::Result::accepted,"uint32 wrap");
    check(guard.observe(4,t+std::chrono::milliseconds(40))==Guard::Result::duplicate,"duplicate clock");
    check(guard.observe(3,t+std::chrono::milliseconds(60))==Guard::Result::reference_lost,"clock rollback");
    check(guard.observe(24,t+std::chrono::milliseconds(80))==Guard::Result::reference_lost,"reset must latch");
    Guard gap;
    gap.observe(100,t);
    check(gap.observe(120,t+std::chrono::milliseconds(1200))==Guard::Result::reference_lost,"host outage");
    calibration::PoseBuffer history;
    double motion=0, dt=0; int count=0; bool covered=false;
    calibration::PoseSample sample;
    sample.received_at=t;
    history.push(sample,true);
    sample.received_at=t+std::chrono::milliseconds(20); history.push(sample,true);
    sample.received_at=t+std::chrono::milliseconds(40); history.push(sample,true);
    history.motion_within(sample.received_at,300,motion,count,covered);
    check(!covered,"three samples must not bypass full 300ms coverage");
    for (int ms=60; ms<=340; ms+=20) {
      sample.received_at=t+std::chrono::milliseconds(ms);
      history.push(sample,true);
    }
    history.motion_within(sample.received_at,300,motion,count,covered);
    check(covered && count>=16 && motion<1e-9,"stationary window coverage");
    sample.q=Eigen::Quaterniond(Eigen::AngleAxisd(0.02,Eigen::Vector3d::UnitY()));
    sample.received_at=t+std::chrono::milliseconds(360); history.push(sample,true);
    history.motion_within(sample.received_at,300,motion,count,covered);
    check(covered && motion>1,"motion inside window must reject stillness");
    history.clear_on_reset();
    for (int ms : {0,20,500,520}) {
      sample.received_at=t+std::chrono::milliseconds(ms); history.push(sample,true);
    }
    history.motion_within(sample.received_at,300,motion,count,covered);
    check(!covered,"large gaps must not count as continuous stillness");
    calibration::PoseSample matched;
    check(history.lookup_nearest(t+std::chrono::milliseconds(510),100,matched,dt)
          && std::abs(dt)==10,"image/pose nearest match");
    std::cout<<"PASS: framing, mixed IDs, CRCs, q schema, zero bullet speed, clock wrap/reset/outage\n";
    return 0;
  } catch(const std::exception & e) {
    std::cerr<<"FAIL: "<<e.what()<<'\n'; return 1;
  }
}
