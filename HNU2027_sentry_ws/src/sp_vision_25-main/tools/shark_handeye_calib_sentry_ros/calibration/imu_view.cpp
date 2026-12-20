#include "ros_config.hpp"
#include "pose_record.hpp"
#include <csignal>
#include <iomanip>
#include <iostream>
#include <thread>
namespace {
volatile std::sig_atomic_t stop_requested=0;
void on_signal(int) { stop_requested=1; }
}
int main(int argc,char ** argv)
{
  try {
    std::string config="configs/calibration_session.yaml",topic;
    double duration=0;
    for(int i=1;i<argc;++i) {
      std::string arg=argv[i];
      if(arg=="--help" || arg=="-h") {
        std::cout<<"imu_view [--session-config FILE] [--topic /serial/auto_aim] [--duration SECONDS]\n"
                   "ROS subscriber only; does not open the C-board serial port or camera.\n";
        return 0;
      }
      if(i+1>=argc) throw std::runtime_error("missing option value: "+arg);
      if(arg=="--session-config") config=argv[++i];
      else if(arg=="--topic") topic=argv[++i];
      else if(arg=="--duration") duration=std::stod(argv[++i]);
      else throw std::runtime_error("unknown ROS viewer option: "+arg);
    }
    if(!std::isfinite(duration) || duration<0) throw std::runtime_error("invalid duration");
    auto cfg=calibration::load_ros_config(config);
    cfg.node_name="handeye_imu_view";
    if(!topic.empty())cfg.topic=topic;
    calibration::PoseBuffer buffer;
    calibration::RosPoseSource source(cfg,buffer);
    std::signal(SIGINT,on_signal);
    std::signal(SIGTERM,on_signal);
    std::cout<<"ROS RX "<<cfg.topic<<" type=pb_rm_interfaces/msg/AutoAimData\n"
               "Header=bridge host publish time; MCU time and CRC statistics unavailable.\n"
               "q/yaw/pitch are converted once at receive to SP FLU.\n";
    if(!source.wait_for_first_pose()) {
      auto st=source.stats();
      throw std::runtime_error("no valid pose; publishers="+std::to_string(st.publishers)+
        " received="+std::to_string(st.received)+" invalid="+std::to_string(st.invalid)+
        " stale="+std::to_string(st.stale)+" future="+std::to_string(st.future)+" "+st.fault);
    }
    using Clock=calibration::Clock;
    const auto start=Clock::now();
    auto last_report=start;
    std::uint64_t previous_count=0;
    while(!stop_requested) {
      const auto now=Clock::now();
      const auto stats=source.stats();
      if(stats.reference_lost)throw std::runtime_error("REFERENCE LOST: "+stats.fault);
      const double seconds=std::chrono::duration<double>(now-last_report).count();
      if(seconds>=0.5) {
        calibration::PoseSample sample;
        if(buffer.get_latest(sample)) {
          const double age=std::chrono::duration<double,std::milli>(now-sample.received_at).count();
          const Eigen::Vector3d ypr=calibration::display_ypr(sample.q)*57.29577951308232;
          const auto sp=calibration::mcu_pose_to_sp(sample.raw);
          double norm2=0;for(float v:sample.raw.q_wxyz)norm2+=double(v)*v;
          std::cout<<std::fixed<<std::setprecision(2)
            <<"rate="<<(stats.accepted-previous_count)/seconds<<"Hz received="<<stats.received
            <<" accepted="<<stats.accepted<<" publishers="<<stats.publishers
            <<" invalid="<<stats.invalid<<" stale="<<stats.stale<<" future="<<stats.future
            <<" duplicate="<<stats.duplicate<<" age="<<age<<"ms"
            <<(age<=cfg.maximum_pose_age_ms?" FRESH":" STALE")
            <<"\n  ros_header_stamp_ns="<<sample.ros_header_stamp_ns
            <<" message_age_at_callback="<<sample.message_age_ms<<"ms MCU=unavailable CRC=unavailable"
            <<"\n  q_wxyz=["<<std::setprecision(7)<<sample.q.w()<<","<<sample.q.x()<<","
            <<sample.q.y()<<","<<sample.q.z()<<"] raw_norm="<<std::sqrt(norm2)
            <<"\n  ZYX_from_q_deg=["<<ypr.transpose()<<"] yaw/pitch_deg=["
            <<sp.yaw_rad*57.295779513<<","<<sp.pitch_rad*57.295779513<<"]"
            <<"\n  yaw/pitch_vel_rad_s=["<<sp.yaw_velocity_rad_s<<","
            <<sp.pitch_velocity_rad_s<<"] bullet_speed_m_s="<<sp.bullet_speed_m_s<<std::endl;
        }
        previous_count=stats.accepted;
        last_report=now;
      }
      if(duration>0 && std::chrono::duration<double>(now-start).count()>=duration) {
        calibration::PoseSample sample;
        return buffer.get_latest(sample) &&
          std::chrono::duration<double,std::milli>(now-sample.received_at).count()<=cfg.maximum_pose_age_ms?0:2;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    return 0;
  }catch(const std::exception & e){std::cerr<<"[FAIL] "<<e.what()<<'\n';return 2;}
}
