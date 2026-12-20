#include "calibration/ros_pose_source.hpp"
#include "calibration/pose_record.hpp"
#include <iostream>
#include <limits>
#include <thread>
void check(bool ok,const char * message){if(!ok)throw std::runtime_error(message);}
int main(int argc,char ** argv)
{
  rclcpp::init(argc,argv);
  try {
    auto publisher_node=std::make_shared<rclcpp::Node>("synthetic_handeye_bridge");
    auto publisher=publisher_node->create_publisher<pb_rm_interfaces::msg::AutoAimData>(
      "/handeye_test/auto_aim",10);
    calibration::PoseBuffer buffer;
    calibration::RosSourceConfig cfg;
    cfg.topic="/handeye_test/auto_aim";cfg.node_name="tested_handeye_receiver";
    cfg.first_pose_timeout_ms=5000;
    calibration::RosPoseSource source(cfg,buffer);
    pb_rm_interfaces::msg::AutoAimData msg;
    msg.header.frame_id="gimbal_pitch_odom";
    msg.q={0.9950042F,0,0.0998334F,0};
    msg.pitch=-0.7F;msg.bullet_speed=0; // q is authoritative, not this diagnostic field.
    const auto publish_fresh=[&]{
      msg.header.stamp=(publisher_node->now()-rclcpp::Duration::from_seconds(0.005));
      publisher->publish(msg);
      rclcpp::spin_some(publisher_node);
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    };
    for(int i=0;i<70 && source.stats().accepted<5;++i)publish_fresh();
    check(source.wait_for_first_pose(),"real ROS subscription got no pose");
    calibration::PoseSample latest;
    check(buffer.get_latest(latest),"buffer empty");
    check(latest.ros_header_stamp_ns>0 && latest.callback_steady_ns>0,"real callback stamps missing");
    check(latest.message_age_ms>=0 && latest.message_age_ms<100,"callback age invalid");
    const auto record=calibration::ros_pose_record(latest,false);
    check(record["sample_time_ms"].is_null() && record["protocol"]=="ros2_auto_aim","bad saved origin");
    check(record["attitude_frame"]=="sp_flu","missing SP receive-frame marker");
    check(latest.q.y()<0 && calibration::display_ypr(latest.q)[1]<0,
          "ROS receive did not convert q pitch to SP FLU");
    const auto count=source.stats().accepted;
    msg.header.stamp=publisher_node->now()-rclcpp::Duration::from_seconds(0.5);
    for(int i=0;i<5;++i){publisher->publish(msg);std::this_thread::sleep_for(std::chrono::milliseconds(20));}
    check(source.stats().stale>0 && source.stats().accepted==count,"late ROS queue refreshed source");
    msg.header.stamp.sec=0;msg.header.stamp.nanosec=0;
    publisher->publish(msg);std::this_thread::sleep_for(std::chrono::milliseconds(30));
    check(source.stats().invalid>0,"zero stamp not rejected");
    msg.q[0]=std::numeric_limits<float>::quiet_NaN();
    publish_fresh();
    msg.q={0.9950042F,0,0.0998334F,0};
    for(int i=0;i<5;++i)publish_fresh();
    check(!source.lost(),"valid stream failed before conflict test");
    // The tested source must never create application command publishers.
    check(publisher_node->count_publishers("/cmd_auto_aim")==0 &&
          publisher_node->count_publishers("/cmd_vel")==0,"receiver created control publishers");
    auto conflicting=publisher_node->create_publisher<pb_rm_interfaces::msg::AutoAimData>(
      cfg.topic,10);
    for(int i=0;i<40 && !source.lost();++i)publish_fresh();
    check(source.lost(),"multiple publishers not detected");
    check(!buffer.get_latest(latest),"faulted stream left a usable pose");
    std::cout<<"PASS: real ROS messages, timestamp preservation, stale/zero/NaN checks, no control publishers, source conflict\n";
    rclcpp::shutdown();
    return 0;
  }catch(const std::exception & e){std::cerr<<"FAIL: "<<e.what()<<'\n';rclcpp::shutdown();return 1;}
}
