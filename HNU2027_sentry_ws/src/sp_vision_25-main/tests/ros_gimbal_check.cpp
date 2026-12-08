#include <atomic>
#include <cmath>
#include <functional>
#include <iostream>
#include <mutex>
#include "io/ros2/ros_gimbal.hpp"
#include "tasks/auto_aim/mpc_controller.hpp"
#include "tools/math_tools.hpp"
using namespace std::chrono_literals;
static void require(bool value, const char * what)
{ if (!value) throw std::runtime_error(what); }
static void wait_until(std::function<bool()> predicate)
{
  const auto end=std::chrono::steady_clock::now()+2s;
  while(std::chrono::steady_clock::now()<end) {
    if(predicate()) return;
    std::this_thread::sleep_for(5ms);
  }
  throw std::runtime_error("ROS check timed out");
}
struct Peer
{
  rclcpp::Node::SharedPtr node=std::make_shared<rclcpp::Node>("standpp_test_peer");
  rclcpp::executors::SingleThreadedExecutor executor;
  rclcpp::Publisher<pb_rm_interfaces::msg::AutoAimData>::SharedPtr pub;
  rclcpp::Subscription<pb_rm_interfaces::msg::AutoAimCmd>::SharedPtr sub;
  rclcpp::TimerBase::SharedPtr timer;
  std::thread thread;
  std::atomic<int> mode{1};
  std::atomic<bool> enabled{true};
  const std::chrono::steady_clock::time_point anchor=std::chrono::steady_clock::now();
  std::mutex mutex;
  std::vector<pb_rm_interfaces::msg::AutoAimCmd> commands;
  Peer()
  {
    pub=node->create_publisher<pb_rm_interfaces::msg::AutoAimData>("serial/auto_aim",10);
    sub=node->create_subscription<pb_rm_interfaces::msg::AutoAimCmd>("cmd_auto_aim",10,[this](pb_rm_interfaces::msg::AutoAimCmd::SharedPtr msg) {
      std::lock_guard<std::mutex> lock(mutex); commands.push_back(*msg);
    });
    timer=node->create_wall_timer(2ms,[this] {
      if(!enabled) return;
      const auto stamp=std::chrono::steady_clock::now()-20ms;
      const auto yaw=std::chrono::duration<double>(stamp-anchor).count()*0.5;
      pb_rm_interfaces::msg::AutoAimData msg;
      msg.header.stamp=node->now()-rclcpp::Duration::from_nanoseconds(20000000);
      msg.mode=mode;
      msg.q={float(std::cos(yaw/2)),0,0,float(std::sin(yaw/2))};
      msg.yaw=0.2;msg.yaw_vel=0.3;msg.pitch=-0.1;msg.pitch_vel=-0.2;
      msg.bullet_speed=22;msg.bullet_count=17;
      pub->publish(msg);
    });
    executor.add_node(node);thread=std::thread([this]{executor.spin();});
  }
  ~Peer(){executor.cancel();thread.join();}
};
static int check(const std::string & config)
{
  Peer peer;
  io::RosGimbal gimbal;
  wait_until([&]{return peer.sub->get_publisher_count()>0;});
  auto state=gimbal.state();
  require(gimbal.mode()==io::GimbalMode::AUTO_AIM,"Mode mapping failed");
  require(std::abs(state.yaw-0.2)<1e-5 && std::abs(state.yaw_vel-0.3)<1e-5 &&
          std::abs(state.pitch+0.1)<1e-5 && std::abs(state.pitch_vel+0.2)<1e-5 &&
          state.bullet_speed==22 && state.bullet_count==17,"Feedback field mapping failed");
  std::this_thread::sleep_for(80ms);
  const auto stamp=std::chrono::steady_clock::now()-40ms;
  const auto q=gimbal.q(stamp);
  const auto actual=tools::eulers(q,2,1,0)[0];
  const auto expected=std::chrono::duration<double>(stamp-peer.anchor).count()*0.5;
  require(std::abs(tools::limit_rad(actual-expected))<0.003,"header.stamp / steady_clock alignment failed");
  for(int mode : {0,1,2}) {
    size_t count;
    {std::lock_guard<std::mutex> lock(peer.mutex);count=peer.commands.size();}
    gimbal.send(mode!=0,mode==2,0.2,0.3,0.4,-0.1,-0.2,-0.3);
    wait_until([&]{std::lock_guard<std::mutex> lock(peer.mutex);return peer.commands.size()>count;});
    std::lock_guard<std::mutex> lock(peer.mutex);
    const auto & msg=peer.commands.back();
    require(msg.mode==mode && std::abs(msg.yaw-0.2)<1e-5 && std::abs(msg.yaw_vel-0.3)<1e-5 &&
      std::abs(msg.yaw_acc-0.4)<1e-5 && std::abs(msg.pitch+0.1)<1e-5 &&
      std::abs(msg.pitch_vel+0.2)<1e-5 && std::abs(msg.pitch_acc+0.3)<1e-5,"Command field mapping failed");
  }
  auto_aim::MpcController controller(config,gimbal);
  for(int i=0;i<20;++i) {
    controller.update(auto_aim::Target(3,1,0.2,0.1),std::chrono::steady_clock::now());
    std::this_thread::sleep_for(10ms);
  }
  require(controller.output().plan.control,"ROS MPC failed to control fresh target");
  std::this_thread::sleep_for(150ms);
  require(!controller.output().plan.control,"Existing target expiry behavior changed");
  peer.mode=0;
  std::this_thread::sleep_for(20ms);
  require(gimbal.mode()==io::GimbalMode::IDLE,"IDLE mapping failed");
  peer.enabled=false;
  std::this_thread::sleep_for(150ms);
  require(!gimbal.feedback_fresh(),"Existing feedback expiry behavior changed");
  controller.stop();
  std::cout << "PASS ROS feedback, all command fields/modes, timestamp conversion/interpolation, MPC and existing expiry rules\n";
  return 0;
}
static int bridge_probe()
{
  io::RosGimbal gimbal;
  const auto state=gimbal.state();
  require(state.bullet_count==17 && state.bullet_speed==22 &&
      std::abs(state.yaw-0.2)<1e-5 && std::abs(state.pitch+0.1)<1e-5,"standpp feedback mismatch");
  const auto q=gimbal.q(std::chrono::steady_clock::now());
  require(std::abs(q.w()-1)<1e-6,"standpp quaternion mismatch");
  for(int mode : {2,1,0}) {
    for(int i=0;i<15;++i) {
      gimbal.send(mode!=0,mode==2,0.2,0.3,0.4,-0.1,-0.2,-0.3);
      std::this_thread::sleep_for(10ms);
    }
  }
  std::cout << "PASS RosGimbal -> standpp -> serial and serial -> standpp -> RosGimbal\n";
  return 0;
}
int main(int argc,char ** argv)
{
  rclcpp::init(argc,argv);
  int result=0;
  try {
    result=argc>1 && std::string(argv[1])=="--bridge-probe"
      ? bridge_probe() : check(argc>1 ? argv[1] : "configs/standard_mpc.yaml");
  } catch(const std::exception & e) {std::cerr << "FAIL " << e.what() << std::endl;result=1;}
  rclcpp::shutdown();return result;
}
