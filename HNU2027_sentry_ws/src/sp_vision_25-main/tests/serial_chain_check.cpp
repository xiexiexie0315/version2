#include <pty.h>
#include <fcntl.h>
#include <unistd.h>
#include <atomic>
#include <cmath>
#include <fstream>
#include <iostream>
#include <limits>
#include <vector>
#include <yaml-cpp/yaml.h>
#include "io/gimbal/gimbal.hpp"
#include "tasks/auto_aim/mpc_controller.hpp"
#include "tools/crc.hpp"
using namespace std::chrono_literals;
static void require(bool value, const char * what)
{ if (!value) throw std::runtime_error(what); }
int main(int argc, char ** argv)
{
  int master=-1, slave=-1;
  std::thread emulator;
  std::atomic<bool> stop{false}, invalid{false};
  std::atomic<int> mode{1}, last_command{-1}, commands{0};
  std::string config_path;
  try {
    char name[128];
    require(openpty(&master,&slave,name,nullptr,nullptr)==0,"openpty failed");
    fcntl(master,F_SETFL,O_NONBLOCK);
    auto config=YAML::LoadFile(argc>1 ? argv[1] : "configs/standard_mpc.yaml");
    config["com_port"]=std::string(name);
    config_path="/tmp/sp_serial_check_"+std::to_string(getpid())+".yaml";
    { std::ofstream out(config_path); out << config; }
    emulator=std::thread([&] {
      std::vector<uint8_t> rx;
      auto write_bytes = [&](const uint8_t * bytes, size_t size) {
        while (size && !stop) {
          const auto written = write(master, bytes, size);
          if (written > 0) { bytes += written; size -= written; }
          else std::this_thread::sleep_for(100us);
        }
      };
      int tick=0;
      while(!stop) {
        io::GimbalToVision feedback{};
        feedback.mode=mode;
        feedback.q[0]=1;
        feedback.yaw=0.2f; feedback.pitch=-0.1f; feedback.bullet_speed=22;
        feedback.bullet_count=7;
        feedback.crc16=tools::get_crc16(reinterpret_cast<uint8_t *>(&feedback),sizeof(feedback)-2);
        if(invalid) feedback.crc16^=0x1234;
        auto bytes=reinterpret_cast<uint8_t *>(&feedback);
        if(tick%7==0) {
          uint8_t noise[]{0x00,'S',0x11}; write_bytes(noise,sizeof(noise));
          write_bytes(bytes,3); std::this_thread::sleep_for(100us);
          write_bytes(bytes+3,sizeof(feedback)-3);
        } else write_bytes(bytes,sizeof(feedback));
        uint8_t buffer[512];
        auto n=read(master,buffer,sizeof(buffer));
        if(n>0) rx.insert(rx.end(),buffer,buffer+n);
        while(rx.size()>=2) {
          if(rx[0]!='S'||rx[1]!='P') {rx.erase(rx.begin());continue;}
          if(rx.size()<sizeof(io::VisionToGimbal))break;
          if(!tools::check_crc16(rx.data(),sizeof(io::VisionToGimbal))) {rx.erase(rx.begin());continue;}
          last_command=rx[2]; ++commands;
          rx.erase(rx.begin(),rx.begin()+sizeof(io::VisionToGimbal));
        }
        ++tick; std::this_thread::sleep_for(2ms);
      }
    });
    {
      io::Gimbal gimbal(config_path);
      require(std::abs(gimbal.state().yaw-0.2)<1e-5,"Fragmented/noisy SP feedback decode failed");
      auto q=gimbal.q(std::chrono::steady_clock::now());
      require(std::abs(q.norm()-1)<1e-9,"Quaternion interpolation invalid");
      gimbal.send(true,false,0.3,0,0,-0.1,0,0);
      std::this_thread::sleep_for(25ms);
      require(last_command==1,"SP output serialization/CRC failed");
      auto_aim::MpcController controller(config_path,gimbal);
      for(int i=0;i<20;++i) {
        controller.update(auto_aim::Target(3,1,0.2,0.1),std::chrono::steady_clock::now());
        std::this_thread::sleep_for(10ms);
      }
      require(controller.output().plan.control,"Live target did not produce MPC control");
      std::this_thread::sleep_for(150ms);
      require(!controller.output().plan.control,"Stale target retained control");
      mode=0;
      for(int i=0;i<15;++i) {
        controller.update(auto_aim::Target(3,1,0.2,0.1),std::chrono::steady_clock::now());
        std::this_thread::sleep_for(10ms);
      }
      require(!controller.output().plan.control && last_command==0,"Idle mode retained control");
      mode=1;
      for(int i=0;i<15;++i) {
        controller.update(auto_aim::Target(3,1,0.2,0.1),std::chrono::steady_clock::now());
        std::this_thread::sleep_for(10ms);
      }
      require(controller.output().plan.control,"AUTO_AIM mode failed to resume");
      invalid=true;
      std::this_thread::sleep_for(150ms);
      require(gimbal.mode()==io::GimbalMode::IDLE,"Invalid CRC feedback remained fresh");
      require(!controller.output().plan.control,"Lost feedback retained control");
      bool timed_out=false;
      try { gimbal.q(std::chrono::steady_clock::now()); } catch(const std::exception &) { timed_out=true; }
      require(timed_out,"Missing quaternion did not time out");
      controller.stop();
    }
    stop=true; emulator.join();
    require(commands>10,"No periodic SP command stream");
    close(master); close(slave); unlink(config_path.c_str());
    std::cout << "PASS SP fragmentation/noise/CRC, quaternion sync, mode changes, stale targets, feedback timeout, shutdown; commands=" << commands << std::endl;
    return 0;
  } catch(const std::exception & e) {
    stop=true; if(emulator.joinable())emulator.join();
    if(master>=0)close(master); if(slave>=0)close(slave);
    if(!config_path.empty())unlink(config_path.c_str());
    std::cerr << "FAIL " << e.what() << std::endl; return 1;
  }
}
