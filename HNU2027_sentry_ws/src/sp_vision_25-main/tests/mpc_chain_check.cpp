#include <cmath>
#include <iostream>
#include <fstream>
#include <limits>
#include <openvino/openvino.hpp>
#include "tasks/auto_aim/planner/planner.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_aim/yolo.hpp"
#include "tools/trajectory.hpp"
#include "tools/math_tools.hpp"

static void require(bool value, const char * what)
{ if (!value) throw std::runtime_error(what); }
int main(int argc, char ** argv)
{
  try {
    const std::string config = argc > 1 ? argv[1] : "configs/standard_mpc.yaml";
    require(std::isnan(tools::limit_rad(std::numeric_limits<double>::infinity())), "Inf angle normalization must return without hanging");
    require(std::abs(tools::limit_rad(1000000.0)) <= CV_PI, "Large angle normalization failed");
    auto_aim::Solver solver(config);
    auto_aim::Tracker tracker(config, solver);
    auto now = std::chrono::steady_clock::now();
    std::list<auto_aim::Armor> none;
    require(tracker.track(none, now).empty(), "Empty initial tracking must return no target");
    require(tracker.track(none, now+std::chrono::milliseconds(10)).empty(), "Empty tracking is stable");
    auto_aim::Planner planner(config);
    require(!planner.plan(std::optional<auto_aim::Target>{}, 22).control, "Missing target must release control");
    auto_aim::Target synthetic(3, 1, 0.2, 0.1);
    auto plan = planner.plan(synthetic, 22);
    require(plan.control && std::isfinite(plan.yaw) && std::isfinite(plan.pitch), "Valid synthetic MPC target failed");
    require(!planner.plan(synthetic, std::numeric_limits<double>::quiet_NaN()).control, "NaN bullet speed must be rejected");
    require(!planner.plan(synthetic, 0).control, "Zero bullet speed must be rejected");
    auto_aim::Target unreachable(1000, 1, 0.2, 0.1);
    require(!planner.plan(unreachable, 22).control, "Unreachable target must be rejected");
    require(tools::Trajectory(22, 0, 0).unsolvable, "Zero-range ballistic input must be rejected");
    std::vector<cv::Point2f> keypoints{{600,400},{650,400},{650,450},{600,450}};
    auto_aim::Armor armor(0, 2, 0.99f, cv::Rect(600,400,50,50), keypoints);
    armor.type = auto_aim::ArmorType::big;
    armor.name = auto_aim::ArmorName::three;
    armor.xyz_in_world = {3, 0, 0}; armor.ypr_in_world = {0, 0, 0};
    armor.ypd_in_world = {0, 0, 3};
    Eigen::VectorXd p0 = Eigen::VectorXd::Ones(11);
    auto_aim::Target balance(armor, now, 0.2, 2, p0);
    balance.update(armor); // Formerly accessed a nonexistent third armor.
    require(balance.ekf_x().allFinite(), "Two-armor update must remain finite");
    std::cout << "PASS tracking, two-armor matching, MPC and invalid ballistic inputs\n";
    if (argc > 2 && std::string(argv[2]) == "--models") {
      ov::Core core;
      std::cout << "OpenVINO devices:";
      for (const auto & device : core.get_available_devices()) std::cout << " " << device;
      std::cout << std::endl;
      auto_aim::YOLO yolo(config, false);
      cv::VideoCapture video("assets/demo/demo.avi");
      require(video.isOpened(), "Demo video unavailable");
      int detections=0, targets=0, plans=0, red=0, blue=0;
      std::ifstream poses("assets/demo/demo.txt");
      require(poses.is_open(), "Demo quaternion file unavailable");
      tracker.reset();
      for (int i=0; i<30; ++i) {
        cv::Mat img; require(video.read(img), "Demo video ended early");
        double t,w,x,y,z;
        require(bool(poses >> t >> w >> x >> y >> z), "Demo pose data ended early");
        solver.set_R_gimbal2world(Eigen::Quaterniond(w,x,y,z));
        auto armors=yolo.detect(img, i); detections+=armors.size();
        for (const auto & armor : armors) {
          red+=armor.color==auto_aim::Color::red; blue+=armor.color==auto_aim::Color::blue;
        }
        // Test fixture may contain the opposite team to the live configuration.
        // Only this offline check bypasses enemy-color filtering; live control never does.
        auto stamp=now+std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(t));
        auto found=tracker.track(armors, stamp, false);
        targets+=found.size();
        if (!found.empty() && planner.plan(found.front(),22).control) ++plans;
      }
      require(targets>0 && plans>0, "Real model fixture did not complete tracking-to-MPC");
      std::cout << "PASS 30 real-model inference frames (fixture color filter disabled); red=" << red << " blue=" << blue << " detections=" << detections
                << " tracked=" << targets << " plans=" << plans << std::endl;
    }
    return 0;
  } catch(const std::exception & e) {
    std::cerr << "FAIL " << e.what() << std::endl; return 1;
  }
}
