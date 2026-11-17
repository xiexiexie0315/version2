#include "rmoss_gz_base/hnu2027_robot_base_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(rmoss_gz_base::make_hnu2027_robot_base());
  rclcpp::shutdown();
  return 0;
}
