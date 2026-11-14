#include "tunnel_traversal_server.hpp"

int main(int argc,char**argv){rclcpp::init(argc,argv);rclcpp::spin(std::make_shared<hnu2027_tunnel_traversal::Mission>());
rclcpp::shutdown();return 0;}
