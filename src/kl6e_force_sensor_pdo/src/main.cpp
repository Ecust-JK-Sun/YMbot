#include "kl6e_force_sensor_pdo/pdo_publisher.hpp"
#include <iostream>

int main(int argc,char** argv) {
  rclcpp::init(argc,argv);
  int result=0;
  try {
    auto node=std::make_shared<kl6e_pdo::Publisher>();
    rclcpp::spin(node);
    result=node->failed() ? 1 : 0;
  } catch (const std::exception& error) {
    std::cerr<<"PDO publisher failed: "<<error.what()<<'\n'; result=1;
  }
  if (rclcpp::ok()) rclcpp::shutdown();
  return result;
}
