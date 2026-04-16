#include "pw_for_livox/pw_for_livox_simu.hpp"

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CloudAccumulator>());
  rclcpp::shutdown();
  return 0;
}