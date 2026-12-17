/// Component container with one executor thread per component that keeps every plugin library loaded until the process ends.

#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/component_manager_isolated.hpp"

extern "C" int dlclose(void * /*handle*/) noexcept
{
  return 0;
}

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  auto manager = std::make_shared<rclcpp_components::ComponentManagerIsolated<>>(executor);
  executor->add_node(manager);
  executor->spin();
  executor->remove_node(manager);
  manager.reset();
  rclcpp::shutdown();
}
