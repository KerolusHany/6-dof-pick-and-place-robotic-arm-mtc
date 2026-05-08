#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("test_gripper");

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread spinner([&executor]() { executor.spin(); });

  moveit::planning_interface::MoveGroupInterface gripper_group(node, "gripper");

  gripper_group.setPlanningTime(5.0);

  RCLCPP_INFO(node->get_logger(), "Opening gripper...");
  gripper_group.setNamedTarget("gripper_open");
  bool ok1 = static_cast<bool>(gripper_group.move());

  RCLCPP_INFO(node->get_logger(), "Closing gripper...");
  gripper_group.setNamedTarget("gripper_close");
  bool ok2 = static_cast<bool>(gripper_group.move());

  RCLCPP_INFO(node->get_logger(), "Results: open=%d close=%d", ok1, ok2);

  rclcpp::shutdown();
  spinner.join();
  return 0;
}