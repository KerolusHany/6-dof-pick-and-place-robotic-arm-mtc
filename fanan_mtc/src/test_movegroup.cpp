#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("test_movegroup");

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread spinner([&executor]() { executor.spin(); });

  moveit::planning_interface::MoveGroupInterface arm_group(node, "arm");

  arm_group.setPlanningTime(5.0);

  RCLCPP_INFO(node->get_logger(), "Moving to home...");
  arm_group.setNamedTarget("home");
  bool ok1 = static_cast<bool>(arm_group.move());

  RCLCPP_INFO(node->get_logger(), "Moving to pick...");
  arm_group.setNamedTarget("pick");
  bool ok2 = static_cast<bool>(arm_group.move());

  auto pick_pose = arm_group.getCurrentPose("link_6").pose;
  RCLCPP_INFO(node->get_logger(), "pick link_6 pose:");
  RCLCPP_INFO(node->get_logger(), "x = %f", pick_pose.position.x);
  RCLCPP_INFO(node->get_logger(), "y = %f", pick_pose.position.y);
  RCLCPP_INFO(node->get_logger(), "z = %f", pick_pose.position.z);

  RCLCPP_INFO(node->get_logger(), "Moving to place...");
  arm_group.setNamedTarget("place");
  bool ok3 = static_cast<bool>(arm_group.move());

  auto place_pose = arm_group.getCurrentPose("link_6").pose;
  RCLCPP_INFO(node->get_logger(), "place link_6 pose:");
  RCLCPP_INFO(node->get_logger(), "x = %f", place_pose.position.x);
  RCLCPP_INFO(node->get_logger(), "y = %f", place_pose.position.y);
  RCLCPP_INFO(node->get_logger(), "z = %f", place_pose.position.z);

  RCLCPP_INFO(node->get_logger(), "Results: home=%d pick=%d place=%d", ok1, ok2, ok3);

  rclcpp::shutdown();
  spinner.join();
  return 0;
}