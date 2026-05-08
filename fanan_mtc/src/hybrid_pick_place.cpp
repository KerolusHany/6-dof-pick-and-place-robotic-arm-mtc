#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>

class HybridPickPlace
{
public:
  HybridPickPlace(const rclcpp::Node::SharedPtr& node)
  : node_(node),
    arm_group_(node_, "arm"),
    gripper_group_(node_, "gripper")
  {
    arm_group_.setPlanningTime(5.0);
    gripper_group_.setPlanningTime(5.0);
  }

  bool openGripper()
  {
    RCLCPP_INFO(node_->get_logger(), "Opening gripper...");
    gripper_group_.setJointValueTarget(std::map<std::string, double>{
      {"pinoin_joint", 0.004}
    });
    return static_cast<bool>(gripper_group_.move());
  }

  bool closeGripper()
  {
    RCLCPP_INFO(node_->get_logger(), "Closing gripper...");
    gripper_group_.setJointValueTarget(std::map<std::string, double>{
      {"pinoin_joint", 0.0}
    });
    return static_cast<bool>(gripper_group_.move());
  }

  bool moveArmTo(const std::string& target_name)
  {
    RCLCPP_INFO(node_->get_logger(), "Moving arm to: %s", target_name.c_str());
    arm_group_.setNamedTarget(target_name);
    return static_cast<bool>(arm_group_.move());
  }

  void run()
  {
    if (!openGripper())
    {
      RCLCPP_ERROR(node_->get_logger(), "Failed to open gripper at start");
      return;
    }

    if (!moveArmTo("home"))
    {
      RCLCPP_ERROR(node_->get_logger(), "Failed to move to home");
      return;
    }

    if (!moveArmTo("pick"))
    {
      RCLCPP_ERROR(node_->get_logger(), "Failed to move to pick");
      return;
    }

    if (!closeGripper())
    {
      RCLCPP_ERROR(node_->get_logger(), "Failed to close gripper");
      return;
    }

    if (!moveArmTo("place"))
    {
      RCLCPP_ERROR(node_->get_logger(), "Failed to move to place");
      return;
    }

    if (!openGripper())
    {
      RCLCPP_ERROR(node_->get_logger(), "Failed to open gripper at place");
      return;
    }

    RCLCPP_INFO(node_->get_logger(), "Hybrid pick and place finished successfully");
  }

private:
  rclcpp::Node::SharedPtr node_;
  moveit::planning_interface::MoveGroupInterface arm_group_;
  moveit::planning_interface::MoveGroupInterface gripper_group_;
};

int main(int argc, char* argv[])
{
  rclcpp::init(argc, argv);

  auto node = rclcpp::Node::make_shared("hybrid_pick_place");

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread spinner([&executor]() { executor.spin(); });

  HybridPickPlace app(node);
  app.run();

  rclcpp::shutdown();
  spinner.join();
  return 0;
}