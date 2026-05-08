#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit_msgs/msg/collision_object.hpp>
#include <moveit_msgs/msg/attached_collision_object.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <geometry_msgs/msg/pose.hpp>

class HybridPickPlaceScene
{
public:
  HybridPickPlaceScene(const rclcpp::Node::SharedPtr& node)
  : node_(node),
    arm_group_(node_, "arm"),
    gripper_group_(node_, "gripper")
  {
    arm_group_.setPlanningTime(5.0);
    gripper_group_.setPlanningTime(5.0);
  }

  void addCollisionObjects()
  {
    std::vector<moveit_msgs::msg::CollisionObject> collision_objects;
    collision_objects.resize(2);


    collision_objects[0].header.frame_id = "base_link";

    // Box object
    collision_objects[1].id = "box";
    collision_objects[1].header.frame_id = "base_link";

    shape_msgs::msg::SolidPrimitive box_primitive;
    box_primitive.type = box_primitive.BOX;
    box_primitive.dimensions = {0.03, 0.03, 0.08};

    geometry_msgs::msg::Pose box_pose;
    box_pose.orientation.w = 1.0;
    box_pose.position.x = -0.01;
    box_pose.position.y = 0.1;
    box_pose.position.z = 0.00;

    collision_objects[1].primitives.push_back(box_primitive);
    collision_objects[1].primitive_poses.push_back(box_pose);
    collision_objects[1].operation = collision_objects[1].ADD;

    planning_scene_interface_.applyCollisionObjects(collision_objects);

    RCLCPP_INFO(node_->get_logger(), "Added table and box to planning scene");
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

  void attachBox()
  {
    arm_group_.attachObject("box", "link_6");
    RCLCPP_INFO(node_->get_logger(), "Box attached");
  }

  void detachBox()
  {
    arm_group_.detachObject("box");
    RCLCPP_INFO(node_->get_logger(), "Box detached");
  }

  void run()
  {
    addCollisionObjects();
    rclcpp::sleep_for(std::chrono::seconds(1));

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

    attachBox();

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

    detachBox();

    RCLCPP_INFO(node_->get_logger(), "Hybrid pick and place with scene finished successfully");
  }

private:
  rclcpp::Node::SharedPtr node_;
  moveit::planning_interface::MoveGroupInterface arm_group_;
  moveit::planning_interface::MoveGroupInterface gripper_group_;
  moveit::planning_interface::PlanningSceneInterface planning_scene_interface_;
};

int main(int argc, char* argv[])
{
  rclcpp::init(argc, argv);

  auto node = rclcpp::Node::make_shared("hybrid_pick_place_scene");

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread spinner([&executor]() { executor.spin(); });

  HybridPickPlaceScene app(node);
  app.run();

  rclcpp::shutdown();
  spinner.join();
  return 0;
}