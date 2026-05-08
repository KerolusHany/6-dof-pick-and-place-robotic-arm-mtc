#include <rclcpp/rclcpp.hpp>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit_msgs/msg/collision_object.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <geometry_msgs/msg/pose.hpp>

int main(int argc, char* argv[])
{
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("add_scene");
  moveit::planning_interface::PlanningSceneInterface planning_scene_interface;

  std::vector<moveit_msgs::msg::CollisionObject> collision_objects;
  collision_objects.resize(2);

  collision_objects[1].id = "box";
  collision_objects[1].header.frame_id = "base_link";

  shape_msgs::msg::SolidPrimitive box_primitive;
  box_primitive.type = box_primitive.BOX;
  box_primitive.dimensions = {0.03, 0.03, 0.08};

  geometry_msgs::msg::Pose box_pose;
  box_pose.orientation.w = 1.0;
  box_pose.position.x = -0.01;
  box_pose.position.y = 0.15;
  box_pose.position.z = 0.00;

  collision_objects[1].primitives.push_back(box_primitive);
  collision_objects[1].primitive_poses.push_back(box_pose);
  collision_objects[1].operation = collision_objects[1].ADD;

  planning_scene_interface.applyCollisionObjects(collision_objects);

  RCLCPP_INFO(node->get_logger(), "Scene added successfully");
  rclcpp::shutdown();
  return 0;
}