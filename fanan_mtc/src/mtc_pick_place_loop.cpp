#include <rclcpp/rclcpp.hpp>

#include <moveit/task_constructor/task.h>
#include <moveit/task_constructor/stages/current_state.h>
#include <moveit/task_constructor/stages/move_to.h>
#include <moveit/task_constructor/stages/modify_planning_scene.h>
#include <moveit/task_constructor/solvers/joint_interpolation.h>

#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit_msgs/msg/collision_object.hpp>
#include <moveit_msgs/msg/move_it_error_codes.hpp>

#include <shape_msgs/msg/solid_primitive.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include <chrono>
#include <thread>
#include <string>

static const rclcpp::Logger LOGGER = rclcpp::get_logger("mtc_industrial_loop");

namespace mtc = moveit::task_constructor;

class MTCLoop
{
public:
  MTCLoop()
  {
    node_ = std::make_shared<rclcpp::Node>("mtc_industrial_loop");
  }

  rclcpp::Node::SharedPtr getNode() { return node_; }

  // ---------------- STATE SYNC ----------------
  bool waitForRobotState()
  {
    RCLCPP_INFO(LOGGER, "Waiting for valid robot state...");

    auto start = node_->now();

    while (rclcpp::ok())
    {
      auto msg = rclcpp::topic::wait_for_message<sensor_msgs::msg::JointState>(
        "/joint_states", *node_, std::chrono::milliseconds(300));

      if (msg && !msg->position.empty())
      {
        RCLCPP_INFO(LOGGER, "Robot state OK");
        return true;
      }

      if ((node_->now() - start).seconds() > 3.0)
      {
        RCLCPP_ERROR(LOGGER, "Robot state timeout!");
        return false;
      }
    }
    return false;
  }

  // ---------------- SCENE ----------------
  void addBox(const std::string &name, double x, double y, double z)
  {
    moveit_msgs::msg::CollisionObject obj;
    obj.id = name;
    obj.header.frame_id = "base_link";

    shape_msgs::msg::SolidPrimitive box;
    box.type = box.BOX;
    box.dimensions = {0.03, 0.03, 0.08};

    geometry_msgs::msg::Pose pose;
    pose.orientation.w = 1.0;
    pose.position.x = x;
    pose.position.y = y;
    pose.position.z = z;

    obj.primitives.push_back(box);
    obj.primitive_poses.push_back(pose);
    obj.operation = obj.ADD;

    planning_scene_interface_.applyCollisionObject(obj);
  }

  bool waitForObject(const std::string &name)
  {
    auto start = node_->now();

    while ((node_->now() - start).seconds() < 2.0)
    {
      auto objs = planning_scene_interface_.getObjects({name});
      if (objs.find(name) != objs.end())
        return true;

      rclcpp::sleep_for(std::chrono::milliseconds(100));
    }
    return false;
  }

  void resetScene()
  {
    moveit_msgs::msg::PlanningScene scene;
    scene.is_diff = true;
    planning_scene_interface_.applyPlanningScene(scene);
  }

  // ---------------- TASK ----------------
  mtc::Task createTask(const std::string &object)
  {
    mtc::Task task;
    task.stages()->setName("industrial_mtc_task");

    task.loadRobotModel(node_);

    const std::string arm = "arm";
    const std::string hand = "gripper";
    const std::string ee = "link_6";

    auto planner = std::make_shared<mtc::solvers::JointInterpolationPlanner>();

    task.setProperty("group", arm);
    task.setProperty("eef", hand);
    task.setProperty("ik_frame", ee);

    task.add(std::make_unique<mtc::stages::CurrentState>("current state"));

    // open gripper
    {
      auto s = std::make_unique<mtc::stages::MoveTo>("open gripper", planner);
      s->setGroup(hand);
      s->setGoal({{"pinoin_joint", 0.04}});
      task.add(std::move(s));
    }

    // home
    {
      auto s = std::make_unique<mtc::stages::MoveTo>("home", planner);
      s->setGroup(arm);
      s->setGoal("home");
      task.add(std::move(s));
    }

    // pick
    {
      auto s = std::make_unique<mtc::stages::MoveTo>("pick", planner);
      s->setGroup(arm);
      s->setGoal("pick");
      task.add(std::move(s));
    }

    // allow collision
    {
      auto s = std::make_unique<mtc::stages::ModifyPlanningScene>("allow collision");
      s->allowCollisions(object, {"link_6"}, true);
      task.add(std::move(s));
    }

    // close gripper
    {
      auto s = std::make_unique<mtc::stages::MoveTo>("close gripper", planner);
      s->setGroup(hand);
      s->setGoal({{"pinoin_joint", 0.001}});
      task.add(std::move(s));
    }

    // attach
    {
      auto s = std::make_unique<mtc::stages::ModifyPlanningScene>("attach");
      s->attachObject(object, ee);
      task.add(std::move(s));
    }

    // place
    {
      auto s = std::make_unique<mtc::stages::MoveTo>("place", planner);
      s->setGroup(arm);
      s->setGoal("place");
      task.add(std::move(s));
    }

    return task;
  }

  // ---------------- CYCLE ----------------
  bool runCycle(int id)
  {
    std::string name = "box_" + std::to_string(id);

    resetScene();
    waitForRobotState();

    addBox(name, -0.01, 0.15, 0.0);

    if (!waitForObject(name))
      return false;

    auto task = createTask(name);

    try
    {
      task.init();
    }
    catch (...)
    {
      RCLCPP_ERROR(LOGGER, "Task init failed");
      return false;
    }

    bool planned = false;

    for (int i = 0; i < 3; i++)
    {
      if (task.plan(3))
      {
        planned = true;
        break;
      }
      RCLCPP_WARN(LOGGER, "Retry planning...");
    }

    if (!planned)
    {
      RCLCPP_ERROR(LOGGER, "Planning failed");
      return false;
    }

    auto result = task.execute(*task.solutions().front());

    if (result.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS)
    {
      RCLCPP_ERROR(LOGGER, "Execution failed");
      return false;
    }

    RCLCPP_INFO(LOGGER, "Cycle %d OK", id);
    return true;
  }

  // ---------------- LOOP ----------------
  void run()
  {
    int i = 0;

    while (rclcpp::ok())
    {
      if (!runCycle(i))
      {
        RCLCPP_ERROR(LOGGER, "System stopped at cycle %d", i);
        break;
      }

      i++;
      rclcpp::sleep_for(std::chrono::seconds(1));
    }
  }

private:
  rclcpp::Node::SharedPtr node_;
  moveit::planning_interface::PlanningSceneInterface planning_scene_interface_;
};

// ---------------- MAIN ----------------
int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);

  auto app = std::make_shared<MTCLoop>();

  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(app->getNode());

  std::thread spinner([&]() { exec.spin(); });

  app->run();

  rclcpp::shutdown();
  spinner.join();

  return 0;
}