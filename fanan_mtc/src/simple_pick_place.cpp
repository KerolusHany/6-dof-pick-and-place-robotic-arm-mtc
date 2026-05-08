#include <rclcpp/rclcpp.hpp>

#include <moveit/task_constructor/task.h>
#include <moveit/task_constructor/container.h>
#include <moveit/task_constructor/stages/current_state.h>
#include <moveit/task_constructor/stages/move_to.h>
#include <moveit/task_constructor/solvers/joint_interpolation.h>

static const rclcpp::Logger LOGGER = rclcpp::get_logger("fanan_mtc");

namespace mtc = moveit::task_constructor;

class SimplePickPlaceDemo
{
public:
  SimplePickPlaceDemo(const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
  {
    node_ = std::make_shared<rclcpp::Node>("simple_pick_place_demo", options);
  }

  rclcpp::Node::SharedPtr getNode() const
  {
    return node_;
  }

  mtc::Task createTask()
  {
    mtc::Task task;
    task.stages()->setName("simple pick place task");

    task.loadRobotModel(node_);

    const std::string arm_group = "arm";
    const std::string hand_group = "gripper";

    task.setProperty("group", arm_group);
    task.setProperty("eef", hand_group);
    task.setProperty("ik_frame", "link_6");

    auto arm_planner = std::make_shared<mtc::solvers::JointInterpolationPlanner>();
    auto hand_planner = std::make_shared<mtc::solvers::JointInterpolationPlanner>();

    task.add(std::make_unique<mtc::stages::CurrentState>("current state"));

    {
      auto stage = std::make_unique<mtc::stages::MoveTo>("move to home", arm_planner);
      stage->setGroup(arm_group);
      stage->setGoal("home");
      task.add(std::move(stage));
    }

    {
      auto stage = std::make_unique<mtc::stages::MoveTo>("move to pick", arm_planner);
      stage->setGroup(arm_group);
      stage->setGoal("pick");
      task.add(std::move(stage));
    }

    {
      auto stage = std::make_unique<mtc::stages::MoveTo>("move to place", arm_planner);
      stage->setGroup(arm_group);
      stage->setGoal("place");
      task.add(std::move(stage));
    }

    return task;
  }

  void doTask()
  {
    auto task = createTask();

    try
    {
      task.init();
    }
    catch (const mtc::InitStageException& e)
    {
      RCLCPP_ERROR_STREAM(LOGGER, e);
      return;
    }

    if (!task.plan(5))
    {
      RCLCPP_ERROR(LOGGER, "Task planning failed");
      return;
    }

    RCLCPP_INFO(LOGGER, "Task planning succeeded, executing...");
    auto result = task.execute(*task.solutions().front());
    if (result.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS)
    {
      RCLCPP_ERROR(LOGGER, "Task execution failed");
      return;
    }

    RCLCPP_INFO(LOGGER, "Task execution finished successfully");
  }

private:
  rclcpp::Node::SharedPtr node_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);

  auto app = std::make_shared<SimplePickPlaceDemo>();
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(app->getNode());

  std::thread spin_thread([&executor]() { executor.spin(); });

  app->doTask();

  rclcpp::shutdown();
  spin_thread.join();
  return 0;
}