#include <rclcpp/rclcpp.hpp>

#include <moveit/task_constructor/task.h>
#include <moveit/task_constructor/stages/current_state.h>
#include <moveit/task_constructor/stages/move_to.h>
#include <moveit/task_constructor/stages/modify_planning_scene.h>
#include <moveit/task_constructor/solvers/joint_interpolation.h>

#include <moveit_msgs/msg/move_it_error_codes.hpp>

static const rclcpp::Logger LOGGER = rclcpp::get_logger("mtc_pick_place_basic");
namespace mtc = moveit::task_constructor;

class MTCPickPlaceBasic
{
public:
  MTCPickPlaceBasic()
  {
    node_ = std::make_shared<rclcpp::Node>("mtc_pick_place_basic");
  }

  rclcpp::Node::SharedPtr getNode() const
  {
    return node_;
  }

  mtc::Task createTask()
  {
    mtc::Task task;
    task.stages()->setName("mtc basic pick place");

    task.loadRobotModel(node_);

    const std::string arm_group = "arm";
    const std::string hand_group = "gripper";
    const std::string object_name = "box";
    const std::string attach_link = "link_6";

    const std::vector<std::string> touch_links = {
      "link_6",
      "pinoin_link",
      "tip_left_link",
      "tip_right_link"
    };

    task.setProperty("group", arm_group);
    task.setProperty("eef", hand_group);
    task.setProperty("ik_frame", attach_link);

    auto arm_planner = std::make_shared<mtc::solvers::JointInterpolationPlanner>();
    auto hand_planner = std::make_shared<mtc::solvers::JointInterpolationPlanner>();

    // 1) Current state
    task.add(std::make_unique<mtc::stages::CurrentState>("current state"));

    // 2) Open gripper
    {
      auto stage = std::make_unique<mtc::stages::MoveTo>("open gripper", hand_planner);
      stage->setGroup(hand_group);
      stage->setGoal(std::map<std::string, double>{{"pinoin_joint", 0.004}});
      task.add(std::move(stage));
    }

    // 3) Move to home
    {
      auto stage = std::make_unique<mtc::stages::MoveTo>("move to home", arm_planner);
      stage->setGroup(arm_group);
      stage->setGoal("home");
      task.add(std::move(stage));
    }

    // 4) Move to pick
    {
      auto stage = std::make_unique<mtc::stages::MoveTo>("move to pick", arm_planner);
      stage->setGroup(arm_group);
      stage->setGoal("pick");
      task.add(std::move(stage));
    }

    // 5) Allow collisions between box and gripper links
    {
      auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("allow collision hand-object");
      stage->allowCollisions(object_name, touch_links, true);
      task.add(std::move(stage));
    }

    // 6) Close gripper
    {
      auto stage = std::make_unique<mtc::stages::MoveTo>("close gripper", hand_planner);
      stage->setGroup(hand_group);
      stage->setGoal(std::map<std::string, double>{{"pinoin_joint", 0.001}});
      task.add(std::move(stage));
    }

    // 7) Attach object
    {
      auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("attach object");
      stage->attachObject(object_name, attach_link);
      task.add(std::move(stage));
    }

    // 8) Move to place
    {
      auto stage = std::make_unique<mtc::stages::MoveTo>("move to place", arm_planner);
      stage->setGroup(arm_group);
      stage->setGoal("place");
      task.add(std::move(stage));
    }

    // 9) Open gripper again
    {
      auto stage = std::make_unique<mtc::stages::MoveTo>("open gripper again", hand_planner);
      stage->setGroup(hand_group);
      stage->setGoal(std::map<std::string, double>{{"pinoin_joint", 0.004}});
      task.add(std::move(stage));
    }

    // 10) Detach object
    {
      auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("detach object");
      stage->detachObject(object_name, attach_link);
      task.add(std::move(stage));
    }

    // 11) Forbid collisions again
    {
      auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("forbid collision hand-object");
      stage->allowCollisions(object_name, touch_links, false);
      task.add(std::move(stage));
    }

    return task;
  }

  void run()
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

    RCLCPP_INFO(LOGGER, "MTC execution finished successfully");
  }

private:
  rclcpp::Node::SharedPtr node_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);

  auto app = std::make_shared<MTCPickPlaceBasic>();

  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(app->getNode());

  std::thread spinner([&executor]() { executor.spin(); });

  app->run();

  rclcpp::shutdown();
  spinner.join();
  return 0;
}