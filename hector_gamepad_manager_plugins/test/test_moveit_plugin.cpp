#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include <action_msgs/msg/goal_status_array.hpp>
#include <action_msgs/srv/cancel_goal.hpp>
#include <controller_manager_msgs/msg/controller_manager_activity.hpp>
#include <controller_manager_msgs/srv/list_controllers.hpp>
#include <controller_manager_msgs/srv/switch_controller.hpp>
#include <controller_orchestrator/controller_orchestrator.hpp>
#include <hector_gamepad_manager_plugins/blackboard_keys.hpp>
#include <hector_gamepad_manager_plugins/moveit_plugin.hpp>
#include <hector_gamepad_plugin_interface/blackboard.hpp>
#include <hector_gamepad_plugin_interface/feedback_manager.hpp>
#include <lifecycle_msgs/msg/state.hpp>
#include <moveit_msgs/action/move_group.hpp>
#include <std_msgs/msg/string.hpp>

#include <array>
#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

using action_msgs::msg::GoalStatus;
using action_msgs::msg::GoalStatusArray;
using action_msgs::srv::CancelGoal;
using controller_manager_msgs::msg::ControllerManagerActivity;
using controller_manager_msgs::srv::ListControllers;
using controller_manager_msgs::srv::SwitchController;
using moveit_msgs::action::MoveGroup;
using namespace std::chrono_literals;

namespace
{
constexpr char kPluginId[] = "hector_gamepad_manager_plugins::moveit_plugin";
constexpr char kButton[] = "pose_button";

constexpr char kUrdf[] = R"(<robot name="test_robot">
  <link name="base"/>
  <link name="l1"/>
  <joint name="j1" type="revolute">
    <parent link="base"/>
    <child link="l1"/>
    <axis xyz="0 0 1"/>
    <limit lower="-1" upper="1" effort="1" velocity="1"/>
  </joint>
</robot>)";

constexpr char kSrdf[] = R"(<robot name="test_robot">
  <group name="arm_group">
    <joint name="j1"/>
  </group>
  <group_state name="folded" group="arm_group">
    <joint name="j1" value="0.5"/>
  </group_state>
</robot>)";

bool waitFor( const std::function<bool()> &condition, std::chrono::milliseconds timeout = 5s )
{
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while ( !condition() ) {
    if ( std::chrono::steady_clock::now() > deadline )
      return false;
    std::this_thread::sleep_for( 20ms );
  }
  return true;
}
} // namespace

// The MoveIt plugin moves arm_group to "folded" through a fold manager relay, with
// arm_trajectory_controller as the start controller. The fake graph has a controller manager that
// reports that controller active, but neither move_group nor the fold manager unless a test adds them.
class MoveitPluginTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::NodeOptions options;
    options.parameter_overrides( { { "moveit_plugin.start_controllers",
                                     std::vector<std::string>{ "arm_trajectory_controller" } },
                                   { "moveit_plugin.action_topic", "fold_manager_action" } } );
    node_ = std::make_shared<rclcpp::Node>( "moveit_plugin_test", options );
    graph_node_ = std::make_shared<rclcpp::Node>( "fake_graph" );
    cm_node_ = std::make_shared<rclcpp::Node>( "controller_manager" );
    cm_node_->declare_parameter( "capabilities", std::vector<std::string>{ "force_auto" } );

    const auto latched = rclcpp::QoS( 1 ).reliable().transient_local();
    urdf_pub_ = graph_node_->create_publisher<std_msgs::msg::String>( "robot_description", latched );
    srdf_pub_ = graph_node_->create_publisher<std_msgs::msg::String>( "robot_description_semantic",
                                                                      latched );

    activity_pub_ = cm_node_->create_publisher<ControllerManagerActivity>( "~/activity", latched );
    ControllerManagerActivity activity;
    activity.controllers.resize( 1 );
    activity.controllers[0].name = "arm_trajectory_controller";
    activity.controllers[0].state.id = lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE;
    activity_pub_->publish( activity );
    list_service_ = cm_node_->create_service<ListControllers>(
        "~/list_controllers",
        []( const ListControllers::Request::SharedPtr, ListControllers::Response::SharedPtr ) { } );
    switch_service_ = cm_node_->create_service<SwitchController>(
        "~/switch_controller",
        []( const std::shared_ptr<SwitchController::Request>,
            const std::shared_ptr<SwitchController::Response> response ) { response->ok = true; } );

    trajectory_cancel_service_ = graph_node_->create_service<CancelGoal>(
        "arm_trajectory_controller/follow_joint_trajectory/_action/cancel_goal",
        [this]( const std::shared_ptr<CancelGoal::Request> request,
                const std::shared_ptr<CancelGoal::Response> ) {
          const std::lock_guard<std::mutex> lock( mutex_ );
          trajectory_cancels_.push_back( *request );
        } );

    executor_.add_node( node_ );
    executor_.add_node( graph_node_ );
    executor_.add_node( cm_node_ );
    spinner_ = std::thread( [this]() { executor_.spin(); } );

    blackboard_ = std::make_shared<hector_gamepad_plugin_interface::Blackboard>();
    blackboard_->set( std::string( kPluginId ) + "_" + kButton + "/group",
                      std::string( "arm_group" ) );
    blackboard_->set( std::string( kPluginId ) + "_" + kButton + "/pose", std::string( "folded" ) );
    plugin_ = std::make_shared<hector_gamepad_manager_plugins::MoveitPlugin>();
    plugin_->initializePlugin(
        node_, kPluginId, blackboard_,
        std::make_shared<hector_gamepad_plugin_interface::FeedbackManager>(),
        std::make_shared<controller_orchestrator::ControllerOrchestrator>( node_ ) );
    plugin_->activate();

    // Named poses are read on the first press, so the descriptions must have arrived by then. The
    // plugin drops each description subscription once it received the description.
    ASSERT_TRUE( waitFor( [this] {
      return urdf_pub_->get_subscription_count() == 1 && srdf_pub_->get_subscription_count() == 1;
    } ) );
    std_msgs::msg::String description;
    description.data = kUrdf;
    urdf_pub_->publish( description );
    description.data = kSrdf;
    srdf_pub_->publish( description );
    ASSERT_TRUE( waitFor( [this] {
      return urdf_pub_->get_subscription_count() == 0 && srdf_pub_->get_subscription_count() == 0;
    } ) )
        << "the plugin did not receive the robot descriptions";
    ASSERT_TRUE( waitFor(
        [this] { return plugin_->areControllersActive( { "arm_trajectory_controller" } ); } ) );
  }

  void TearDown() override
  {
    plugin_->deactivate();
    executor_.cancel();
    spinner_.join();
  }

  std::vector<CancelGoal::Request> trajectoryCancels()
  {
    const std::lock_guard<std::mutex> lock( mutex_ );
    return trajectory_cancels_;
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::Node::SharedPtr graph_node_;
  rclcpp::Node::SharedPtr cm_node_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr urdf_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr srdf_pub_;
  rclcpp::Publisher<ControllerManagerActivity>::SharedPtr activity_pub_;
  rclcpp::Service<ListControllers>::SharedPtr list_service_;
  rclcpp::Service<SwitchController>::SharedPtr switch_service_;
  rclcpp::Service<CancelGoal>::SharedPtr trajectory_cancel_service_;
  rclcpp::executors::MultiThreadedExecutor executor_;
  std::thread spinner_;
  std::shared_ptr<hector_gamepad_plugin_interface::Blackboard> blackboard_;
  std::shared_ptr<hector_gamepad_manager_plugins::MoveitPlugin> plugin_;
  std::mutex mutex_;
  std::vector<CancelGoal::Request> trajectory_cancels_;
};

// Without move_group nobody else would stop the trajectory the controller still executes
TEST_F( MoveitPluginTest, ReleaseCancelsTheTrajectoryOfTheStartControllers )
{
  // A press creates the cancel client, which needs a moment to find the controller's action
  ASSERT_TRUE( waitFor( [this] {
    plugin_->handlePress( "go_to_pose", kButton );
    EXPECT_TRUE( hector_gamepad_manager_plugins::isMovedByMoveit( *blackboard_, "arm_group" ) );
    plugin_->handleRelease( "go_to_pose", kButton );
    return !trajectoryCancels().empty();
  } ) )
      << "the release did not cancel the trajectory controller's goals";

  const auto cancel = trajectoryCancels().front();
  EXPECT_EQ( cancel.goal_info.goal_id.uuid, ( std::array<uint8_t, 16>{} ) ) << "cancels all goals";
  EXPECT_EQ( cancel.goal_info.stamp.sec, 0 );
  EXPECT_EQ( cancel.goal_info.stamp.nanosec, 0u );
  EXPECT_FALSE( hector_gamepad_manager_plugins::isMovedByMoveit( *blackboard_, "arm_group" ) )
      << "teleop of the group works again";
}

// The gamepad manager runs all plugins on one thread, so a blocking release would stall teleop
TEST_F( MoveitPluginTest, AReleaseDoesNotWaitForAMissingFoldManager )
{
  plugin_->handlePress( "go_to_pose", kButton );
  const auto start = std::chrono::steady_clock::now();
  plugin_->handleRelease( "go_to_pose", kButton );
  EXPECT_LT( std::chrono::steady_clock::now() - start, 1s );
}

// Like a move_group that crashed while executing and restarted before its old participant timed out
TEST_F( MoveitPluginTest, AStatusOfALostMoveGroupNoLongerHoldsNewGoals )
{
  std::mutex goals_mutex;
  std::vector<std::shared_ptr<rclcpp_action::ServerGoalHandle<MoveGroup>>> goals;
  const auto goal_count = [&] {
    const std::lock_guard<std::mutex> lock( goals_mutex );
    return goals.size();
  };
  const auto fold_manager = rclcpp_action::create_server<MoveGroup>(
      graph_node_, "fold_manager_action",
      []( const rclcpp_action::GoalUUID &, std::shared_ptr<const MoveGroup::Goal> ) {
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      []( std::shared_ptr<rclcpp_action::ServerGoalHandle<MoveGroup>> ) {
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [&]( const std::shared_ptr<rclcpp_action::ServerGoalHandle<MoveGroup>> goal ) {
        const std::lock_guard<std::mutex> lock( goals_mutex );
        goals.push_back( goal );
      } );

  // Not spun, so dropping the crashed node destroys its publisher right away
  const auto status_qos = rclcpp::QoS( 1 ).reliable().transient_local();
  auto crashed_move_group = std::make_shared<rclcpp::Node>( "crashed_move_group" );
  auto crashed_status_pub = crashed_move_group->create_publisher<GoalStatusArray>(
      "move_action/_action/status", status_qos );
  GoalStatusArray executing;
  executing.status_list.resize( 1 );
  executing.status_list[0].status = GoalStatus::STATUS_EXECUTING;
  crashed_status_pub->publish( executing );
  const auto restarted_move_group = std::make_shared<rclcpp::Node>( "move_group" );
  const auto restarted_status_pub = restarted_move_group->create_publisher<GoalStatusArray>(
      "move_action/_action/status", status_qos );
  ASSERT_TRUE( waitFor( [&] {
    return crashed_status_pub->get_subscription_count() == 1 &&
           restarted_status_pub->get_subscription_count() == 1;
  } ) );

  const auto press_and_hold = [&] {
    plugin_->handlePress( "go_to_pose", kButton );
    plugin_->handleHold( "go_to_pose", kButton );
    return goal_count() > 0;
  };
  ASSERT_FALSE( waitFor( press_and_hold, 1s ) )
      << "precondition: a goal of move_group still executing holds a new one";

  crashed_status_pub.reset();
  crashed_move_group.reset();
  EXPECT_TRUE( waitFor( press_and_hold ) ) << "the goal is held by the status of a lost move_group";
}

int main( int argc, char **argv )
{
  ::testing::InitGoogleTest( &argc, argv );
  rclcpp::init( argc, argv );
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
