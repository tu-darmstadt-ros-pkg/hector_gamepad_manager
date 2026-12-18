#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>

#include <hector_gamepad_manager_plugins/manipulation_plugin.hpp>
#include <hector_gamepad_plugin_interface/blackboard.hpp>
#include <hector_gamepad_plugin_interface/feedback_manager.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <thread>

using namespace std::chrono_literals;
using std_srvs::srv::SetBool;

namespace
{
constexpr char kPluginId[] = "hector_gamepad_manager_plugins::manipulation_plugin";

bool waitFor( const std::function<bool()> &condition, std::chrono::milliseconds timeout = 5s )
{
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while ( std::chrono::steady_clock::now() < deadline ) {
    if ( condition() ) {
      return true;
    }
    std::this_thread::sleep_for( 10ms );
  }
  return condition();
}
} // namespace

// Stands in for the hold_mode service of the twist controller and records what it was asked.
class ManipulationPluginTest : public ::testing::Test
{
protected:
  rclcpp::Node::SharedPtr node_;
  rclcpp::Node::SharedPtr controller_node_;
  rclcpp::Service<SetBool>::SharedPtr hold_mode_service_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::thread spinner_;
  std::mutex mutex_;
  std::optional<bool> last_hold_request_;
  std::shared_ptr<hector_gamepad_manager_plugins::ManipulationPlugin> plugin_;

  void SetUp() override
  {
    node_ = std::make_shared<rclcpp::Node>( "manipulation_plugin_test" );
    controller_node_ = std::make_shared<rclcpp::Node>( "fake_twist_controller" );
    hold_mode_service_ = controller_node_->create_service<SetBool>(
        "/moveit_twist_controller/hold_mode",
        [this]( const SetBool::Request::SharedPtr request, SetBool::Response::SharedPtr response ) {
          std::lock_guard<std::mutex> lock( mutex_ );
          last_hold_request_ = request->data;
          response->success = true;
        } );
    executor_.add_node( node_ );
    executor_.add_node( controller_node_ );
    spinner_ = std::thread( [this]() { executor_.spin(); } );

    plugin_ = std::make_shared<hector_gamepad_manager_plugins::ManipulationPlugin>();
    plugin_->initializePlugin(
        node_, kPluginId, std::make_shared<hector_gamepad_plugin_interface::Blackboard>(),
        std::make_shared<hector_gamepad_plugin_interface::FeedbackManager>(), nullptr );
  }

  void TearDown() override
  {
    executor_.cancel();
    spinner_.join();
  }

  std::optional<bool> lastHoldRequest()
  {
    std::lock_guard<std::mutex> lock( mutex_ );
    return last_hold_request_;
  }

  void holdOn()
  {
    plugin_->handlePress( "hold_mode", "test_id" );
    plugin_->update();
    ASSERT_TRUE( waitFor( [this] { return lastHoldRequest() == true; } ) )
        << "precondition: holding the button turns hold mode on";
  }
};

// A config switch releases every held button and then deactivates the plugin.
TEST_F( ManipulationPluginTest, ConfigSwitchWhileHoldingTurnsHoldModeOff )
{
  plugin_->activate();
  holdOn();

  plugin_->handleRelease( "hold_mode", "test_id" );
  plugin_->deactivate();

  EXPECT_TRUE( waitFor( [this] { return lastHoldRequest() == false; } ) )
      << "hold mode stays on in the controller after the plugin was deactivated";
}

// A restarted gamepad manager cannot know that the controller still holds.
TEST_F( ManipulationPluginTest, ActivationTurnsHoldModeOff )
{
  plugin_->activate();

  EXPECT_TRUE( waitFor( [this] { return lastHoldRequest() == false; } ) )
      << "activation leaves a hold mode from before in place";
}

int main( int argc, char **argv )
{
  ::testing::InitGoogleTest( &argc, argv );
  rclcpp::init( argc, argv );
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
