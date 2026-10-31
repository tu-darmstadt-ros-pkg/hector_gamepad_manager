#include "hector_gamepad_manager_plugins/flipper_plugin.hpp"
#include "hector_gamepad_manager_plugins/blackboard_keys.hpp"

#include <algorithm>

namespace hector_gamepad_manager_plugins
{

void FlipperPlugin::initialize( const rclcpp::Node::SharedPtr &node )
{
  node_ = node;
  const std::string plugin_namespace = getPluginName();

  // Setup reconfigurable Parameters
  speed_sub_ = hector::createReconfigurableParameter(
      node, plugin_namespace + ".speed", std::ref( speed_ ), "Flipper Speed",
      hector::ParameterOptions<double>().onValidate(
          []( const auto &value ) { return value > 0.0; } ) );
  flipper_front_factor_param_sub_ = hector::createReconfigurableParameter(
      node, plugin_namespace + ".flipper_front_factor", std::ref( flipper_front_factor_ ),
      "Flipper Front Factor", hector::ParameterOptions<double>().onValidate( []( const auto &value ) {
        return value > 0.0;
      } ) );
  flipper_back_factor_param_sub_ = hector::createReconfigurableParameter(
      node, plugin_namespace + ".flipper_back_factor", std::ref( flipper_back_factor_ ),
      "Flipper Back Factor", hector::ParameterOptions<double>().onValidate( []( const auto &value ) {
        return value > 0.0;
      } ) );
  button_speed_scaling_param_sub_ = hector::createReconfigurableParameter(
      node, plugin_namespace + ".button_speed_scaling", std::ref( button_speed_scaling_ ),
      "Button Speed Scaling", hector::ParameterOptions<double>().onValidate( []( const auto &value ) {
        return value >= 0.0 && value <= 1.0;
      } ) );

  // Setup static parameters
  node_->declare_parameters<std::string>(
      plugin_namespace, { { "standard_controller", "flipper_trajectory_controller" },
                          { "command_topic", "flipper_velocity_controller/commands" } } );
  node_->declare_parameters<std::vector<std::string>>(
      plugin_namespace,
      {
          { "teleop_controller",
            { "self_collision_avoidance_controller", "flipper_velocity_controller" } },
      } );
  // standard_controller_ =
  //     node_->get_parameter( plugin_namespace + ".standard_controller" ).as_string();
  teleop_controller_ =
      node_->get_parameter( plugin_namespace + ".teleop_controller" ).as_string_array();
  // Off where something else owns the controller states, such as a benchmark.
  switch_controllers_ =
      node_->declare_parameter<bool>( plugin_namespace + ".switch_controllers", true );
  moveit_group_ =
      node_->declare_parameter<std::string>( plugin_namespace + ".moveit_group", "flipper_group" );

  // Setup Flipper Command Publisher
  const std::string command_topic =
      node_->get_parameter( plugin_namespace + ".command_topic" ).as_string();
  flipper_command_publisher_ =
      node_->create_publisher<std_msgs::msg::Float64MultiArray>( command_topic, 10 );

  // Action clients for flipper group actions
  node_->declare_parameter<std::string>(
      plugin_namespace + ".drive_flipper_action",
      "flipper_velocity_to_position_controller/drive_flipper_group" );
  node_->declare_parameter<std::string>(
      plugin_namespace + ".sync_flipper_action",
      "flipper_velocity_to_position_controller/sync_flipper_group" );

  drive_flipper_client_ = rclcpp_action::create_client<DriveFlipperGroupAction>(
      node_, node_->get_parameter( plugin_namespace + ".drive_flipper_action" ).as_string() );
  sync_flipper_client_ = rclcpp_action::create_client<SyncFlipperGroupAction>(
      node_, node_->get_parameter( plugin_namespace + ".sync_flipper_action" ).as_string() );
}

void FlipperPlugin::handlePress( const std::string &function, const std::string &id )
{
  // Activate respective individual mode only if other is inactive
  if ( function == "individual_front_flipper_control_mode" ) {
    individual_front_flipper_mode_ = !individual_back_flipper_mode_;
    // Switching modes changes which array index a held trigger writes to;
    // clear stale commands left over from the previous mode so a trigger
    // that was already held doesn't leave a stuck residual command.
    resetFrontFlipperCommands();
    return;
  }

  if ( function == "individual_back_flipper_control_mode" ) {
    individual_back_flipper_mode_ = !individual_front_flipper_mode_;
    resetBackFlipperCommands();
    return;
  }

  // Move flipper pair to upright position (triggered by double-press)
  if ( function == "flipper_front_upright" || function == "flipper_back_upright" ) {
    handleFlipperUpright( function );
    return;
  }

  // Sync flipper pairs (triggered by double-press)
  if ( function == "sync_front_flippers" || function == "sync_back_flippers" ||
       function == "sync_all_flippers" ) {
    handleFlipperSync( function );
    return;
  }

  if ( individual_front_flipper_mode_ || individual_back_flipper_mode_ )
    handleIndividualFlipperControlInput( button_speed_scaling_, true, function );
  else
    handleBasicControlInput( button_speed_scaling_, true, function );
}

void FlipperPlugin::handleRelease( const std::string &function, const std::string &id )
{
  // Activate respective individual mode only if other is inactive
  if ( function == "individual_front_flipper_control_mode" ) {
    // Stop flipper before disable of mode (both button- and axis-driven
    // commands, so a trigger held during the mode switch doesn't stay stuck)
    resetFrontFlipperCommands();
    individual_front_flipper_mode_ = false;
    return;
  }

  if ( function == "individual_back_flipper_control_mode" ) {
    // Stop flipper before disable
    resetBackFlipperCommands();
    individual_back_flipper_mode_ = false;
    return;
  }

  if ( individual_front_flipper_mode_ || individual_back_flipper_mode_ )
    handleIndividualFlipperControlInput( 0, true, function );
  else
    handleBasicControlInput( 0, true, function );
}

void FlipperPlugin::handleAxis( const std::string &function, const std::string &id,
                                const double value )
{
  if ( individual_front_flipper_mode_ || individual_back_flipper_mode_ )
    handleIndividualFlipperControlInput( -1 * value, false, function );
  else
    handleBasicControlInput( -1 * value, false, function );
}

void FlipperPlugin::update()
{
  if ( !active_ )
    return;

  // check inverted steering
  if ( blackboard_->value_or<bool>( "invert_steering", false ) ) {
    vel_commands_[3] = axis_vel_commands_[0] + button_vel_commands_[0]; // flipper_br_joint
    vel_commands_[2] = axis_vel_commands_[1] + button_vel_commands_[1]; // flipper_bl_joint
    vel_commands_[1] = axis_vel_commands_[2] + button_vel_commands_[2]; // flipper_fr_joint
    vel_commands_[0] = axis_vel_commands_[3] + button_vel_commands_[3]; // flipper_fl_joint
  } else {
    vel_commands_[0] = axis_vel_commands_[0] + button_vel_commands_[0]; // flipper_fl_joint
    vel_commands_[1] = axis_vel_commands_[1] + button_vel_commands_[1]; // flipper_fr_joint
    vel_commands_[2] = axis_vel_commands_[2] + button_vel_commands_[2]; // flipper_bl_joint
    vel_commands_[3] = axis_vel_commands_[3] + button_vel_commands_[3]; // flipper_br_joint
  }

  if ( isMovedByMoveit() )
    vel_commands_.fill( 0.0 );

  const bool current_cmd_zero = checkCurrentCmdIsZero();

  if ( switch_controllers_ && last_cmd_zero_ && !current_cmd_zero )
    activateControllers( teleop_controller_ );

  if ( !( last_cmd_zero_ && current_cmd_zero ) )
    publishCommands();
  last_cmd_zero_ = current_cmd_zero;
}

void FlipperPlugin::activate()
{
  active_ = true;
  last_cmd_zero_ = false;
}

void FlipperPlugin::deactivate()
{
  active_ = false;

  // Publish null velocity command
  resetCommands();
  publishCommands();
}

void FlipperPlugin::handleBasicControlInput( const double base_speed_factor, const bool is_button,
                                             const std::string &function )
{
  if ( !active_ )
    return;

  double vel = speed_ * base_speed_factor;

  if ( function == "flipper_back_up" || function == "flipper_back_down" ) {
    vel *= flipper_back_factor_;

    if ( is_button ) {
      button_vel_commands_[2] = vel;
      button_vel_commands_[3] = vel;
    } else {
      axis_vel_commands_[2] = vel;
      axis_vel_commands_[3] = vel;
    }
  }

  if ( function == "flipper_front_up" || function == "flipper_front_down" ) {
    vel *= flipper_front_factor_;

    if ( is_button ) {
      button_vel_commands_[0] = vel;
      button_vel_commands_[1] = vel;
    } else {
      axis_vel_commands_[0] = vel;
      axis_vel_commands_[1] = vel;
    }
  }
}

void FlipperPlugin::handleIndividualFlipperControlInput( const double base_speed_factor,
                                                         const bool is_button,
                                                         const std::string &function )
{
  if ( !active_ )
    return;

  double vel = speed_ * base_speed_factor;

  // Right side
  if ( function == "flipper_front_up" || function == "flipper_front_down" ) {

    if ( is_button ) {

      if ( individual_front_flipper_mode_ )
        button_vel_commands_[1] = vel * flipper_front_factor_;
      else
        button_vel_commands_[3] = vel * flipper_back_factor_;

    } else {

      if ( individual_front_flipper_mode_ )
        axis_vel_commands_[1] = vel * flipper_front_factor_;
      else
        axis_vel_commands_[3] = vel * flipper_back_factor_;
    }
  }

  // Left side
  if ( function == "flipper_back_up" || function == "flipper_back_down" ) {

    if ( is_button ) {

      if ( individual_front_flipper_mode_ )
        button_vel_commands_[0] = vel * flipper_front_factor_;
      else
        button_vel_commands_[2] = vel * flipper_back_factor_;

    } else {

      if ( individual_front_flipper_mode_ )
        axis_vel_commands_[0] = vel * flipper_front_factor_;
      else
        axis_vel_commands_[2] = vel * flipper_back_factor_;
    }
  }
}

void FlipperPlugin::handleFlipperUpright( const std::string &function )
{
  if ( !active_ || isMovedByMoveit() )
    return;

  if ( !drive_flipper_client_->action_server_is_ready() ) {
    RCLCPP_WARN( node_->get_logger(), "Drive flipper action server not available" );
    return;
  }

  const auto &invert_steering = blackboard_->value_or<bool>( "invert_steering", false );
  auto goal = DriveFlipperGroupAction::Goal();
  // target_position = 0 means use the upright_position parameter on the controller side
  goal.target_position = 0.0;
  goal.max_velocity = 0.0;     // use controller default
  goal.max_acceleration = 0.0; // use controller default

  if ( function == "flipper_front_upright" ) {
    goal.group_name = invert_steering ? "flipper_back" : "flipper_front";
  } else if ( function == "flipper_back_upright" ) {
    goal.group_name = invert_steering ? "flipper_front" : "flipper_back";
  } else {
    RCLCPP_WARN( node_->get_logger(), "Unknown flipper upright function: %s", function.c_str() );
    return;
  }

  if ( anyGroupInFlight( { goal.group_name } ) ) {
    RCLCPP_WARN( node_->get_logger(),
                 "Flipper goal already in flight for %s; dropping new request for %s",
                 goal.group_name.c_str(), function.c_str() );
    return;
  }

  RCLCPP_INFO( node_->get_logger(), "Driving %s to upright position", goal.group_name.c_str() );

  auto send_goal_options = rclcpp_action::Client<DriveFlipperGroupAction>::SendGoalOptions();
  send_goal_options.goal_response_callback =
      [this, group = goal.group_name](
          const rclcpp_action::ClientGoalHandle<DriveFlipperGroupAction>::SharedPtr &handle ) {
        if ( handle )
          groups_in_flight_[group] = handle;
      };
  send_goal_options.result_callback =
      [this, group = goal.group_name](
          const rclcpp_action::ClientGoalHandle<DriveFlipperGroupAction>::WrappedResult &result ) {
        groups_in_flight_.erase( group );
        const char *msg = result.result ? result.result->message.c_str() : "(no result payload)";
        if ( result.code == rclcpp_action::ResultCode::SUCCEEDED ) {
          RCLCPP_INFO( node_->get_logger(), "Drive %s upright: %s", group.c_str(), msg );
        } else {
          RCLCPP_WARN( node_->get_logger(), "Drive %s upright failed: %s", group.c_str(), msg );
        }
      };

  drive_flipper_client_->async_send_goal( goal, send_goal_options );
}

void FlipperPlugin::handleFlipperSync( const std::string &function )
{
  if ( !active_ || isMovedByMoveit() )
    return;

  if ( !sync_flipper_client_->action_server_is_ready() ) {
    RCLCPP_WARN( node_->get_logger(), "Sync flipper action server not available" );
    return;
  }

  const auto &invert_steering = blackboard_->value_or<bool>( "invert_steering", false );

  auto goal = SyncFlipperGroupAction::Goal();
  goal.max_velocity = 0.0;     // use controller default
  goal.max_acceleration = 0.0; // use controller default

  if ( function == "sync_front_flippers" ) {
    const auto group_name = invert_steering ? "flipper_back" : "flipper_front";
    goal.group_names = { group_name };
  } else if ( function == "sync_back_flippers" ) {
    const auto group_name = invert_steering ? "flipper_front" : "flipper_back";
    goal.group_names = { group_name };
  } else if ( function == "sync_all_flippers" ) {
    goal.group_names = {}; // empty = sync all groups
  } else {
    RCLCPP_WARN( node_->get_logger(), "Unknown flipper sync function: %s", function.c_str() );
    return;
  }

  // An empty group list means every group on the controller side.
  const std::vector<std::string> groups =
      goal.group_names.empty() ? std::vector<std::string>{ ALL_GROUPS } : goal.group_names;
  if ( anyGroupInFlight( groups ) ) {
    RCLCPP_WARN(
        node_->get_logger(),
        "Flipper goal already in flight for a requested group; dropping new request for %s",
        function.c_str() );
    return;
  }

  RCLCPP_INFO( node_->get_logger(), "Syncing flippers: %s", function.c_str() );

  auto send_goal_options = rclcpp_action::Client<SyncFlipperGroupAction>::SendGoalOptions();
  send_goal_options.goal_response_callback =
      [this,
       groups]( const rclcpp_action::ClientGoalHandle<SyncFlipperGroupAction>::SharedPtr &handle ) {
        if ( !handle )
          return;
        for ( const auto &group : groups ) groups_in_flight_[group] = handle;
      };
  send_goal_options.result_callback =
      [this, groups](
          const rclcpp_action::ClientGoalHandle<SyncFlipperGroupAction>::WrappedResult &result ) {
        for ( const auto &group : groups ) groups_in_flight_.erase( group );
        const char *msg = result.result ? result.result->message.c_str() : "(no result payload)";
        if ( result.code == rclcpp_action::ResultCode::SUCCEEDED ) {
          RCLCPP_INFO( node_->get_logger(), "Flipper sync: %s", msg );
        } else {
          RCLCPP_WARN( node_->get_logger(), "Flipper sync failed: %s", msg );
        }
      };

  sync_flipper_client_->async_send_goal( goal, send_goal_options );
}

bool FlipperPlugin::anyGroupInFlight( const std::vector<std::string> &groups ) const
{
  if ( groups_in_flight_.empty() )
    return false;
  // A goal on every group blocks everything, and a request for every group is blocked by anything.
  if ( groups_in_flight_.count( ALL_GROUPS ) != 0 )
    return true;
  return std::any_of( groups.begin(), groups.end(), [this]( const std::string &group ) {
    return group == ALL_GROUPS || groups_in_flight_.count( group ) != 0;
  } );
}

void FlipperPlugin::resetCommands()
{
  vel_commands_[0] = 0.0;
  vel_commands_[1] = 0.0;
  vel_commands_[2] = 0.0;
  vel_commands_[3] = 0.0;
}

void FlipperPlugin::resetFrontFlipperCommands()
{
  button_vel_commands_[0] = 0.0;
  button_vel_commands_[1] = 0.0;
  axis_vel_commands_[0] = 0.0;
  axis_vel_commands_[1] = 0.0;
}

void FlipperPlugin::resetBackFlipperCommands()
{
  button_vel_commands_[2] = 0.0;
  button_vel_commands_[3] = 0.0;
  axis_vel_commands_[2] = 0.0;
  axis_vel_commands_[3] = 0.0;
}

void FlipperPlugin::publishCommands() const
{
  std_msgs::msg::Float64MultiArray cmd_msg;
  cmd_msg.data.assign( vel_commands_.begin(), vel_commands_.end() );
  flipper_command_publisher_->publish( cmd_msg );
}

bool FlipperPlugin::isMovedByMoveit() const
{
  return blackboard_->value_or<std::string>( kMoveitActiveGroupKey, "" ) == moveit_group_;
}

bool FlipperPlugin::checkCurrentCmdIsZero() const
{
  return std::all_of( vel_commands_.begin(), vel_commands_.end(),
                      []( const double cmd ) { return cmd == 0.0; } );
}

} // namespace hector_gamepad_manager_plugins

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS( hector_gamepad_manager_plugins::FlipperPlugin,
                        hector_gamepad_plugin_interface::GamepadFunctionPlugin )
