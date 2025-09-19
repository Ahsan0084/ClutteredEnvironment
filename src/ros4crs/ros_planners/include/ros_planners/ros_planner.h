#ifndef SRC_ROS_ROS_PLANNERS_INCLUDE_ROS_PLANNERS_ROS_PLANNER
#define SRC_ROS_ROS_PLANNERS_INCLUDE_ROS_PLANNERS_ROS_PLANNER
#include <ros/ros.h>

#include <trajectory_msgs/JointTrajectory.h>  // ugly, maybe use different message type. Create CRS type
#include <planning/base_planner.h>
#include <ros_planners/visualizers/base_visualizer.h>
#include <ros_planners/dynamic_target.h>

#include <ros_crs_utils/state_message_conversion.h>
#include <ros_crs_utils/trajectory_message_conversion.h>
#include <ros_crs_utils/obstacle_message_conversion.h>
#include <ros_crs_utils/parameter_io.h>
#include <planning/cartesian_reference_point.h>
#include <std_msgs/Bool.h>
#include <geometry_msgs/PoseArray.h>
#include <optional>

namespace ros_planner
{
/**
 * @brief Ros wrapper around a BaseRosController.
 * Note, this must stay a header file in order to have dynamic template support
 *
 */
template <typename StateMsg, typename StateType, typename TrajectoryType>
class RosPlanner
{
public:
  struct SubscriptionInfo
  {
    bool initial_state = false;
    bool initial_obstacles = false;
    bool state = false;
    bool trajectory = false;
    bool trajectory_finished = false;
    std::optional<DynamicTarget::Params> target_info = std::nullopt;
  };

  static constexpr SubscriptionInfo DEFAULT_SUBSCRIPTIONS = { .state = true, .trajectory_finished = true };

private:
  // Node handles.
  ros::NodeHandle nh_;
  ros::NodeHandle nh_private_;

  // Publisher
  ros::Publisher trajectory_publisher_;

  struct Subscriptions
  {
    ros::Subscriber initial_state;
    ros::Subscriber initial_obstacles;
    ros::Subscriber state;
    ros::Subscriber trajectory;
    ros::Subscriber trajectory_finished;
    std::optional<ros_planner::DynamicTarget> target;
  };

  Subscriptions subscriptions_;

  // Last reference trajectory
  std::vector<TrajectoryType> trajectory_;

  std::shared_ptr<crs_planning::BasePlanner<TrajectoryType, StateType>> planner_;

  bool trajectory_finished_ = true;

  std::shared_ptr<BasePlannerVisualizer> visualizer_;

  /**
   * @brief Max callback rate for this controller
   *
   */
  double max_rate;
  double last_callback = 0.0;

public:
  RosPlanner(ros::NodeHandle nh, ros::NodeHandle nh_private,
             std::shared_ptr<crs_planning::BasePlanner<TrajectoryType, StateType>> planner)
  {
    RosPlanner(nh, nh_private, planner, DEFAULT_SUBSCRIPTIONS, nullptr);
  }

  /**
   * @brief Construct a new Ros Controller object
   *
   * @param nh nodehandle point to ~
   * @param nh_private nodehandle pointing to ~/ros_controller
   * @param planner ptr to the underlying base plannner that this ros wrappers wraps
   */
  RosPlanner(ros::NodeHandle nh, ros::NodeHandle nh_private,
             std::shared_ptr<crs_planning::BasePlanner<TrajectoryType, StateType>> planner,
             const SubscriptionInfo& subscription_info, std::shared_ptr<BasePlannerVisualizer> visualizer)
    : nh_(nh), nh_private_(nh_private), planner_(planner)
  {
    if (!nh_private_.getParam("max_rate", max_rate))
    {
      ROS_WARN("[RosController] No Parameter set for max_rate. Will default to 100");
      max_rate = 100.0;
    }

    if (visualizer)
    {
      visualizer_ = visualizer;
    }

    set_up_subscribers(subscription_info);
    set_up_publishers();

    // Wait for the controller to subscribe to the planner
    int controller_ready = 0;
    while (true)
    {
      nh.getParam("controller_node/ready_to_receive", controller_ready);
      if (controller_ready)
      {
        break;
      }
      if (!ros::ok())
      {
        abort();
      }
      sleep(1);
    }
  }

  void set_up_subscribers(const SubscriptionInfo& info)
  {
    int queue_size = 10;

    ROS_ASSERT(!(info.state && info.initial_state));
    if (info.state)
    {
      subscriptions_.state = nh_private_.subscribe("state", queue_size, &RosPlanner::stateCallback, this);
    }
    else if (info.initial_state)
    {
      subscriptions_.initial_state =
          nh_private_.subscribe("state", queue_size, &RosPlanner::initialStateCallback, this);
    }

    if (info.trajectory)
    {
      subscriptions_.trajectory =
          nh_private_.subscribe("controller_trajectory", queue_size, &RosPlanner::trajectoryCallback, this);
    }

    if (info.trajectory_finished)
    {
      subscriptions_.trajectory_finished =
          nh_private_.subscribe("trajectory_finished", queue_size, &RosPlanner::trajectoryFinishedCallback, this);
    }

    if (info.initial_obstacles)
    {
      subscriptions_.initial_obstacles =
          nh_private_.subscribe("obstacles", queue_size, &RosPlanner::initialObstaclesCallback, this);
    }

    if (info.target_info)
    {
      // not a subscription, but close enough
      auto handle = ros::NodeHandle(nh_, "controller_node");
      auto callback = boost::bind(&RosPlanner::targetCallback, this, boost::placeholders::_1, boost::placeholders::_2);
      subscriptions_.target.emplace(nh_private_, callback, info.target_info.value());
    }
  }

  /**
   * @brief State callback, converts the state message to crs state message and calls the controller
   * Note, this callback is rate limit defined by the max_rate parameters
   *
   * @param state_msg the input state message (ros format)
   */
  void stateCallback(StateMsg state_msg)
  {
    // Check rate not exceeded
    if (ros::Time::now().toSec() - last_callback < 1 / max_rate)
      return;

    // Check there is at least one subscriber for trajectory!
    if (trajectory_publisher_.getNumSubscribers() == 0)
      return;

    last_callback = ros::Time::now().toSec();

    auto msg_as_crs_state = message_conversion::convertMsgToState<StateType, StateMsg>(state_msg);

    if (!trajectory_finished_ && !planner_->goalReached(msg_as_crs_state, trajectory_))
      return;

    trajectory_ = planner_->getPlannedTrajectory(msg_as_crs_state);
    trajectory_publisher_.publish(message_conversion::convertToRosTrajectory(trajectory_));  // TODO CONVERT
    trajectory_finished_ = false;
  }

  void initialStateCallback(StateMsg state_msg)
  {
    auto msg_as_crs_state = message_conversion::convertMsgToState<StateType, StateMsg>(state_msg);
    planner_->setInitialState(msg_as_crs_state);
    subscriptions_.initial_state.shutdown();
    publish_path();
  }

  void trajectoryCallback(trajectory_msgs::JointTrajectory ros_trajectory)
  {
    std::vector<std::vector<double>> trajectory = message_conversion::convertFromRosTrajectory(ros_trajectory);
    planner_->controllerTrajectoryCallback(trajectory);
    publish_path();
  }

  void targetCallback(double x, double y)
  {
    planner_->setTarget({ x, y });
    publish_path();
    visualizer_->visualize();
  }

  // This callback can be used to overwrite reached msgs
  void trajectoryFinishedCallback(std_msgs::Bool trajectory_finished)
  {
    trajectory_finished_ = trajectory_finished.data;
  }

  void initialObstaclesCallback(const geometry_msgs::PoseArray& msg)
  {
    std::shared_ptr<const crs_controls::ObstacleVector> obstacles = message_conversion::convertObstacles(msg);
    planner_->setObstacles(obstacles);
    subscriptions_.initial_obstacles.shutdown();
    publish_path();
    visualizer_->visualize();
  }

  void set_up_publishers()
  {
    trajectory_publisher_ = nh_private_.advertise<trajectory_msgs::JointTrajectory>("trajectory", 10);

    while (trajectory_publisher_.getNumSubscribers() < 1)
    {
      if (!ros::ok())
      {
        abort();
      }
      sleep(1);
    }
  }

  void publish_path()
  {
    auto new_path = planner_->getPath();
    if (new_path)
    {
      ROS_INFO("Planner is publishing new plan");
      auto ros_path = message_conversion::convertToRosTrajectory(new_path.value());
      trajectory_publisher_.publish(ros_path);
    }
  }
};
}  // namespace ros_planner
#endif /* SRC_ROS_ROS_PLANNERS_INCLUDE_ROS_PLANNERS_ROS_PLANNER */
