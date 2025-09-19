#ifndef SRC_ROS_ROS_CONTROLLERS_INCLUDE_ROS_CONTROLLERS_VISUALIZERS_MPC_MULTIPHASE_CONTROLLER_VISUALIZER
#define SRC_ROS_ROS_CONTROLLERS_INCLUDE_ROS_CONTROLLERS_VISUALIZERS_MPC_MULTIPHASE_CONTROLLER_VISUALIZER
#include <ros/ros.h>

#include <controls/base_controller.h>
#include <ros_crs_utils/state_message_conversion.h>

#include "ros_controllers/visualizers/base_visualizer.h"
#include <controls/mpc_controller.h>
#include <visualization_msgs/Marker.h>
#include <mpc_solvers/kinematic_nonconvex_mpc_solver.h>

namespace ros_controllers
{

template <typename ModelType, typename StateType, typename InputType>
class MpcMultiphaseControllerVisualizer : public BaseControllerVisualizer<StateType, InputType>
{
private:
  // Configurable parameters
  std::string frame_id = "crs_frame";
  double planned_size_x = 0.05;
  double planned_size_y = 0.05;
  double planned_size_z = 0.05;

  double ref_size_x = 0.05;
  double ref_size_y = 0.05;
  double ref_size_z = 0.05;

  double ref_color_r = 0;
  double ref_color_g = 0;
  double ref_color_b = 0;
  double ref_color_a = 0;

  double min_velocity = 1.5;
  double max_velocity = 2.5;

  std::string ns = "";

  visualization_msgs::Marker planned;
  visualization_msgs::Marker segments;
  visualization_msgs::Marker waypoints;

public:
  MpcMultiphaseControllerVisualizer(
      ros::NodeHandle nh_private,
      std::shared_ptr<crs_controls::MpcController<ModelType, StateType, InputType>> controller)
    : BaseControllerVisualizer<StateType, InputType>(
          nh_private, std::dynamic_pointer_cast<crs_controls::BaseController<StateType, InputType>>(controller))
  {
    nh_private.getParam("frame_id", frame_id);

    nh_private.getParam("min_velocity", min_velocity);
    nh_private.getParam("max_velocity", max_velocity);

    nh_private.getParam("planned/size_x", planned_size_x);
    nh_private.getParam("planned/size_y", planned_size_y);
    nh_private.getParam("planned/size_z", planned_size_z);

    nh_private.getParam("namespace", ns);

    // Planned trajectory
    planned.header.frame_id = frame_id;
    planned.ns = ns + "_planned_trajectory";
    planned.id = 0;
    planned.scale.x = planned_size_x;
    planned.scale.y = planned_size_y;
    planned.scale.z = planned_size_z;
    planned.action = visualization_msgs::Marker::ADD;
    planned.type = visualization_msgs::Marker::POINTS;

    segments.header.frame_id = frame_id;
    segments.ns = ns + "_planned_trajectory";
    segments.id = 1;
    segments.scale.x = .012;
    segments.action = visualization_msgs::Marker::ADD;
    segments.type = visualization_msgs::Marker::LINE_STRIP;
    segments.pose.orientation.w = 1;

    waypoints.header.frame_id = frame_id;
    waypoints.ns = ns + "_planned_trajectory";
    waypoints.id = 2;
    waypoints.scale.x = .03;
    waypoints.scale.y = .03;
    waypoints.action = visualization_msgs::Marker::ADD;
    waypoints.type = visualization_msgs::Marker::POINTS;
  };

  void visualizationCallback(const ros::TimerEvent& event) override
  {
    planned.header.stamp = ros::Time::now();
    planned.points.clear();
    planned.colors.clear();

    geometry_msgs::Point temp_point;

    auto mpc_controller_ptr = std::dynamic_pointer_cast<crs_controls::MpcController<ModelType, StateType, InputType>>(
        BaseControllerVisualizer<StateType, InputType>::controller_);

    // BAD
    const int n_segs = 3;
    const int n_horizon = 20;
    auto trajectory_result = mpc_controller_ptr->getPlannedTrajectory();
    if (!trajectory_result.has_value())
    {
      // The solver failed, so there is no trajectory to display
      return;
    }
    std::vector<std::vector<double>> trajectory = trajectory_result.value();
    for (int i = 0; i < n_horizon; i++)
    {
      // TODO: Different versions for different controllers
      assert(trajectory[i].size() == 4);

      double x_pos = trajectory[i][0];
      double y_pos = trajectory[i][1];
      double velocity = trajectory[i][2];
      double yaw = trajectory[i][3];

      double normalized_velocity = std::clamp((velocity - min_velocity) / (max_velocity - min_velocity), 0.0, 1.0);

      std_msgs::ColorRGBA color;

      color.r = normalized_velocity < 0.5 ? normalized_velocity : 1 - normalized_velocity;
      color.g = normalized_velocity < 0.5 ? 0 : normalized_velocity;
      color.b = normalized_velocity < 0.5 ? 1 - normalized_velocity : 0;
      color.a = 1;

      temp_point.x = x_pos;  // x_position
      temp_point.y = y_pos;  // y_position
      temp_point.z = 0;
      planned.points.push_back(temp_point);
      planned.colors.push_back(color);
    }

    std_msgs::ColorRGBA dark_green_color;
    dark_green_color.r = .25;
    dark_green_color.g = .6;
    dark_green_color.b = .25;
    dark_green_color.a = 1;

    std_msgs::ColorRGBA green_color;
    green_color.r = 0;
    green_color.g = 1;
    green_color.b = 0;
    green_color.a = 1;

    segments.header.stamp = ros::Time::now();
    segments.points.clear();
    segments.colors.clear();

    waypoints.header.stamp = ros::Time::now();
    waypoints.points.clear();
    waypoints.colors.clear();

    for (int i = n_horizon; i < trajectory.size() - 1; i++)
    {
      double x_pos = trajectory[i][0];
      double y_pos = trajectory[i][1];
      geometry_msgs::Point point;
      point.x = x_pos;
      point.y = y_pos;
      point.z = 0;

      segments.points.push_back(point);
      segments.colors.push_back(green_color);

      point.z = .001;  // make the point slightly more visible
      waypoints.points.push_back(point);
      waypoints.colors.push_back(dark_green_color);
    }

    BaseControllerVisualizer<StateType, InputType>::visualization_publisher_.publish(planned);
    BaseControllerVisualizer<StateType, InputType>::visualization_publisher_.publish(segments);
    BaseControllerVisualizer<StateType, InputType>::visualization_publisher_.publish(waypoints);
  }
};

};  // namespace ros_controllers

#endif /* SRC_ROS_ROS_CONTROLLERS_INCLUDE_ROS_CONTROLLERS_VISUALIZERS_MPC_MULTIPHASE_CONTROLLER_VISUALIZER */
