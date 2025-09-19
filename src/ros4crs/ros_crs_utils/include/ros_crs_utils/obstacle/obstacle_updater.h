#ifndef OBSTACLE_UPDATER
#define OBSTACLE_UPDATER

#include <ros/ros.h>
#include <commons/obstacle.h>
#include <geometry_msgs/PoseArray.h>

namespace message_conversion
{

class ObstacleUpdater
{
public:
  typedef boost::function<void(std::shared_ptr<const crs_controls::ObstacleVector>)> Callback;

private:
  /// Public node handle
  ros::NodeHandle nh_;

  /// Subscriber to receive message that the obstacles have been updated
  ros::Subscriber sub_;

  /// Callback after we receive new obstacles
  Callback callback_;

  /// For now, we only update once
  bool updated_;

public:
  ObstacleUpdater(ros::NodeHandle nh, Callback callback);

  void obstacleUpdateCallback(const geometry_msgs::PoseArray& msg);
};

}  // namespace message_conversion

#endif /* OBSTACLE_UPDATER */
