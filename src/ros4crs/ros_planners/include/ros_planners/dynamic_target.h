#pragma once

#include <boost/function.hpp>
#include <ros/node_handle.h>

namespace ros_planner
{
class DynamicTarget
{
public:
  struct Params
  {
    bool start_immediately = true;
    double initial_x = 0.0;
    double initial_y = 0.0;
  };

  typedef boost::function<void(double, double)> Callback;
  DynamicTarget(ros::NodeHandle nh_private, Callback callback, Params params);
  ~DynamicTarget();

private:
  struct Private;
  std::unique_ptr<Private> impl_;
};

}  // namespace ros_planner
