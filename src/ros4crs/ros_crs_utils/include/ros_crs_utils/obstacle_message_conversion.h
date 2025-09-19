#pragma once

#include <memory>
#include <geometry_msgs/PoseArray.h>
#include <commons/obstacle.h>

namespace message_conversion
{

std::unique_ptr<const crs_controls::ObstacleVector> convertObstacles(const geometry_msgs::PoseArray& msg);

}  // namespace message_conversion
