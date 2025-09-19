#pragma once

#include <segment_planner/segment_planner.h>
#include <ros_planners/visualizers/base_visualizer.h>
#include <ros/ros.h>
#include "ros/publisher.h"

using crs_planning::SegmentPlanner;

class SegmentPlannerVisualizer : public BasePlannerVisualizer
{
public:
  SegmentPlannerVisualizer(ros::NodeHandle nh_private, std::shared_ptr<crs_planning::SegmentPlanner> segment_planner);

  virtual void visualize() override;

private:
  void visualizeRoadmap(void);
  void visualizePath(void);
  void visualizeInflatedObstacles(void);

  ros::Publisher roadmap_publisher_;
  ros::Publisher inflated_obstacles_publisher_;
  ros::Publisher shortest_path_publisher_;

  std::shared_ptr<SegmentPlanner> planner_;
  ros::Timer visualization_timer_;
  bool roadmap_visualized_ = false;  // have we shown the roadmap yet?
};
