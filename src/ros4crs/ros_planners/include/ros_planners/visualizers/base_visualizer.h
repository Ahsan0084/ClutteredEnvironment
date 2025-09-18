#pragma once

#include <ros/ros.h>

class BasePlannerVisualizer
{
public:
  virtual void visualize() = 0;
};
