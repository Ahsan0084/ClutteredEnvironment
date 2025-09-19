#ifndef SRC_CRS_PLANNING_COMMON_INCLUDE_PLANNING_CARTESIAN_REFERENCE_POINT
#define SRC_CRS_PLANNING_COMMON_INCLUDE_PLANNING_CARTESIAN_REFERENCE_POINT

namespace crs_planning
{

struct cartesian_reference_point
{
  double x;
  double y;

  /// default constructor
  cartesian_reference_point()
  {
  }

  /// Constructor with input points
  cartesian_reference_point(double x_in, double y_in) : x(x_in), y(y_in)
  {
  }
};
}  // namespace crs_planning
#endif /* SRC_CRS_PLANNING_COMMON_INCLUDE_PLANNING_CARTESIAN_REFERENCE_POINT */
