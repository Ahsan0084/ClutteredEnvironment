#pragma once

#include <commons/geometry_utils.h>
#include <CGAL/Simple_cartesian.h>

// NOTE: This assumes the simple cartesian kernel

namespace commons
{

typedef CGAL::Simple_cartesian<double> Kernel;
typedef Kernel::Point_2 Point_2;
typedef Kernel::Segment_2 Segment_2;
typedef Kernel::Triangle_2 Triangle_2;

static inline Point_2 to_cgal_point(const geometry::Vertex& vertex)
{
  return { vertex[0], vertex[1] };
}

static inline geometry::Vertex from_cgal_point(const Point_2& point)
{
  return { CGAL::to_double(point.x()), CGAL::to_double(point.y()) };
}

static inline Triangle_2 to_cgal_triangle(const geometry::Triangle& triangle)
{
  return { to_cgal_point(triangle.v1), to_cgal_point(triangle.v2), to_cgal_point(triangle.v3) };
}

}  // end namespace commons
