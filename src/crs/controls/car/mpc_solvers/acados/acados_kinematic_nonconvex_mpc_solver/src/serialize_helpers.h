#pragma once
#include "acados_kinematic_nonconvex_mpc_solver/acados_kinematic_nonconvex_mpc_solver.h"

// TODO: These should be moved to a config file! They must match the acados solver's config
static const double XI_SCALE = 50;
static const double MU_SCALE = 50;

namespace mpc_solvers
{
namespace kinematic_solvers
{
static inline size_t fill_array(const AcadosNonconvexSolver::obstacle_plane& plane, double arr[])
{
  arr[0] = plane.xi[0] * XI_SCALE;
  arr[1] = plane.xi[1] * XI_SCALE;
  arr[2] = plane.mu * MU_SCALE;
  return 3;
}

static inline size_t fill_array(const std::vector<AcadosNonconvexSolver::obstacle_plane>& planes, double arr[])
{
  size_t idx = 0;
  for (const auto& plane : planes)
  {
    size_t elements = fill_array(plane, &arr[idx]);
    idx += elements;
  }
  return idx;
}

static inline size_t fill_array(const AcadosNonconvexSolver::kbm_state& state, double arr[])
{
  arr[0] = state.x;
  arr[1] = state.y;
  arr[2] = state.yaw;
  arr[3] = state.velocity;
  arr[4] = state.torque;
  arr[5] = state.steer;
  return 6;
}

static inline size_t fill_array(const AcadosNonconvexSolver::kbm_input& input, double arr[])
{
  arr[0] = input.dTorque;
  arr[1] = input.dSteer;
  size_t elements = fill_array(input.planes, &arr[2]);
  return elements + 2;
}

static inline size_t fill_array(const AcadosNonconvexSolver::seg_state& state, double arr[])
{
  arr[0] = state.x;
  arr[1] = state.y;
  return 2;
}

static inline size_t fill_array(const AcadosNonconvexSolver::seg_input& input, double arr[])
{
  arr[0] = input.dx;
  arr[1] = input.dy;
  size_t elements = fill_array(input.planes, &arr[2]);
  return elements + 2;
}

static inline size_t read_array(AcadosNonconvexSolver::obstacle_plane& plane, const double arr[])
{
  plane.xi[0] = arr[0] / XI_SCALE;
  plane.xi[1] = arr[1] / XI_SCALE;
  plane.mu = arr[2] / MU_SCALE;
  return 3;
}

static inline size_t read_array(std::vector<AcadosNonconvexSolver::obstacle_plane>& planes, const double arr[])
{
  size_t idx = 0;
  for (auto& plane : planes)
  {
    size_t n_elements = read_array(plane, &arr[idx]);
    idx += n_elements;
  }
  return idx;
}

static inline size_t read_array(AcadosNonconvexSolver::kbm_state& state, const double arr[])
{
  state.x = arr[0];
  state.y = arr[1];
  state.yaw = arr[2];
  state.velocity = arr[3];
  state.torque = arr[4];
  state.steer = arr[5];
  return 6;
}

static inline size_t read_array(AcadosNonconvexSolver::kbm_input& input, const double arr[])
{
  input.dTorque = arr[0];
  input.dSteer = arr[1];
  size_t elements = read_array(input.planes, &arr[2]);
  return elements + 2;
}

static inline size_t read_array(AcadosNonconvexSolver::seg_state& state, const double arr[])
{
  state.x = arr[0];
  state.y = arr[1];
  return 2;
}

static inline size_t read_array(AcadosNonconvexSolver::seg_input& input, const double arr[])
{
  input.dx = arr[0];
  input.dy = arr[1];
  size_t elements = read_array(input.planes, &arr[2]);
  return elements + 2;
}

}  // namespace kinematic_solvers
}  // namespace mpc_solvers
