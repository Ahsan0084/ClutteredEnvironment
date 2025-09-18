import math
import numpy as np
import casadi as ca
from typing import Dict
from collections import namedtuple

kbm_state = namedtuple("kbm_state", ["xp", "yp", "yaw", "v", "T", "delta"])
kbm_params = namedtuple(
    "kbm_params",
    [
        "Q1",
        "Q2",
        "R1",
        "R2",
        "lr",
        "lf",
        "a",
        "b",
        "tau",
        "car_width",
        "car_length",
        "obstacle_buffer",
    ],
)
model_info = namedtuple("model_info", ["name", "f", "x", "xdot", "u", "p", "cost_expr"])
seg_params = namedtuple(
    "seg_params",
    ["xp", "yp", "car_width", "car_length", "obstacle_buffer", "additional_buffer"],
)


def kinematic_model_car_nonconvex_mpc():

    # CasADi - states
    # The full state vector is a concatenation of the kbm_state and the reference
    x = kbm_state(*[ca.SX.sym(name) for name in kbm_state._fields])
    xbar = kbm_state(*[ca.SX.sym(f"{name}_bar") for name in kbm_state._fields])
    xxbar = ca.vertcat(*x, *xbar)

    xdot = kbm_state(*[ca.SX.sym(f"{name}_dot") for name in kbm_state._fields])
    xbardot = kbm_state(*[ca.SX.sym(f"{name}_bar_dot") for name in kbm_state._fields])
    xxbardot = ca.vertcat(*xdot, *xbardot)

    # CasADi - input
    dT = xdot.T
    ddelta = xdot.delta
    u = ca.vertcat(dT, ddelta)  # TODO: Add obstacle constraints

    # parameters
    p = kbm_params(*[ca.SX.sym(name) for name in kbm_params._fields])

    beta = ca.atan2(ca.tan(x.delta) * p.lr, p.lf + p.lr)
    u_kin = p.a * x.T + p.b
    v_x = x.v * ca.cos(x.yaw + beta)
    v_y = x.v * ca.sin(x.yaw + beta)

    f_expl = ca.vertcat(
        v_x,
        v_y,
        x.v * ca.sin(beta) / p.lr,
        -1 / p.tau * x.v + 1 / p.tau * u_kin,
        dT,
        ddelta,
        0,
        0,
        0,
        0,
        0,
        0,
    )

    # # cost
    eX = x.xp - xbar.xp
    eY = x.yp - xbar.yp

    c_eX = eX * eX * p.Q1
    c_eY = eY * eY * p.Q2
    c_dT = dT * dT * p.R1
    c_ddelta = ddelta * ddelta * p.R2

    cost = c_eX + c_eY + c_dT + c_ddelta
    # (x.yaw - xbar.yaw)**2 + (x.v - xbar.v)**2 + (x.T - xbar.T)**2 + (x.delta - xbar.delta)**2

    # nonlinear track constraints
    # constraint.expr = vertcat(radius_sq) - not required at the moment

    return model_info(
        "kinematic_model_nonconvex_mpc", f_expl, xxbar, xxbardot, u, p, cost
    )


def kinematic_model_seg_nonconvex_mpc():
    # State
    x = ca.vertcat(ca.SX.sym("px"), ca.SX.sym("py"))
    # Input
    u = ca.vertcat(ca.SX.sym("dx"), ca.SX.sym("dy"))
    # Dynamics
    discrete_dynamics = x + u[:2]
    # Parameters
    p = seg_params(*[ca.SX.sym(name) for name in seg_params._fields])

    offset_cost_factor = 100
    eps = 1e-4
    dxy = u[:2]
    cost_expr = offset_cost_factor * ca.sqrt(dxy.T @ dxy + eps)

    return model_info(
        "kinematic_model_segment", discrete_dynamics, x, u, u, p, cost_expr
    )
