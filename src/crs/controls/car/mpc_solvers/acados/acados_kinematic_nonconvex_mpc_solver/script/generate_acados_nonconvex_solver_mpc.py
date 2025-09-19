import argparse
from typing import Dict, List, Tuple
from collections import namedtuple
import os
import itertools as it
import numpy as np
import casadi as ca
import rospkg
import yaml

from acados_template import (
    AcadosModel,
    AcadosOcp,
    AcadosOcpSolver,
    AcadosMultiphaseOcp,
    AcadosOcpDims,
    AcadosOcpConstraints,
    AcadosOcpCost,
    AcadosOcpOptions,
)
from kinematic_model_nonconvex_mpc import (
    kinematic_model_car_nonconvex_mpc,
    kinematic_model_seg_nonconvex_mpc,
    kbm_params,
    model_info,
)

obst_var = namedtuple("obst_var", ["xi", "mu_o"])

SMALL = -1e10  # lower bound, when it is required

XI_SCALE = 50
MU_SCALE = 50
OBSTACLE_CONSTRAINT_SCALE = 50
OFFSET_COST_FACTOR = 1


def build_solver(cfg, acados_source_path: str):
    constraints_dict = cfg["model_bounds"]
    N_kbm = cfg["solver_params"]["N"]
    N_seg = cfg["solver_params"]["num_segments"]
    n_obstacles = cfg["solver_params"]["num_obstacles"]
    Ts = cfg["solver_params"]["Ts"]

    euclidean_offset_cost = cfg["solver_params"]["euclidean_offset_cost"]
    if euclidean_offset_cost:
        # If this flag is set, the offset cost segments do not worry about
        # obstacles. There is only one segment which leads the system all the
        # way to the target. Asymptotic stability is not guaranteed.
        assert N_seg == 1

    ocp = AcadosMultiphaseOcp([N_kbm, 1, N_seg])

    kbm_model_info = kinematic_model_car_nonconvex_mpc()
    seg_model_info = kinematic_model_seg_nonconvex_mpc()

    kbm_ocp = build_kbm_ocp(kbm_model_info, constraints_dict, n_obstacles)
    transition_ocp = build_transition_ocp(kbm_ocp.model)
    seg_ocp = build_seg_ocp(
        seg_model_info, constraints_dict, n_obstacles, euclidean_offset_cost
    )

    ocp.set_phase(kbm_ocp, 0)
    ocp.set_phase(transition_ocp, 1)
    ocp.set_phase(seg_ocp, 2)

    # Set the options
    ocp.mocp_opts.integrator_type = ["ERK", "DISCRETE", "DISCRETE"]

    opts = AcadosOcpOptions()
    opts.time_steps = np.array(
        N_kbm * [Ts]  # kbm model
        + [1.0]  # transition model, doesn't matter
        + N_seg * [1.0]  # segment model, doesm't matter
    )

    opts.tf = N_kbm * Ts + 1.0 + N_seg
    opts.qp_solver = "PARTIAL_CONDENSING_HPIPM"
    opts.nlp_solver_type = "SQP_RTI"
    opts.globalization = "MERIT_BACKTRACKING"
    opts.hessian_approx = "EXACT"
    opts.levenberg_marquardt = 1e-3
    opts.regularize_method = "PROJECT"
    opts.sim_method_num_stages = 3
    opts.sim_method_num_steps = 4
    opts.print_level = 0
    opts.tol = 1e-4

    ocp.solver_options = opts

    ocp.acados_include_path = acados_source_path + "/include"
    ocp.acados_lib_path = acados_source_path + "/lib"

    ocp.code_export_directory = "lib"

    # create solver with agent specific code files
    filename = "lib/acados_kinematic_nonconvex_mpc_solver_config.json"
    AcadosOcpSolver.generate(ocp, json_file=filename)


def build_kbm_ocp(
    kbm_model_info: model_info, constraints_dict: Dict[str, float], n_obstacles: int = 1
) -> AcadosOcp:
    #######################################################
    ## Create the model
    model = AcadosModel()
    model.name = "kbm"

    obst_vars, obst_params = create_obst_vars(n_obstacles)

    model.x = kbm_model_info.x
    model.xdot = kbm_model_info.xdot
    model.u = ca.vertcat(kbm_model_info.u, *it.chain.from_iterable(obst_vars))
    model_params_array = ca.vertcat(*kbm_model_info.p)
    model.p = ca.vertcat(
        model_params_array, *[obst.reshape((8, 1)) for obst in obst_params]
    )
    model.f_expl_expr = kbm_model_info.f

    #######################################################
    ## Create the dimensions and constraints

    # Basic dimensions
    dims = AcadosOcpDims()
    dims.nx = model.x.rows()
    dims.nu = model.u.rows()
    dims.np = model.p.rows()

    constraints = AcadosOcpConstraints()

    # State constraints
    x_min = constraints_dict["x_min"]
    x_max = constraints_dict["x_max"]
    y_min = constraints_dict["y_min"]
    y_max = constraints_dict["y_max"]
    v_min = constraints_dict["v_min"]
    v_max = constraints_dict["v_max"]
    delta_min = constraints_dict["delta_min"]
    delta_max = constraints_dict["delta_max"]

    v_bar_min, v_bar_max = 0, 0  # reference must be steady state
    T_bar_min, T_bar_max = 0, 0

    lbx_state = np.array(
        [
            x_min,
            y_min,
            v_min,
            delta_min,
            x_min,
            y_min,
            v_bar_min,
            T_bar_min,
            delta_min,
        ]
    )
    ubx_state = np.array(
        [
            x_max,
            y_max,
            v_max,
            delta_max,
            x_max,
            y_max,
            v_bar_max,
            T_bar_max,
            delta_max,
        ]
    )
    idxbx_state = np.array([0, 1, 3, 5, 6, 7, 9, 10, 11])
    dims.nbx = len(idxbx_state)
    constraints.lbx = lbx_state
    constraints.ubx = ubx_state
    constraints.idxbx = idxbx_state

    # Initial state constraints: equality constraints for the non-reference values
    dims.nbx_0 = dims.nx // 2
    constraints.idxbx_0 = np.arange(dims.nbx_0)
    constraints.lbx_0 = np.zeros(dims.nbx_0)  # placeholder
    constraints.ubx_0 = np.zeros(dims.nbx_0)  # placeholder

    # Input constraints
    dims.nbu = 2
    constraints.idxbu = np.arange(dims.nbu)
    constraints.lbu = np.array(
        [constraints_dict["dT_min"], constraints_dict["ddelta_min"]]
    )
    constraints.ubu = np.array(
        [constraints_dict["dT_max"], constraints_dict["ddelta_max"]]
    )

    obst_constraints = obstacle_constraint_exprs(
        obst_vars, obst_params, model.x[:6], n_obstacles, kbm_model_info.p
    )

    model.con_h_expr = ca.vertcat(*obst_constraints)
    dims.nh = model.con_h_expr.rows()
    constraints.uh = np.zeros(dims.nh)
    constraints.lh = np.full_like(constraints.uh, SMALL)

    model.con_h_expr_0 = model.con_h_expr
    dims.nh_0 = dims.nh
    constraints.uh_0 = constraints.uh
    constraints.lh_0 = constraints.lh

    #######################################################
    ## Define the cost
    cost = AcadosOcpCost()
    cost.cost_type = "EXTERNAL"
    model.cost_expr_ext_cost = kbm_model_info.cost_expr
    model.cost_expr_ext_cost_0 = kbm_model_info.cost_expr

    # #######################################################
    ## Define the slack
    # Slack for obstacle avoidance and for dynamics. Here are the penalties
    slack_linear = 1e3
    slack_quadratic = 1e3

    dims.nsh = dims.nh
    constraints.idxsh = np.arange(dims.nh)

    dims.nsbx = 4
    constraints.idxsbx = np.array([2, 3, 6, 8])

    dims.ns = dims.nsh + dims.nsbx

    cost.zl = np.full(dims.ns, slack_linear)
    cost.zu = np.full(dims.ns, slack_linear)
    cost.Zl = np.full(dims.ns, slack_quadratic)
    cost.Zu = np.full(dims.ns, slack_quadratic)

    dims.nsh_0 = dims.nh_0
    constraints.idxsh_0 = np.arange(dims.nh_0)
    dims.ns_0 = dims.nsh_0

    cost.zl_0 = np.full(dims.ns_0, slack_linear)
    cost.zu_0 = np.full(dims.ns_0, slack_linear)
    cost.Zl_0 = np.full(dims.ns_0, slack_quadratic)
    cost.Zu_0 = np.full(dims.ns_0, slack_quadratic)

    #######################################################
    ## Define the OCP
    kbm_ocp = AcadosOcp()
    kbm_ocp.model = model
    kbm_ocp.dims = dims
    kbm_ocp.constraints = constraints
    kbm_ocp.cost = cost
    kbm_ocp.parameter_values = np.zeros(kbm_ocp.dims.np)  # placeholder

    kbm_ocp.code_export_directory = "lib"

    return kbm_ocp


def build_seg_ocp(
    seg_model_info: model_info,
    constraints_dict: Dict[str, int],
    n_obstacles: int = 1,
    euclidean_offset_cost: bool = False,
) -> AcadosOcp:

    #######################################################
    ## Create the model
    model = AcadosModel()
    model.name = "seg"

    obst_vars, obst_params = create_obst_vars(n_obstacles)

    model.x = seg_model_info.x
    model.u = ca.vertcat(seg_model_info.u, *it.chain.from_iterable(obst_vars))
    model_params_array = ca.vertcat(*seg_model_info.p)
    model.p = ca.vertcat(
        model_params_array, *[obst.reshape((8, 1)) for obst in obst_params]
    )
    model.disc_dyn_expr = seg_model_info.f

    #######################################################
    ## Create the dimensions and constraints

    # Basic dimensions
    dims = AcadosOcpDims()
    dims.nx = model.x.rows()
    dims.nu = model.u.rows()
    dims.np = model.p.rows()
    constraints = AcadosOcpConstraints()

    # State constraints
    x_min = constraints_dict["x_min"]
    x_max = constraints_dict["x_max"]
    y_min = constraints_dict["y_min"]
    y_max = constraints_dict["y_max"]

    dims.nbx = 2
    constraints.lbx = np.array([x_min, y_min])
    constraints.ubx = np.array([x_max, y_max])
    constraints.idxbx = np.arange(dims.nbx)

    dims.nbu = 2
    xrange = x_max - x_min
    yrange = y_max - y_min
    constraints.lbu = np.array([-xrange, -yrange])
    constraints.ubu = np.array([xrange, yrange])
    constraints.idxbu = np.arange(dims.nbu)

    # Terminal state constraints
    dims.nh_e = 2
    model.con_h_expr_e = model.x - model.p[:2]
    constraints.uh_e = np.zeros(dims.nh_e)
    constraints.lh_e = np.zeros(dims.nh_e)

    if not euclidean_offset_cost:
        w = seg_model_info.p.car_width
        h = seg_model_info.p.car_length
        obstacle_buffer = seg_model_info.p.obstacle_buffer
        additional_buffer = seg_model_info.p.additional_buffer
        min_buffer = np.sqrt((w / 2) ** 2 + (h / 2) ** 2)
        total_buffer = min_buffer + obstacle_buffer + additional_buffer

        obst_constraints = line_obstacle_constraint_exprs(
            obst_vars, obst_params, model.x, model.u[:2], n_obstacles, total_buffer
        )

        model.con_h_expr = ca.vertcat(*obst_constraints)
        dims.nh = model.con_h_expr.rows()
        constraints.uh = np.zeros(dims.nh)
        constraints.lh = np.full_like(constraints.uh, SMALL)

    ###########################################################
    ## Define the cost
    cost = AcadosOcpCost()
    cost.cost_type = "EXTERNAL"
    eps = 5e-5
    dxy = model.u[:2]
    model.cost_expr_ext_cost = OFFSET_COST_FACTOR * ca.sqrt(dxy.T @ dxy + eps)

    ###########################################################
    ## Define the slack
    # Slack for obstacle avoidance and for dynamics. Here are the penalties
    slack_linear = 1e3
    slack_quadratic = 1e3

    dims.nsh = dims.nh
    constraints.idxsh = np.arange(dims.nh)
    dims.ns = dims.nsh

    cost.zl = np.full(dims.ns, slack_linear)
    cost.zu = np.full(dims.ns, slack_linear)
    cost.Zl = np.full(dims.ns, slack_quadratic)
    cost.Zu = np.full(dims.ns, slack_quadratic)

    #######################################################
    ## Define the OCP
    seg_ocp = AcadosOcp()
    seg_ocp.model = model
    seg_ocp.dims = dims
    seg_ocp.constraints = constraints
    seg_ocp.cost = cost
    seg_ocp.parameter_values = np.zeros(dims.np)  # placeholder

    seg_ocp.code_export_directory = "lib"

    return seg_ocp


def build_transition_ocp(kbm_model: AcadosModel) -> AcadosOcp:
    """
    The transition ocp serves two purposes
        1. Enforce the terminal equality constraint
        2. Translate from the kbm dynamics to the segment dynamics
    """
    model = AcadosModel()
    model.name = "transition"

    # Define the state
    # Transitions from the kbm state to the seg state
    model.x = kbm_model.x
    model.disc_dyn_expr = model.x[:2]
    model.u = ca.SX()

    dims = AcadosOcpDims()
    dims.nx = model.x.rows()

    # constraint: state equals the reference
    constraints = AcadosOcpConstraints()
    model.con_h_expr = model.x[: dims.nx // 2] - model.x[dims.nx // 2 :]
    dims.nh = model.con_h_expr.rows()
    constraints.uh = np.zeros(dims.nh)
    constraints.lh = np.zeros(dims.nh)

    # Define the OCP
    transition_ocp = AcadosOcp()
    transition_ocp.model = model
    transition_ocp.dims = dims
    transition_ocp.constraints = constraints

    transition_ocp.code_export_directory = "lib"
    return transition_ocp


def create_obst_vars(n_obst: int):
    obst_vars = [
        obst_var(ca.SX.sym(f"xi{i}", 2, 1), ca.SX.sym(f"mu_o{i}"))
        for i in range(n_obst)
    ]
    obst_params = [ca.SX.sym(f"obst_{i}", 2, 4) for i in range(n_obst)]
    return obst_vars, obst_params


def get_car_vertices(x: ca.SX, params: kbm_params) -> ca.SX:
    offset = x[:2]
    theta = x[2]
    m = ca.SX(2, 2)
    m[0, 0] = ca.cos(theta)
    m[0, 1] = -ca.sin(theta)
    m[1, 0] = ca.sin(theta)
    m[1, 1] = ca.cos(theta)

    # These numbers are defined in CarTrackVisualizer.h
    # TODO: Make them parameters
    w = params.car_width
    h = params.car_length
    centered_vehicle = np.array(
        [
            [-h / 2, h / 2, h / 2, -h / 2],
            [w / 2, w / 2, -w / 2, -w / 2],
        ]
    )
    return m @ centered_vehicle + ca.repmat(offset, (1, 4))


def obstacle_constraint_exprs(
    obst_vars: List[obst_var],
    obst_params: List[ca.SX],
    x: ca.SX,
    n_obst: int,
    params: kbm_params,
):
    """
    Create obstacle constraints of the form
        -v(T) @ xi - mu_r <= 0
        obst @ xi - mu_o <= 0
        1/4 xi.T xi + mu_r + mu_o + dmin2 <= 0
    """
    dmin2 = params.obstacle_buffer**2

    constraint_exprs = []
    vehicle_mat = get_car_vertices(x, params)
    for i in range(n_obst):
        xi_unscaled, mu_o_unscaled = obst_vars[i]
        xi = xi_unscaled / XI_SCALE
        mu_o = mu_o_unscaled / MU_SCALE

        obst_mat = obst_params[i]

        constraint_exprs.append(
            OBSTACLE_CONSTRAINT_SCALE
            * (-vehicle_mat.T @ xi + dmin2 + mu_o + 1 / 4 * xi.T @ xi)
        )
        constraint_exprs.append(OBSTACLE_CONSTRAINT_SCALE * (obst_mat.T @ xi - mu_o))

    return constraint_exprs


def line_obstacle_constraint_exprs(
    obst_vars: List[obst_var],
    obst_params: List[ca.SX],
    x: ca.SX,
    u: ca.SX,
    n_obst: int,
    buffer: float,
):
    """
    Create obstacle constraints of the form
        -v(T) @ xi - mu_r <= 0
        obst @ xi - mu_o <= 0
        1/4 xi.T xi + mu_r + mu_o + dmin2 <= 0
    """
    dmin2 = buffer**2

    constraint_exprs = []
    for i in range(n_obst):
        xi_unscaled, mu_o_unscaled = obst_vars[i]
        xi = xi_unscaled / XI_SCALE
        mu_o = mu_o_unscaled / MU_SCALE

        line_mat = ca.horzcat(x, x + u)
        obst_mat = obst_params[i]

        constraint_exprs.append(
            OBSTACLE_CONSTRAINT_SCALE
            * (-line_mat.T @ xi + dmin2 + mu_o + 1 / 4 * xi.T @ xi)
        )
        constraint_exprs.append(OBSTACLE_CONSTRAINT_SCALE * (obst_mat.T @ xi - mu_o))

    return constraint_exprs


if __name__ == "__main__":
    parser = argparse.ArgumentParser(
        description="Create a new Acados nonconvex MPC solver for the kinematic model"
    )
    parser.add_argument(
        "--config",
        type=str,
        help="Name of the configuration file",
        default="solver_nonconvex_mpc.yaml",
    )
    parser.add_argument(
        "--acados_source",
        type=str,
        help="Path to the acados source",
        default=os.environ["ACADOS_SOURCE_DIR"],
    )
    arg_string = "--config solver_nonconvex_mpc.yaml --acados_source /code/src/crs/controls/car/mpc_solvers/acados"
    args = parser.parse_args(arg_string.split())

    try:
        rospack = rospkg.RosPack()
        controller_path = rospack.get_path("acados_kinematic_nonconvex_mpc_solver")
        os.chdir(controller_path)
    except:
        print(
            "Did not find rospackage acados_kinematic_nonconvex_mpc_solver. Assuming script is called from the scripts folder."
        )
        os.chdir("../src")
        controller_path = "../"

    with open(
        os.path.join(controller_path, "config", "solver_nonconvex_mpc.yaml")
    ) as f:
        cfg = yaml.load(f, Loader=yaml.loader.SafeLoader)
        build_solver(cfg, args.acados_source)
