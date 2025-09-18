# Steps for running tests

Given an obstacle environment, this script places the car and target in random places and runs the
nonconvex mpc controller. It runs several iterations.

1. Make sure crs is built in Release mode (or RelWithDebugInfo)
3. Make sure the following parameters are commented out so that the values from this script aren't overwritten:
    * `initial_state` in `simulator.yaml`
    * `initial_target` in `planner.yaml`
    * `seed` in `obstacles.yaml`
3. Invoke `roscore` from a terminal in the docker container
3. Invoke the script `./test_controller_success.py` with the necessary arguments. Use the `-h` flag to see their meaning.
4. The results will be stored in a new folder corresponding to your experiment

## To test the nonconvex controller
1. In your `experiments/cluttered/solver.yaml`:
    * Make sure `euclidean_offset_cost` if False
    * Make sure `num_segments` is reasonable, like 3
2. Rebuild
    * Unfortunately, you must force rebuild with `catkin build --force-cmake acados_kinematic_nonconvex_mpc_solver`
    * Then, do `crs build` (from the top-level `/code` folder)
3. Run the tests as above

## To test the nonconvex controller with Euclidean offset cost
Follow the same steps as above, except make sure
* `euclidean_offset_cost` is True
* `num_segments` is 1
