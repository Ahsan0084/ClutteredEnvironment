#!/bin/bash

# exit on error
set -e

cd ${BASH_SOURCE%/*}  # make sure we run in the folder with the python code

# remove old code
if [ -d ../lib ]; then
    rm -r ../lib
fi

# generate c code
python3 generate_acados_nonconvex_solver_mpc.py --config solver_nonconvex_mpc.yaml --acados_source /code/src/crs/controls/car/mpc_solvers/acados
# python3 generate_acados_nonconvex_solver_mpc.py --config solver_nonconvex_mpc.yaml <<< "y"
