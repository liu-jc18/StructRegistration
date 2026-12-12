#!/bin/sh
# Registers the bundled room1 scans (0..6) against the target GMM and checks the
# error against the ground truth poses. Extra arguments are passed to the binary:
#   run_demo.sh [max_angle_deg] [max_trans_m] [ids...]
set -e
DATA_DIR="${STRUCTREG_DATA:-/structreg/data/room1}"
exec /structreg/examples/structreg_headless "$DATA_DIR" "$@"
