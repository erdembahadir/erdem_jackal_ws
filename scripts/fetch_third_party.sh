#!/bin/bash
# Fetch the pinned third-party sources into src/third_party (git-ignored). Run on a new machine
# (PC or robot) before `colcon build`.
set -e
cd "$(dirname "$0")/../src/third_party"
# small_gicp: header-light MIT library (Eigen + OpenMP only), used by erdem_treadmill_estimator
SMALL_GICP_COMMIT=fa0cfc983417c044b6036f71dfa448038bb9c820
if [ ! -d small_gicp ]; then git clone https://github.com/koide3/small_gicp.git; fi
git -C small_gicp fetch -q origin
git -C small_gicp checkout -q "$SMALL_GICP_COMMIT"
echo "small_gicp at $SMALL_GICP_COMMIT"
