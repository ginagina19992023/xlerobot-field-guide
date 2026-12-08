#!/bin/bash
# Check the arms without having to remember the conda dance.
#   ./scripts/check_arms.sh
set -e
source ~/miniconda3/etc/profile.d/conda.sh
conda activate lerobot
exec python "$(dirname "$0")/check_arms.py" "$@"
