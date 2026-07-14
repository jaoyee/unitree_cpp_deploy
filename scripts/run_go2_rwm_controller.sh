#!/usr/bin/env bash

set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
INTERFACE="${INTERFACE:-lo}"
BUILD_DIR="${BUILD_DIR:-${REPO_ROOT}/deploy/robots/go2/build_rwm}"
CONTROLLER="${BUILD_DIR}/go2_ctrl"

required_policies=(
  rwm_nodr_baseline
  rwm_half_dr_base_clean
  rwm_half_dr_action_noise_clean
  rwm_exp1_olddr
)

for policy in "${required_policies[@]}"; do
  policy_dir="${REPO_ROOT}/logs/go2/${policy}"
  [[ -f "${policy_dir}/exported/policy.onnx" ]] || {
    echo "Missing ONNX policy: ${policy_dir}/exported/policy.onnx" >&2
    exit 2
  }
  [[ -f "${policy_dir}/params/deploy.yaml" ]] || {
    echo "Missing deploy config: ${policy_dir}/params/deploy.yaml" >&2
    exit 2
  }
done

[[ -x "${CONTROLLER}" ]] || {
  echo "Controller binary is missing: ${CONTROLLER}" >&2
  echo "Build deploy/robots/go2 before running this script." >&2
  exit 3
}

cd "${REPO_ROOT}/deploy/robots/go2"
echo "Starting Go2 RWM controller on DDS interface '${INTERFACE}'."
echo "Policy mapping: Up=noDR, Down=half-DR base, Left=half-DR action-noise, Right=old-DR."
exec "${CONTROLLER}" -n "${INTERFACE}"
