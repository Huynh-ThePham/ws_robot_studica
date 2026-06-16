#!/usr/bin/env bash
# ==========================================================================
# Replay ONE bag through several OpenVINS configs, N times each, then print a
# mean +/- std comparison table (standard OpenVINS baseline vs your fork).
#
# OpenVINS is mildly stochastic (RANSAC, threading), so each config is run N
# times on the SAME bag and the statistics are aggregated -- a single number is
# not enough to claim an improvement.
#
# Usage:
#   bash scripts/compare_runs.sh BAG_DIR [N] [ENTRY ...]
#
# Each ENTRY is  LABEL[:CONFIG_DIR[:OVERLAY_SETUP]]  where:
#   LABEL          row name in the table/CSV          (default = CONFIG_DIR)
#   CONFIG_DIR     config/openvins/<dir>              (default = LABEL)
#   OVERLAY_SETUP  install/setup.bash of a fork build (default = stock build)
#
# Examples:
#   # config variants on the stock build (MSCKF+SLAM vs MSCKF-only):
#   bash scripts/compare_runs.sh BAG 8 studica_sim_baseline studica_sim
#
#   # stock OpenVINS vs your improved FORK, same config, same bag:
#   bash scripts/compare_runs.sh BAG 8 \
#       baseline:studica_sim_baseline \
#       fork:studica_sim_baseline:/path/to/fork_ws/install/setup.bash
#
# Defaults: N=5, entries = "studica_sim_baseline studica_sim"
# Env:
#   RATE=1.0          bag playback rate (forwarded to replay_eval.sh)
#   OUT_ROOT=/tmp/ov_compare   where per-run artifacts + results.csv go
# ==========================================================================
set -eo pipefail

PKG_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BAG_DIR="${1:?usage: compare_runs.sh BAG_DIR [N] [CONFIG_DIR ...]}"
shift

if [[ "${1:-}" =~ ^[0-9]+$ ]]; then
  N="$1"
  shift
else
  N=5
fi
ENTRIES=("$@")
if [[ ${#ENTRIES[@]} -eq 0 ]]; then
  ENTRIES=(studica_sim_baseline studica_sim)
fi

if [[ ! -d "${BAG_DIR}" ]]; then
  echo "ERROR: bag dir not found: ${BAG_DIR}" >&2
  exit 1
fi

OUT_ROOT="${OUT_ROOT:-/tmp/ov_compare}"
RESULTS_CSV="${OUT_ROOT}/results.csv"
mkdir -p "${OUT_ROOT}"

# Fresh results file with a header.
python3 "${PKG_DIR}/scripts/eval_metrics.py" --csv --header --tag x > "${RESULTS_CSV}"

echo "=========================================================="
echo " COMPARE: bag=${BAG_DIR}"
echo "          N=${N}   entries=${ENTRIES[*]}"
echo "          results -> ${RESULTS_CSV}"
echo "=========================================================="

for entry in "${ENTRIES[@]}"; do
  IFS=':' read -r label cfg overlay <<< "${entry}"
  cfg="${cfg:-${label}}"
  label="${label:-${cfg}}"
  if [[ ! -f "${PKG_DIR}/config/openvins/${cfg}/estimator_config.yaml" ]]; then
    echo "WARN: entry '${entry}': config '${cfg}' has no estimator_config.yaml -- skipping" >&2
    continue
  fi
  if [[ -n "${overlay}" && ! -f "${overlay}" ]]; then
    echo "WARN: entry '${entry}': overlay '${overlay}' not found -- skipping" >&2
    continue
  fi
  for i in $(seq 1 "${N}"); do
    OUT="${OUT_ROOT}/${label}/run_$(printf '%02d' "${i}")"
    echo
    echo "########## ${label}  (config ${cfg}${overlay:+ + fork build})  run ${i}/${N} ##########"
    OV_OVERLAY="${overlay}" RATE="${RATE:-1.0}" RESULTS_CSV="${RESULTS_CSV}" \
      RUN_TAG="${label},${i}" \
      bash "${PKG_DIR}/scripts/replay_eval.sh" "${BAG_DIR}" "${cfg}" "${OUT}" || true
  done
done

echo
echo "=========================================================="
echo " SUMMARY (mean +/- std)"
echo "=========================================================="
python3 "${PKG_DIR}/scripts/compare_aggregate.py" "${RESULTS_CSV}"
echo "Per-run CSV : ${RESULTS_CSV}"
echo "Per-run logs: ${OUT_ROOT}/<config>/run_NN/"
