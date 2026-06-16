# Contributing

Thanks for your interest in improving this project. It is meant to be a clean,
reproducible research base, so contributions that keep it that way are very
welcome.

## Getting set up

```bash
# 1. ROS 2 Humble + Ignition Fortress (see README "Requirements")
# 2. Build OpenVINS (pinned, reproducible)
bash scripts/setup_openvins.sh
# 3. Install the autonomy stack (Nav2 + RTAB-Map) from apt
bash scripts/install_nav_deps.sh
# 4. (optional) wheel+IMU EKF
bash scripts/setup_robot_localization.sh
```

Third-party source (OpenVINS, optionally Nav2/RTAB-Map) lives under `src/` and is
**git-ignored** — it is fetched on demand by the setup scripts / `.repos`
manifests and must never be committed.

## Coding conventions

- **Python**: PEP 8, 4-space indent, type hints where practical. Every node sets
  `use_sim_time` and declares its parameters. Keep nodes single-purpose.
- **Bash**: `set -eo pipefail`, a short header comment describing the script, and
  `"${VAR}"` quoting. Keep scripts idempotent and safe to re-run.
- **Comments** explain *why*, not *what*. No narrating comments.
- Match the existing style of the file you are editing.

## Before opening a PR

1. Verify scripts parse:
   ```bash
   for f in scripts/*.py; do python3 -m py_compile "$f"; done
   for f in scripts/*.sh; do bash -n "$f"; done
   ```
2. Validate launch files parse (`ros2 launch ... --show-args` or import-parse).
3. Smoke-test the pipeline end to end:
   ```bash
   bash scripts/start_autonomy.sh    # terminal 1 — wait for AUTONOMY STACK READY
   bash scripts/navigation.sh        # terminal 2
   ```
4. If you change VIO/calibration, re-run the evaluation harness and report
   ATE/RPE (`scripts/run_openvins_baseline_eval.sh`).
5. Do not commit build artifacts (`build/`, `install/`, `log/`), runtime outputs
   (`*.db`, bags), or anything under `src/`.

## Commit messages

Use clear, imperative summaries scoped to one logical change, e.g.
`fix(nav): bring Nav2 up before SLAM to avoid lifecycle bringup race`.

## Reporting issues

Please include: OS / ROS 2 / Gazebo versions, the exact command, and the
relevant logs (`/tmp/start_autonomy.log`, `/tmp/navigation.log`,
`/tmp/openvins.log`).
