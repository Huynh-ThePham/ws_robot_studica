#!/usr/bin/env bash
# Force OpenGL/Vulkan apps (Ignition Gazebo, RViz) onto the discrete NVIDIA GPU
# on Optimus/hybrid laptops. Safe to source from launch scripts.
#
# Disable: USE_GPU=0 bash scripts/start_all.sh
# Headless sim (no Gazebo GUI, sensors still render): GZ_HEADLESS=1

mobile_robot_enable_gpu() {
  if [[ "${USE_GPU:-1}" == "0" ]]; then
    echo "==> USE_GPU=0: leaving default OpenGL vendor (often Intel iGPU)"
    return 1
  fi
  if ! command -v nvidia-smi &>/dev/null; then
    echo "==> No nvidia-smi: GPU offload skipped"
    return 1
  fi
  if ! nvidia-smi -L &>/dev/null; then
    echo "==> NVIDIA driver not usable: GPU offload skipped"
    return 1
  fi

  export __NV_PRIME_RENDER_OFFLOAD="${__NV_PRIME_RENDER_OFFLOAD:-1}"
  export __GLX_VENDOR_LIBRARY_NAME="${__GLX_VENDOR_LIBRARY_NAME:-nvidia}"
  export __VK_LAYER_NV_optimus="${__VK_LAYER_NV_optimus:-NVIDIA_only}"

  local gpu_name
  gpu_name="$(nvidia-smi --query-gpu=name --format=csv,noheader 2>/dev/null | head -1)"
  echo "==> NVIDIA GPU render offload: ${gpu_name:-unknown}"
  return 0
}
