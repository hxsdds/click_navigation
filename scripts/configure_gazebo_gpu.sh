#!/usr/bin/env bash

configure_gazebo_gpu() {
    [[ "${CLICK_NAV_GUI:-true}" == true ]] || return 0
    [[ -n "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ]] || return 0
    if [[ -v LIBGL_ALWAYS_SOFTWARE || -v GALLIUM_DRIVER || -v MESA_D3D12_DEFAULT_ADAPTER_NAME ||
          -v __NV_PRIME_RENDER_OFFLOAD || -v __GLX_VENDOR_LIBRARY_NAME ]]; then
        return 0
    fi

    if [[ -c /dev/dxg && -x /usr/lib/wsl/lib/nvidia-smi ]] &&
        timeout 4 /usr/lib/wsl/lib/nvidia-smi -L 2>/dev/null | grep -i NVIDIA >/dev/null; then
        export GALLIUM_DRIVER=d3d12 MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA
        echo 'Gazebo GPU preference: NVIDIA via WSLg D3D12'
    elif [[ -r /proc/driver/nvidia/version && -n "${DISPLAY:-}" ]] &&
        command -v xrandr >/dev/null &&
        timeout 3 xrandr --listproviders 2>/dev/null | grep 'name:NVIDIA-G' >/dev/null; then
        export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia
        echo 'Gazebo GPU preference: NVIDIA via PRIME Render Offload'
    fi
}
