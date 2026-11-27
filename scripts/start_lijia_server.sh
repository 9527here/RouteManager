#!/usr/bin/env bash
# 收包服务器只启动一个 Isaac 实例。网页视口与七路机载相机共享同一张物理卡。
set -euo pipefail
deploy_root="${LIJIA_DEPLOY_ROOT:-$HOME/lijia-eval}"
release="${LIJIA_RELEASE:-$deploy_root/releases/20261127/礼嘉3DGS_H012双柜评测场景}"
image="${LIJIA_IMAGE:-ljy-lijia-os:jammy-20261127-gfx}"
service_name="${LIJIA_CONTAINER:-ljy-lijia-h012}"
if docker container inspect "$service_name" >/dev/null 2>&1; then
    label=$(docker inspect -f '{{index .Config.Labels "routemanager.lijia.path"}}' "$service_name")
    [[ "$label" == "$deploy_root" ]] || { echo "同名容器属于其他部署。"; exit 1; }
    exec docker start "$service_name"
fi
gpu="${LIJIA_GPU_UUID:-$(cat "$deploy_root/service/gpu.uuid")}"
nvidia-smi -i "$gpu" --query-gpu=name,pci.bus_id --format=csv,noheader
test -x "$deploy_root/runtime/bin/python"
test -f "$release/scene/layout.json"
test -f /opt/ros/humble/setup.bash
mkdir -p "$deploy_root/kit-user" "$deploy_root/state"
graphics_files=(
    /usr/share/vulkan/icd.d/nvidia_icd.json
    /usr/share/glvnd/egl_vendor.d/10_nvidia.json
    /usr/share/vulkan/implicit_layer.d/nvidia_layers.json
    /usr/lib/x86_64-linux-gnu/libnvidia-ngx.so.1
    /usr/share/nvidia/nvoptix.bin
)
graphics_mounts=()
for driver_file in "${graphics_files[@]}"; do
    graphics_mounts+=(--mount "type=bind,source=$driver_file,target=$driver_file,readonly")
done
exec docker run -d --init --restart unless-stopped --name "$service_name" \
    --label "routemanager.lijia.path=$deploy_root" --stop-timeout 45 \
    --user "$(id -u):$(id -g)" --network host --ipc host \
    --gpus "device=$gpu" -e NVIDIA_DRIVER_CAPABILITIES=graphics,display,utility,compute \
    -e VK_ICD_FILENAMES=/usr/share/vulkan/icd.d/nvidia_icd.json \
    "${graphics_mounts[@]}" \
    -v "$deploy_root:$deploy_root" -v /opt/ros/humble:/opt/ros/humble:ro \
    -w "$release" -e "HOME=$deploy_root/kit-user" -e "ISAAC_PYTHON=$deploy_root/runtime/bin/python" \
    -e ROS_DOMAIN_ID=177 -e ROS_LOCALHOST_ONLY=1 -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    -e OPENBLAS_NUM_THREADS=1 -e OMP_NUM_THREADS=4 -e MKL_NUM_THREADS=1 \
    -e PYTHONUNBUFFERED=1 -e LANG=C.UTF-8 -e QT_X11_NO_MITSHM=1 \
    "$image" xvfb-run -a -s "-screen 0 1600x900x24 -nolisten tcp" \
    /usr/bin/python3 -m power_eval.lijia.server --data "$deploy_root/state"
