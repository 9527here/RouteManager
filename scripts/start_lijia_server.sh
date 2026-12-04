#!/usr/bin/env bash
# 每套场景独占实例、ROS 域、HTTP 与显卡；同场景的视口与七路相机共享物理世界。
set -euo pipefail
deploy_root="${LIJIA_DEPLOY_ROOT:-$HOME/lijia-eval}"
image="${LIJIA_IMAGE:-ljy-lijia-os:jammy-20261127-gfx}"
station="${LIJIA_SCENE:-3dgs}"
case "$station" in
    3dgs)
        release="${LIJIA_RELEASE:-$deploy_root/releases/20261127/礼嘉3DGS_H012双柜评测场景}"
        service_name="${LIJIA_CONTAINER:-ljy-lijia-h012}"
        kit_home="$deploy_root/kit-user"
        gpu_file="$deploy_root/service/gpu.uuid"
        run=(/usr/bin/python3 -m power_eval.lijia.server --data "$deploy_root/state")
        ;;
    factory|factory-demand|d3-demand|d3-fast)
        release="${LIJIA_RELEASE:-$deploy_root/releases/20261127/lijia-factory}"
        service_name="${LIJIA_CONTAINER:-ljy-lijia-$station-h012}"
        kit_home="$deploy_root/$station-kit-user"
        gpu_file="$deploy_root/service/factory-gpu.uuid"
        domain=179; http_port=18784; tcp_port=18785
        policy=()
        if [[ "$station" == factory-demand ]]; then
            release="${LIJIA_RELEASE:-$deploy_root/releases/20261130/lijia-factory-demand}"
            domain=180; http_port=18794; tcp_port=18795
            policy=(--camera-policy on-demand)
        fi
        archive=(--asset-package "$release/lijia_factory_assets.zip")
        if [[ "$station" == d3-demand || "$station" == d3-fast ]]; then
            release="${LIJIA_RELEASE:-$deploy_root/releases/20261130/lijia-d3-1130}"
            domain=181; http_port=18804; tcp_port=18805
            policy=(--camera-policy on-demand)
            archive=()
            gpu_file="$deploy_root/service/d3-demand-gpu.uuid"
        fi
        if [[ "$station" == d3-fast ]]; then
            release="${LIJIA_RELEASE:-$deploy_root/releases/20261201/lijia-d3-fast}"
            domain=182; http_port=18808; tcp_port=18809
            gpu_file="$deploy_root/service/d3-fast-gpu.uuid"
            policy+=(--physics-hz 60 --camera-hz 20 --observation-on-demand --reuse-resident-cameras)
            LIJIA_CPUSET="${LIJIA_CPUSET:-0-15,32-47}"
            LIJIA_CPUSET_MEMS="${LIJIA_CPUSET_MEMS:-0}"
        fi
        if [[ "${LIJIA_WRIST_720P:-0}" == 1 ]]; then
            policy+=(--wrist-720p)
        fi
        if [[ "${LIJIA_RIGHT_WRIST_2X480:-0}" == 1 ]]; then
            policy+=(--right-wrist-2x480)
        fi
        if [[ "${LIJIA_RIGHT_WRIST_1080P:-0}" == 1 ]]; then
            policy+=(--right-wrist-1080p)
        fi
        if [[ "${LIJIA_ALL_CAMERAS_1080P:-0}" == 1 ]]; then
            policy+=(--all-cameras-1080p)
        fi
        if [[ "${LIJIA_ROBOT_LOCAL_TF:-0}" == 1 ]]; then
            policy+=(--robot-local-tf)
        fi
        if [[ -n "${LIJIA_OBSERVER_PORT:-}" ]]; then
            policy+=(--observer-port "$LIJIA_OBSERVER_PORT")
        fi
        domain="${LIJIA_DOMAIN:-$domain}"
        http_port="${LIJIA_HTTP_PORT:-$http_port}"
        tcp_port="${LIJIA_ROS_TCP_PORT:-$tcp_port}"
        run=(bash scripts/run_unified_sim.sh --gui --domain "$domain" --port "$http_port" --ros-tcp-port "$tcp_port" "${policy[@]}"
             --lan-address "${LIJIA_LAN_ADDRESS:-$(cat "$deploy_root/service/lan-address")}"
             --scene "$release/scene/lijia_factory_h012.usda" --layout "$release/scene/layout.json"
             "${archive[@]}")
        ;;
    *) echo "工位可选 3dgs、factory、factory-demand、d3-demand 或 d3-fast。" >&2; exit 2 ;;
esac
if docker container inspect "$service_name" >/dev/null 2>&1; then
    label=$(docker inspect -f '{{index .Config.Labels "routemanager.lijia.path"}}' "$service_name")
    work=$(docker inspect -f '{{.Config.WorkingDir}}' "$service_name")
    [[ "$label" == "$deploy_root" && "$work" == "$release" ]] || { echo "同名容器属于其他场景或部署。"; exit 1; }
    exec docker start "$service_name"
fi
gpu="${LIJIA_GPU_UUID:-$(cat "$gpu_file")}"
nvidia-smi -i "$gpu" --query-gpu=name,pci.bus_id --format=csv,noheader
test -x "$deploy_root/runtime/bin/python"
test -f "$release/scene/layout.json"
test -f /opt/ros/humble/setup.bash
mkdir -p "$kit_home" "$deploy_root/state"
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
cpu_affinity=()
if [[ -n "${LIJIA_CPUSET:-}" ]]; then
    cpu_affinity+=(--cpuset-cpus "$LIJIA_CPUSET")
fi
if [[ -n "${LIJIA_CPUSET_MEMS:-}" ]]; then
    cpu_affinity+=(--cpuset-mems "$LIJIA_CPUSET_MEMS")
fi
exec docker run -d --init --restart unless-stopped --name "$service_name" \
    --label "routemanager.lijia.path=$deploy_root" --stop-timeout 45 \
    --user "$(id -u):$(id -g)" --network host --ipc host "${cpu_affinity[@]}" \
    --gpus "device=$gpu" -e NVIDIA_DRIVER_CAPABILITIES=graphics,display,utility,compute \
    -e VK_ICD_FILENAMES=/usr/share/vulkan/icd.d/nvidia_icd.json \
    "${graphics_mounts[@]}" \
    -v "$deploy_root:$deploy_root" -v /opt/ros/humble:/opt/ros/humble:ro \
    -w "$release" -e "HOME=$kit_home" -e "ISAAC_PYTHON=$deploy_root/runtime/bin/python" \
    -e ROS_DOMAIN_ID=177 -e ROS_LOCALHOST_ONLY=1 -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    -e RMW_FASTRTPS_PUBLICATION_MODE=ASYNCHRONOUS \
    -e OPENBLAS_NUM_THREADS=1 -e OMP_NUM_THREADS=4 -e MKL_NUM_THREADS=1 \
    -e PYTHONUNBUFFERED=1 -e LANG=C.UTF-8 -e QT_X11_NO_MITSHM=1 \
    "$image" xvfb-run -a -s "-screen 0 1600x900x24 -nolisten tcp" \
    "${run[@]}"
