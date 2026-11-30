#!/usr/bin/env bash
set -euo pipefail

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
IMAGE="quadrotor-noetic"

if ! command -v docker >/dev/null 2>&1; then
    echo "Docker não encontrado. Instale uma vez com:"
    echo "    sudo apt update && sudo apt install -y docker.io"
    echo "    sudo usermod -aG docker \$USER && newgrp docker"
    exit 1
fi

if ! docker info >/dev/null 2>&1; then
    echo "Sem permissão para acessar o Docker neste terminal."
    echo "Execute antes (neste terminal) ou reinicie a sessão:"
    echo "    newgrp docker"
    exit 1
fi

if [[ "${1:-}" == "--build" ]]; then
    shift
    docker build -t "$IMAGE" "$DIR"
elif ! docker image inspect "$IMAGE" >/dev/null 2>&1; then
    echo "Construindo imagem $IMAGE pela primeira vez..."
    docker build -t "$IMAGE" "$DIR"
fi

# Libera janela gráfica (X11) do container se DISPLAY estiver ativo
X11_ARGS=()
if [[ -n "${DISPLAY:-}" ]]; then
    command -v xhost >/dev/null 2>&1 && xhost +local:docker >/dev/null 2>&1 || true
    X11_ARGS=(-e "DISPLAY=$DISPLAY" -v /tmp/.X11-unix:/tmp/.X11-unix)
fi

# Passa /dev/input montado dinamicamente (permite plugar o joystick depois de abrir o container)
DEV_ARGS=()
[[ -d /dev/input ]] && DEV_ARGS+=(-v /dev/input:/dev/input --device-cgroup-rule='c 13:* rmw')

# Rede ROS: mestre em 192.168.0.100 e IP local na mesma sub-rede (enp68s0)
ROS_MASTER_URI="${ROS_MASTER_URI:-http://192.168.0.100:11311}"
ROS_IP="${ROS_IP:-$(ip -4 -o addr show | awk '/192\.168\.0\./ {sub(/\/.*/, "", $4); print $4; exit}')}"

ROS_ARGS=(-e "ROS_MASTER_URI=$ROS_MASTER_URI")
[[ -n "${ROS_IP:-}" ]] && ROS_ARGS+=(-e "ROS_IP=$ROS_IP")

TTY_ARGS=(-i)
[[ -t 0 && -t 1 ]] && TTY_ARGS+=(-t)

if [[ $# -eq 0 ]]; then
    exec docker run --rm "${TTY_ARGS[@]}" --network=host \
        "${X11_ARGS[@]}" "${DEV_ARGS[@]}" "${ROS_ARGS[@]}" \
        -v "$DIR:/workspace" "$IMAGE" bash
else
    exec docker run --rm "${TTY_ARGS[@]}" --network=host \
        "${X11_ARGS[@]}" "${DEV_ARGS[@]}" "${ROS_ARGS[@]}" \
        -v "$DIR:/workspace" "$IMAGE" "$@"
fi
