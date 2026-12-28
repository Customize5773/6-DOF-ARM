#!/usr/bin/env bash
# Jalankan perintah di ROS 2 Jazzy lewat Docker. ROS di host (Humble) tidak disentuh.
#   docker/moveo.sh build | test | display [arg launch] | <perintah apa pun>
set -euo pipefail
ws="$(cd "$(dirname "${BASH_SOURCE[0]}")/../moveo_ros2_ws" && pwd)"
docker image inspect moveo-jazzy >/dev/null 2>&1 || docker build -t moveo-jazzy "$ws/../docker"

# Hasil build Jazzy dipisah dari build/ dan install/ milik host
bases=(--build-base .jazzy/build --install-base .jazzy/install)
case "${1:-shell}" in
    build) shift; set -- colcon --log-base .jazzy/log build --symlink-install "${bases[@]}" "$@" ;;
    test) set -- bash -c "colcon --log-base .jazzy/log test ${bases[*]} && colcon test-result --test-result-base .jazzy/build --verbose" ;;
    display) shift; set -- ros2 launch moveo_description display.launch.py "$@" ;;
    shell) set -- bash ;;
esac

opts=(--rm --init --user "$(id -u):$(id -g)" -e HOME=/tmp -v "$ws:$ws" -w "$ws")
[[ -t 0 && -t 1 ]] && opts+=(-it)
if [[ -n "${DISPLAY:-}" ]]; then
    opts+=(-e DISPLAY -e QT_X11_NO_MITSHM=1 -v /tmp/.X11-unix:/tmp/.X11-unix)
    xauth="${XAUTHORITY:-$HOME/.Xauthority}"
    # hostname disamakan karena cookie X11 terikat pada nama host
    [[ -f "$xauth" ]] && opts+=(--hostname "$(hostname)" -e XAUTHORITY=/tmp/.xauth -v "$xauth:/tmp/.xauth:ro")
fi
if [[ -d /dev/dri ]]; then
    opts+=(--device /dev/dri)
    for g in $(stat -c %g /dev/dri/* | sort -u); do opts+=(--group-add "$g"); done
fi
exec docker run "${opts[@]}" moveo-jazzy bash -c '
    source /opt/ros/jazzy/setup.bash
    [[ -f .jazzy/install/local_setup.bash ]] && source .jazzy/install/local_setup.bash
    exec "$@"' _ "$@"
