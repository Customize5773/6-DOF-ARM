#!/usr/bin/env bash
# Jalankan perintah di ROS 2 Jazzy lewat Docker. ROS di host (Humble) tidak disentuh.
#   docker/moveo.sh analisis      # analisis MATLAB lewat Octave, grafik ke docs/img/matlab
#   docker/moveo.sh build | test | display [arg launch] | sim [arg launch] | moveit [arg launch] | <perintah apa pun>
set -euo pipefail
ws="$(cd "$(dirname "${BASH_SOURCE[0]}")/../moveo_ros2_ws" && pwd)"
if [[ "${1:-}" == analisis ]]; then
    root="$(dirname "$ws")"
    docker build -q -t moveo-octave "$root/matlab" >/dev/null
    exec docker run --rm --user "$(id -u):$(id -g)" -e HOME=/tmp -v "$root:$root" -w "$root/matlab" moveo-octave \
        octave-cli --no-gui --eval "warning('off', 'Octave:gnuplot-graphics'); graphics_toolkit gnuplot; analisis_moveo();"
fi

# Tag mengikuti isi Dockerfile, sehingga image dibangun ulang hanya bila Dockerfile berubah
image="moveo-jazzy:$(sha1sum "$ws/../docker/Dockerfile" | cut -c1-12)"
docker image inspect "$image" >/dev/null 2>&1 || docker build -t "$image" "$ws/../docker"

# Hasil build Jazzy dipisah dari build/ dan install/ milik host
bases=(--build-base .jazzy/build --install-base .jazzy/install)
name=()
case "${1:-shell}" in
    build) shift; set -- colcon --log-base .jazzy/log build --symlink-install "${bases[@]}" "$@" ;;
    test) set -- bash -c "colcon --log-base .jazzy/log test ${bases[*]} --ctest-args -j 2 && colcon test-result --test-result-base .jazzy/build --verbose" ;;
    display) shift; set -- ros2 launch moveo_description display.launch.py "$@" ;;
    sim) shift; name=(--name moveo-sim); set -- ros2 launch moveo_gazebo sim.launch.py "$@" ;;
    moveit) shift; name=(--name moveo-sim); set -- ros2 launch moveo_moveit_config moveit.launch.py "$@" ;;
    shell) set -- bash ;;
esac

# ROS dan Gazebo dibatasi di dalam kontainer, agar tidak bercampur dengan node ROS di host atau kontainer lain
opts=(--rm --init --user "$(id -u):$(id -g)" -e HOME=/tmp -v "$ws:$ws" -w "$ws"
      -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST -e GZ_IP=127.0.0.1)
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
exec docker run "${opts[@]}" "${name[@]}" "$image" bash -c '
    source /opt/ros/jazzy/setup.bash
    [[ -f .jazzy/install/local_setup.bash ]] && source .jazzy/install/local_setup.bash
    exec "$@"' _ "$@"
