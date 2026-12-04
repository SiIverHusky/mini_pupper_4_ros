#!/bin/bash
# Start independent Gazebo and RViz2 X11 desktops exposed through noVNC.
set -euo pipefail

# Avoid the host's usual :0 X server when host networking shares abstract sockets.
GAZEBO_DISPLAY=${DISPLAY:-:99}
RVIZ_DISPLAY=${RVIZ_DISPLAY:-:100}
VNC_PORT=${VNC_PORT:-5900}
RVIZ_VNC_PORT=${RVIZ_VNC_PORT:-5901}
NOVNC_PORT=${NOVNC_PORT:-6080}
RVIZ_NOVNC_PORT=${RVIZ_NOVNC_PORT:-6082}
NOVNC_BIND=${NOVNC_BIND:-127.0.0.1}
VNC_RESOLUTION=${VNC_RESOLUTION:-1600x900x24}
STATE_DIR=${XDG_RUNTIME_DIR:-/tmp}/mp4-novnc
LOG_DIR=${HOME}/.ros/log

mkdir -p "${STATE_DIR}" "${LOG_DIR}"

if [[ "${GAZEBO_DISPLAY}" == "${RVIZ_DISPLAY}" ||
      "${VNC_PORT}" == "${RVIZ_VNC_PORT}" ||
      "${NOVNC_PORT}" == "${RVIZ_NOVNC_PORT}" ]]; then
    echo "Gazebo and RViz2 require distinct displays, VNC ports, and noVNC ports." >&2
    exit 1
fi

process_matches() {
    local name=$1
    local pid=$2
    local command_line

    [[ -r "/proc/${pid}/cmdline" ]] || return 1
    command_line=$(tr '\0' ' ' < "/proc/${pid}/cmdline") || return 1
    case "${name}" in
        Xvfb)
            [[ "${command_line}" == *"Xvfb ${display} "* ]]
            ;;
        openbox)
            [[ "${command_line}" == *"openbox --sm-disable"* ]] &&
                grep -qz -- "^DISPLAY=${display}$" "/proc/${pid}/environ"
            ;;
        x11vnc)
            [[ "${command_line}" == *"x11vnc -display ${display} "* &&
               "${command_line}" == *"-rfbport ${vnc_port} "* ]]
            ;;
        websockify)
            [[ "${command_line}" == *"websockify"* &&
               "${command_line}" == *"${NOVNC_BIND}:${novnc_port} localhost:${vnc_port}"* ]]
            ;;
        *)
            return 1
            ;;
    esac
}

start_process() {
    local name=$1
    shift
    local pid_file="${STATE_DIR}/${prefix}${name}.pid"
    local old_pid=""

    if [[ -f "${pid_file}" ]]; then
        old_pid=$(cat "${pid_file}")
        if [[ "${old_pid}" =~ ^[0-9]+$ ]] && kill -0 "${old_pid}" 2>/dev/null && \
            process_matches "${name}" "${old_pid}"; then
            echo "${prefix}${name} is already running (PID ${old_pid})."
            return 0
        fi
        rm -f "${pid_file}"
    fi

    # Dev Containers may SIGHUP the post-start process group when its shell exits.
    # Separate sessions keep x11vnc and the other desktop services alive.
    nohup setsid "$@" > "${LOG_DIR}/${prefix}${name}.log" 2>&1 < /dev/null &
    local pid=$!
    echo "${pid}" > "${pid_file}"
    sleep 0.2
    if ! kill -0 "${pid}" 2>/dev/null || ! process_matches "${name}" "${pid}"; then
        echo "${prefix}${name} failed to start; see ${LOG_DIR}/${prefix}${name}.log." >&2
        return 1
    fi
    echo "Started ${prefix}${name} (PID ${pid})."
}

start_desktop() {
    local label=$1
    local display=$2
    local vnc_port=$3
    local novnc_port=$4
    local prefix="${label}-"
    local lock_file socket_file lock_pid display_number novnc_health_host
    local novnc_ready=false

    # Preserve the original PID/log names for the primary Gazebo desktop.
    if [[ "${label}" == "gazebo" ]]; then
        prefix=""
    fi

    if ! xdpyinfo -display "${display}" >/dev/null 2>&1; then
        display_number=${display%%.*}
        display_number=${display_number#*:}
        lock_file="/tmp/.X${display_number}-lock"
        socket_file="/tmp/.X11-unix/X${display_number}"

        if [[ -f "${lock_file}" ]]; then
            lock_pid=$(tr -d '[:space:]' < "${lock_file}")
            # after a container restart the lock's PID may belong to another process: only a live Xvfb counts
            if [[ "${lock_pid}" =~ ^[0-9]+$ ]] && kill -0 "${lock_pid}" 2>/dev/null &&
               [[ "$(cat "/proc/${lock_pid}/comm" 2>/dev/null)" == Xvfb ]]; then
                echo "${display} is locked by live PID ${lock_pid}; refusing to remove its files." >&2
                return 1
            fi
            rm -f "${lock_file}" "${socket_file}"
        elif [[ -e "${socket_file}" ]]; then
            echo "${display} has an inaccessible or stale socket without a lock; refusing cleanup." >&2
            return 1
        fi

        start_process Xvfb Xvfb "${display}" \
            -screen 0 "${VNC_RESOLUTION}" \
            -nolisten tcp +extension GLX +render -noreset
    fi

    for _ in {1..50}; do
        if xdpyinfo -display "${display}" >/dev/null 2>&1; then
            break
        fi
        sleep 0.1
    done
    if ! xdpyinfo -display "${display}" >/dev/null 2>&1; then
        echo "Xvfb failed to initialize ${display}; see ${LOG_DIR}/${prefix}Xvfb.log." >&2
        return 1
    fi

    start_process openbox env "DISPLAY=${display}" openbox --sm-disable
    start_process x11vnc x11vnc \
        -display "${display}" -forever -shared -nopw -localhost \
        -rfbport "${vnc_port}" -repeat
    start_process websockify websockify --web=/usr/share/novnc \
        "${NOVNC_BIND}:${novnc_port}" "localhost:${vnc_port}"

    if ! python3 - "${vnc_port}" <<'PY'
import socket
import sys
import time

port = int(sys.argv[1])
for _ in range(50):
    try:
        # 2 s: x11vnc first waits to see whether the client speaks web sockets, slowly on a slow machine
        with socket.create_connection(("127.0.0.1", port), timeout=2.0) as client:
            if client.recv(12).startswith(b"RFB "):
                sys.exit(0)
    except OSError:
        pass
    time.sleep(0.1)
sys.exit(1)
PY
    then
        echo "x11vnc is not accepting VNC on ${vnc_port}; see ${LOG_DIR}/${prefix}x11vnc.log." >&2
        return 1
    fi

    novnc_health_host=${NOVNC_BIND}
    if [[ "${novnc_health_host}" == "0.0.0.0" ]]; then
        novnc_health_host=127.0.0.1
    fi
    for _ in {1..50}; do
        if curl --noproxy '*' -fsS "http://${novnc_health_host}:${novnc_port}/vnc.html" \
            > /dev/null 2>&1; then
            novnc_ready=true
            break
        fi
        sleep 0.1
    done
    if [[ "${novnc_ready}" != true ]]; then
        echo "noVNC is not serving HTTP on ${novnc_port}; see ${LOG_DIR}/${prefix}websockify.log." >&2
        return 1
    fi

    echo "${label} noVNC: http://localhost:${novnc_port}/vnc.html?autoconnect=true&resize=scale"
    echo "${label} display: ${display}; VNC port: ${vnc_port} (${VNC_RESOLUTION})"
}

start_desktop gazebo "${GAZEBO_DISPLAY}" "${VNC_PORT}" "${NOVNC_PORT}"
start_desktop rviz "${RVIZ_DISPLAY}" "${RVIZ_VNC_PORT}" "${RVIZ_NOVNC_PORT}"
echo "Logs: ${LOG_DIR}"
