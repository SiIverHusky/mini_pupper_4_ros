#!/bin/bash
# Start an X11 desktop exposed through x11vnc and noVNC.
set -euo pipefail

# Avoid the host's usual :0 X server when host networking shares abstract sockets.
DISPLAY=${DISPLAY:-:99}
VNC_PORT=${VNC_PORT:-5900}
NOVNC_PORT=${NOVNC_PORT:-6080}
NOVNC_BIND=${NOVNC_BIND:-127.0.0.1}
VNC_RESOLUTION=${VNC_RESOLUTION:-1600x900x24}
STATE_DIR=${XDG_RUNTIME_DIR:-/tmp}/mp4-novnc
LOG_DIR=${HOME}/.ros/log

mkdir -p "${STATE_DIR}" "${LOG_DIR}"

process_matches() {
    local name=$1
    local pid=$2
    local command_line

    [[ -r "/proc/${pid}/cmdline" ]] || return 1
    command_line=$(tr '\0' ' ' < "/proc/${pid}/cmdline") || return 1
    case "${name}" in
        Xvfb)
            [[ "${command_line}" == *"Xvfb ${DISPLAY} "* ]]
            ;;
        openbox)
            [[ "${command_line}" == *"openbox --sm-disable"* ]] &&
                grep -qz -- "^DISPLAY=${DISPLAY}$" "/proc/${pid}/environ"
            ;;
        x11vnc)
            [[ "${command_line}" == *"x11vnc -display ${DISPLAY} "* &&
               "${command_line}" == *"-rfbport ${VNC_PORT} "* ]]
            ;;
        websockify)
            [[ "${command_line}" == *"websockify"* &&
               "${command_line}" == *"${NOVNC_BIND}:${NOVNC_PORT} localhost:${VNC_PORT}"* ]]
            ;;
        *)
            return 1
            ;;
    esac
}

start_process() {
    local name=$1
    shift
    local pid_file="${STATE_DIR}/${name}.pid"
    local old_pid=""

    if [[ -f "${pid_file}" ]]; then
        old_pid=$(cat "${pid_file}")
        if [[ "${old_pid}" =~ ^[0-9]+$ ]] && kill -0 "${old_pid}" 2>/dev/null && \
            process_matches "${name}" "${old_pid}"; then
            echo "${name} is already running (PID ${old_pid})."
            return 0
        fi
        rm -f "${pid_file}"
    fi

    # Create a separate session: Dev Containers may SIGHUP the post-start
    # process group when its shell exits, and x11vnc exits on that signal.
    nohup setsid "$@" > "${LOG_DIR}/${name}.log" 2>&1 < /dev/null &
    local pid=$!
    echo "${pid}" > "${pid_file}"
    sleep 0.2
    if ! kill -0 "${pid}" 2>/dev/null || ! process_matches "${name}" "${pid}"; then
        echo "${name} failed to start; see ${LOG_DIR}/${name}.log." >&2
        return 1
    fi
    echo "Started ${name} (PID ${pid})."
}

# Xvfb owns the display; all later processes connect to it.
if ! xdpyinfo -display "${DISPLAY}" >/dev/null 2>&1; then
    display_number=${DISPLAY%%.*}
    display_number=${display_number#*:}
    lock_file="/tmp/.X${display_number}-lock"
    socket_file="/tmp/.X11-unix/X${display_number}"

    if [[ -f "${lock_file}" ]]; then
        lock_pid=$(tr -d '[:space:]' < "${lock_file}")
        if [[ "${lock_pid}" =~ ^[0-9]+$ ]] && kill -0 "${lock_pid}" 2>/dev/null; then
            echo "${DISPLAY} is locked by live PID ${lock_pid}; refusing to remove its files." >&2
            exit 1
        fi
        rm -f "${lock_file}" "${socket_file}"
    elif [[ -e "${socket_file}" ]]; then
        echo "${DISPLAY} has an inaccessible or stale socket without a lock; refusing cleanup." >&2
        exit 1
    fi

    start_process Xvfb Xvfb "${DISPLAY}" \
        -screen 0 "${VNC_RESOLUTION}" \
        -nolisten tcp +extension GLX +render -noreset
fi

for _ in {1..50}; do
    if xdpyinfo -display "${DISPLAY}" >/dev/null 2>&1; then
        break
    fi
    sleep 0.1
done
if ! xdpyinfo -display "${DISPLAY}" >/dev/null 2>&1; then
    echo "Xvfb failed to initialize ${DISPLAY}; see ${LOG_DIR}/Xvfb.log." >&2
    exit 1
fi

start_process openbox openbox --sm-disable
start_process x11vnc x11vnc \
    -display "${DISPLAY}" -forever -shared -nopw -localhost \
    -rfbport "${VNC_PORT}" -repeat
start_process websockify websockify --web=/usr/share/novnc \
    "${NOVNC_BIND}:${NOVNC_PORT}" "localhost:${VNC_PORT}"

if ! python3 - "${VNC_PORT}" <<'PY'
import socket
import sys
import time

port = int(sys.argv[1])
for _ in range(50):
    try:
        with socket.create_connection(("127.0.0.1", port), timeout=0.25) as client:
            if client.recv(12).startswith(b"RFB "):
                sys.exit(0)
    except OSError:
        pass
    time.sleep(0.1)
sys.exit(1)
PY
then
    echo "x11vnc is not accepting VNC connections; see ${LOG_DIR}/x11vnc.log." >&2
    exit 1
fi

novnc_health_host=${NOVNC_BIND}
if [[ "${novnc_health_host}" == "0.0.0.0" ]]; then
    novnc_health_host=127.0.0.1
fi
novnc_ready=false
for _ in {1..50}; do
    if curl --noproxy '*' -fsS "http://${novnc_health_host}:${NOVNC_PORT}/vnc.html" \
        > /dev/null 2>&1; then
        novnc_ready=true
        break
    fi
    sleep 0.1
done
if [[ "${novnc_ready}" != true ]]; then
    echo "noVNC is not serving HTTP; see ${LOG_DIR}/websockify.log." >&2
    exit 1
fi

echo "noVNC: http://localhost:${NOVNC_PORT}/vnc.html?autoconnect=true&resize=scale"
echo "noVNC bind: ${NOVNC_BIND}; display: ${DISPLAY} (${VNC_RESOLUTION})"
echo "Logs: ${LOG_DIR}"
