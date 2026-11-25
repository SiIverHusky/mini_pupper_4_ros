#!/bin/bash
# Configure explicit robot discovery for Docker Desktop, where LAN multicast is unreliable.
set -euo pipefail

if [[ -z "${MP4_ROBOT_IP:-}" || -z "${MP4_HOST_IP:-}" ]]; then
    if [[ "${MP4_DDS_REQUIRED:-0}" == "1" ]]; then
        echo "Error: set MP4_ROBOT_IP and MP4_HOST_IP on the host before opening the Docker Desktop Robot LAN profile." >&2
        exit 1
    fi
    echo "Using the ROS 2 middleware's default discovery configuration."
    exit 0
fi

if [[ "${RMW_IMPLEMENTATION:-}" != "rmw_cyclonedds_cpp" ]]; then
    echo "Error: MP4_ROBOT_IP requires RMW_IMPLEMENTATION=rmw_cyclonedds_cpp." >&2
    exit 1
fi

python3 - "${MP4_ROBOT_IP}" "${MP4_HOST_IP}" <<'PY'
import ipaddress
import sys

for variable, value in zip(("MP4_ROBOT_IP", "MP4_HOST_IP"), sys.argv[1:]):
    try:
        address = ipaddress.ip_address(value)
    except ValueError:
        raise SystemExit(f"{variable} must be a numeric IPv4 address, not a hostname.")
    if address.version != 4:
        raise SystemExit(f"{variable} must be an IPv4 address for the Docker Desktop profile.")
PY

CONFIG_PATH=${CYCLONEDDS_URI:-${HOME}/.ros/mp4-cyclonedds.xml}
CONFIG_PATH=${CONFIG_PATH#file://}
mkdir -p "$(dirname "${CONFIG_PATH}")"
cat > "${CONFIG_PATH}" <<EOF
<CycloneDDS xmlns="https://cdds.io/config">
  <Domain Id="any">
    <General>
      <AllowMulticast>false</AllowMulticast>
      <ExternalNetworkAddress>${MP4_HOST_IP}</ExternalNetworkAddress>
    </General>
    <Discovery>
      <Peers>
        <Peer Address="127.0.0.1"/>
        <Peer Address="${MP4_ROBOT_IP}"/>
      </Peers>
    </Discovery>
  </Domain>
</CycloneDDS>
EOF

echo "Configured CycloneDDS unicast discovery with Mini Pupper at ${MP4_ROBOT_IP}."
echo "Advertising workstation LAN address ${MP4_HOST_IP} for return traffic."
echo "Configuration: ${CONFIG_PATH}"
