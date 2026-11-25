#!/bin/bash
set -euo pipefail

USERNAME=${USERNAME:-ros_user}
cd "/home/${USERNAME}"

if [[ $# -eq 0 ]]; then
    set -- /bin/bash
fi

exec gosu "${USERNAME}" "$@"
