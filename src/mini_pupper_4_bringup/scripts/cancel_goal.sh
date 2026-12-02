#!/bin/bash
# SPDX-License-Identifier: Apache-2.0
# Cancel the goal the running start_robot.sh is waiting on, and nothing else: the robot stops where it is, stays armed,
# and the start asks for the next goal. Run on the Pi in another terminal:  bash cancel_goal.sh
MP4_RUNS=${MP4_RUNS:-~/mp4_runs}
F=$(ls -t "$MP4_RUNS"/*/goal.pid 2>/dev/null | head -1)
[ -n "$F" ] || { echo "no goal under way"; exit 1; }
touch "$(dirname "$F")/goal.cancelled"; kill -INT "$(cat "$F")" && echo "cancel sent (goal of $(basename "$(dirname "$F")"))"
