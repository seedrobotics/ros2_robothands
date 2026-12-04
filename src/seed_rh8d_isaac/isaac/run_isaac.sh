#!/usr/bin/env bash
# Run a script under Isaac Sim's python.sh so that it can be stopped.
#
#   run_isaac.sh <isaac_sim_dir> <script.py> [args...]
#
# python.sh starts python as a child instead of exec'ing it, and a bash
# waiting on a foreground child does not pass signals on - so when
# ros2 launch stops python.sh, the simulator itself never hears about it and
# is left running as an orphan. Here python.sh gets a process group of its
# own and every SIGINT / SIGTERM / SIGHUP is forwarded to that whole group
# (as SIGTERM: a SIGINT ignored on entry can't be trapped, and the simulator
# handles both alike). The simulator also watches RH8D_LAUNCHER_PID - our
# parent, i.e. ros2 launch - and shuts down when it is gone, however it went.
set -u
isaac_dir=$1
shift
if [ ! -x "$isaac_dir/python.sh" ]; then
    echo "run_isaac.sh: no python.sh in '$isaac_dir' - set isaac_sim_dir / ISAAC_SIM_DIR" >&2
    exit 2
fi

export RH8D_LAUNCHER_PID=$PPID
setsid "$isaac_dir/python.sh" "$@" &
child=$!

stopping=0
forward() { stopping=1; kill -TERM -- "-$child" 2>/dev/null; }
trap forward INT TERM HUP

status=0
while kill -0 "$child" 2>/dev/null; do
    wait "$child"     # returns early when a trapped signal arrives
    status=$?
done
# asked to stop: a clean shutdown, whatever the signal did to python.sh
[ "$stopping" = 1 ] && exit 0
exit "$status"
