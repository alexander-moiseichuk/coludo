#!/usr/bin/env bash
#
# Run the Control Center hub (src/control/main.py) in the foreground, its whole console kept in a log file.
#
# The hub prints every exchange with every board: the handshakes, each command and its reply, the clock sets, the
# heartbeats, a link lost, a board offline. Until now that console was the only record of a launch day's prestart and
# start, and it scrolled away. This runs the same hub and shows the same console, and appends every line of it to one
# log file per run, so a flight's prestart and start can be read back afterwards beside the boards' own sessions.
#
# Usage: tools/control_center.sh [main.py's options ...]
#   tools/control_center.sh                       # the field: the host GPS on the first /dev/ttyUSB* (main.py's auto)
#   tools/control_center.sh --gps-device off      # the bench: no host GPS
#
# The log is $CC_LOG_DIR/cc_<YYYYMMDD_HHMMSS>.log (default ~/coludo_cc_logs, on the host's own disk, so it works
# where ~/src's NFS does not reach), with latest.log pointing at it. It opens with a header: the host, the start time,
# the repository's commit and the hub's options. Ctrl-C stops the hub; the log keeps every line up to its last. The
# exit code is the hub's. A hub already running holds the ports, and this one then fails to bind: stop the other one.
set -uo pipefail

here="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"
repo="$(cd "$here/.." && pwd)"
case " $* " in
    *' --port'*|*' --operator-port'*|*' --web-port'*) ;;  # its own ports: the bind below is the check
    *)
        if ss -ltn 2>/dev/null | grep -qE ':(1234|1235|8080)\b'; then
            echo "control_center: a hub (or something else) already listens on 1234, 1235 or 8080; stop it first" \
                 "(ss -ltnp | grep -E ':(1234|1235|8080)\b')" >&2
            exit 1
        fi;;
esac
log_dir="${CC_LOG_DIR:-$HOME/coludo_cc_logs}"
mkdir -p "$log_dir" || { echo "control_center: cannot create $log_dir" >&2; exit 2; }
log="$log_dir/cc_$(date +%Y%m%d_%H%M%S).log"

{
    echo "# coludo control center: $(date '+%Y-%m-%d %H:%M:%S %Z') on $(uname -n)"
    echo "# repository: $(git -C "$repo" describe --always --dirty --abbrev=12 2>/dev/null || echo unknown)"
    echo "# hub: python3 -u src/control/main.py $*"
} > "$log"
ln -sfn "$(basename "$log")" "$log_dir/latest.log"
echo "control_center: logging to $log"

cd "$repo/src/control" || exit 2
# tee -i ignores the Ctrl-C meant for the hub, so the hub's last lines still reach the log
python3 -u main.py "$@" 2>&1 | tee -i -a "$log"
status=$?
echo "# hub exited with code $status at $(date '+%Y-%m-%d %H:%M:%S %Z')" >> "$log"
if [ "$status" -ne 0 ] && [ "$status" -ne 130 ]; then
    echo "control_center: the hub exited with code $status; is another hub holding its ports?" \
         "(ss -ltnp | grep -E ':(1234|1235|8080)\b')" >&2
fi
exit "$status"
