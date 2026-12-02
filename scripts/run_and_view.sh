#!/usr/bin/env bash
# Run a planner on a map, then show the result in the visualizer.
#
#   scripts/run_and_view.sh <algorithm> <map> [run options] [-- visualizer options]
#
#   algorithm   pibt | lacam | cbs | ecbs
#   map         a map file (e.g. examples/deadend_map.txt), or "warehouse"
#
# Run options (before --) go to scripts/run_planner.sh: --name NAME and any
# simulator option (--robots 16 --goals 12 --seed 3 --battery 60 --no-swap ...).
#
# Visualizer options (after --) go to scripts/visualize.sh: --fps 2,
# --start 30 --end 60, --robots 7 9 (which robots to show), --paused, or
# --video / --gif / --png T / --paths to save a file instead of opening a window.
#
# The window opens only if the run itself worked; a run where not every robot
# finished (or one died) is still shown.
#
# Examples:
#   scripts/run_and_view.sh lacam examples/deadend_map.txt
#   scripts/run_and_view.sh pibt examples/deadend_map.txt --no-swap -- --fps 6
#   scripts/run_and_view.sh lacam examples/scattered_map.txt --robots 16 --goals 12 -- --robots 7 9 --start 30 --end 60
#   scripts/run_and_view.sh cbs warehouse --robots 16 --name cbs_test -- --video

set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if [[ $# -ge 1 && ( "$1" == "-h" || "$1" == "--help" ) ]]; then
    sed -n '2,25p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
    exit 0
fi
if [[ $# -lt 2 ]]; then
    echo "usage: scripts/run_and_view.sh <pibt|lacam|cbs|ecbs> <map file | warehouse> [run options] [-- visualizer options]" >&2
    exit 1
fi

ALGO="$1"
MAP="$2"
shift 2

# Split at "--".
RUN_ARGS=()
VIS_ARGS=()
seen_sep=0
for a in "$@"; do
    if [[ $seen_sep -eq 0 && "$a" == "--" ]]; then seen_sep=1; continue; fi
    if [[ $seen_sep -eq 0 ]]; then RUN_ARGS+=("$a"); else VIS_ARGS+=("$a"); fi
done

# The run's folder name: --name if given, else what run_planner.sh uses (<map>_<algorithm>).
NAME=""
for ((i = 0; i < ${#RUN_ARGS[@]}; i++)); do
    if [[ "${RUN_ARGS[$i]}" == "--name" ]]; then NAME="${RUN_ARGS[$((i + 1))]:-}"; fi
done
if [[ -z "$NAME" ]]; then
    if [[ "$MAP" == "warehouse" ]]; then stem="warehouse"; else stem="$(basename "$MAP" .txt)"; stem="${stem%_map}"; fi
    NAME="${stem}_${ALGO}"
    RUN_ARGS+=(--name "$NAME")
fi

# 1. Run the planner (stops here if it fails).
"$HERE/run_planner.sh" "$ALGO" "$MAP" "${RUN_ARGS[@]+"${RUN_ARGS[@]}"}"
echo

# 2. Show it.
"$HERE/visualize.sh" "$NAME" "${VIS_ARGS[@]+"${VIS_ARGS[@]}"}"
