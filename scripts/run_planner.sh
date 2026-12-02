#!/usr/bin/env bash
# Run one planner on one map and keep the result in its own folder.
#
#   scripts/run_planner.sh <algorithm> <map> [options] [simulator options]
#
#   algorithm   pibt | lacam | cbs | ecbs
#   map         a map file (e.g. examples/scattered_map.txt), or "warehouse"
#               for the generated 32x20 warehouse
#
# Options for this script:
#   --name NAME  folder name under output/ (default: <map>_<algorithm>)
#   --view       open the visualizer when the run is done
#
# Anything else is passed to the simulator, e.g. --robots 16 --goals 12
# --seed 3 --battery 60 --no-swap --kill 3@120 --cbs-window 30 (see
# ./build/warehouse_mapf --help).
#
# Defaults it fills in:
#   - a goal file next to the map named like it (deadend_map.txt ->
#     deadend_goals.txt) is used, unless you pass --goals-file or --goals;
#   - without a goal file, --robots defaults to min(10, chargers on the map).
#
# Result, in output/<name>/:
#   map.txt, trajectory.csv   for visualization/visualize.py
#   log.txt                   everything the simulator printed (events + report)
#   command.txt               the exact command, to rerun it
#
# Examples:
#   scripts/run_planner.sh lacam examples/scattered_map.txt --robots 16 --goals 12 --seed 1
#   scripts/run_planner.sh pibt examples/deadend_map.txt --view
#   scripts/run_planner.sh pibt examples/deadend_map.txt --no-swap --name deadend_pibt_noswap
#   scripts/run_planner.sh cbs warehouse --robots 16 --battery 60

set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BIN="$ROOT/build/warehouse_mapf"

usage() {
    sed -n '2,33p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
    exit "${1:-1}"
}

[[ $# -ge 1 && ( "$1" == "-h" || "$1" == "--help" ) ]] && usage 0
[[ $# -lt 2 ]] && usage 1

ALGO="$1"
MAP="$2"
shift 2
case "$ALGO" in
    pibt | lacam | cbs | ecbs) ;;
    *) echo "error: algorithm must be pibt, lacam, cbs or ecbs (got '$ALGO')" >&2; exit 1 ;;
esac

# Split this script's options from the simulator's.
NAME=""
VIEW=0
SIM_ARGS=()
while [[ $# -gt 0 ]]; do
    case "$1" in
        --name) NAME="${2:?--name needs a value}"; shift 2 ;;
        --view) VIEW=1; shift ;;
        --map | --planner | --out)
            echo "error: give the map and algorithm as the first two arguments, not $1" >&2; exit 1 ;;
        *) SIM_ARGS+=("$1"); shift ;;
    esac
done
has_arg() { local a; for a in "${SIM_ARGS[@]+"${SIM_ARGS[@]}"}"; do [[ "$a" == "$1" ]] && return 0; done; return 1; }

# Map: a file, or the generated warehouse.
MAP_ARGS=()
AUTO_GOALS=0
if [[ "$MAP" == "warehouse" ]]; then
    MAP_STEM="warehouse"
    CHARGERS=16
else
    [[ -f "$MAP" ]] || { echo "error: map file not found: $MAP" >&2; exit 1; }
    MAP_ABS="$(cd "$(dirname "$MAP")" && pwd)/$(basename "$MAP")"
    MAP_ARGS=(--map "$MAP_ABS")
    MAP_STEM="$(basename "$MAP" .txt)"
    MAP_STEM="${MAP_STEM%_map}"
    CHARGERS=$(tr -cd 'C' < "$MAP_ABS" | wc -c | tr -d ' ')

    # A goal file named like the map, unless goals were given.
    GOALS_FILE="$(dirname "$MAP_ABS")/${MAP_STEM}_goals.txt"
    if [[ -f "$GOALS_FILE" ]] && ! has_arg --goals-file && ! has_arg --goals; then
        MAP_ARGS+=(--goals-file "$GOALS_FILE")
        AUTO_GOALS=1
        echo "using goal file $(basename "$GOALS_FILE") (pass --goals K to use random goals instead)"
    fi
fi
if ! has_arg --robots && ! has_arg --goals-file && [[ $AUTO_GOALS -eq 0 ]]; then
    ROBOTS=$(( CHARGERS < 10 ? CHARGERS : 10 ))
    SIM_ARGS+=(--robots "$ROBOTS")
fi

NAME="${NAME:-${MAP_STEM}_${ALGO}}"
OUT="$ROOT/output/$NAME"

# Build if the binary is missing or older than the sources.
if [[ ! -x "$BIN" ]] || [[ -n "$(find "$ROOT/src" "$ROOT/include" "$ROOT/CMakeLists.txt" -newer "$BIN" 2>/dev/null | head -1)" ]]; then
    echo "building ..."
    [[ -d "$ROOT/build" ]] || cmake -S "$ROOT" -B "$ROOT/build" > /dev/null
    cmake --build "$ROOT/build" > /dev/null
fi

CMD=("$BIN" "${MAP_ARGS[@]+"${MAP_ARGS[@]}"}" --planner "$ALGO" --out "$OUT" "${SIM_ARGS[@]+"${SIM_ARGS[@]}"}")
mkdir -p "$OUT"
printf '%q ' "${CMD[@]}" > "$OUT/command.txt"
echo >> "$OUT/command.txt"

if [[ -f "$OUT/trajectory.csv" ]]; then
    echo "replacing the previous run in output/$NAME/ (use --name to keep both)"
fi
echo "running $ALGO on $MAP -> output/$NAME/"
set +e
"${CMD[@]}" > "$OUT/log.txt" 2>&1
STATUS=$?
set -e
if [[ $STATUS -ne 0 && $STATUS -ne 2 ]]; then  # 2 = ran, but not every robot finished
    echo "error: the simulator failed (exit $STATUS); last lines of output/$NAME/log.txt:" >&2
    tail -5 "$OUT/log.txt" >&2
    exit $STATUS
fi

# Short summary from the report.
grep -E "^(mode|all robots finished|goals completed|robots died|survivors finished|makespan|goals reached|stall warnings|planning time)" "$OUT/log.txt" | sed 's/^/  /'
grep -E "^(LaCAM|CBS):" "$OUT/log.txt" | sed 's/^/  /' || true
echo
echo "files:  output/$NAME/{map.txt,trajectory.csv,log.txt,command.txt}"
VIS=(python3 "$ROOT/visualization/visualize.py" --map "$OUT/map.txt" --traj "$OUT/trajectory.csv" --title "$ALGO on $MAP_STEM")
echo "view:   python3 visualization/visualize.py --map output/$NAME/map.txt --traj output/$NAME/trajectory.csv"

if [[ $VIEW -eq 1 ]]; then
    "${VIS[@]}"
fi
