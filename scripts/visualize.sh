#!/usr/bin/env bash
# Visualize a run made by scripts/run_planner.sh (or by the simulator).
#
#   scripts/visualize.sh [RUN] [options] [visualizer options]
#
#   RUN   a folder name under output/ (e.g. deadend_pibt), a folder path, or
#         nothing for the most recent run
#
# Options for this script:
#   --list       list the runs in output/ and exit
#   --video      save a video to RUN/run.mp4 instead of opening a window
#   --gif        save RUN/run.gif instead (no ffmpeg needed)
#   --png T      save step T as a picture, RUN/t<T>.png
#   --paths      save every robot's whole path as a picture, RUN/paths.png
#
# Anything else goes to visualization/visualize.py, e.g.
#   --start 30 --end 60   only part of the run
#   --robots 7 9          only some robots
#   --fps 2               steps per second (default 3)
#   --paused              start paused (space = play, arrows = step, up/down = speed)
#   --title "..."         subtitle (default: the run's name)
#
# Examples:
#   scripts/visualize.sh                                  # the latest run, in a window
#   scripts/visualize.sh deadend_lacam --fps 2
#   scripts/visualize.sh scattered_lacam --robots 7 9 --start 30 --end 60
#   scripts/visualize.sh deadend_pibt --video
#   scripts/visualize.sh scattered_lacam --png 40
#   scripts/visualize.sh --list

set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUTPUT="$ROOT/output"
VIS="$ROOT/visualization/visualize.py"

usage() {
    sed -n '2,31p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
    exit "${1:-1}"
}

# Every folder with a trajectory, newest first ("." = output/ itself).
list_runs() {
    local d
    for d in "$OUTPUT" "$OUTPUT"/*/; do
        d="${d%/}"
        [[ -f "$d/trajectory.csv" && -f "$d/map.txt" ]] || continue
        printf '%s\t%s\n' "$(stat -f %m "$d/trajectory.csv" 2>/dev/null || stat -c %Y "$d/trajectory.csv")" "$d"
    done | sort -rn | cut -f2-
}

describe_run() {  # name, steps, planner (from log.txt when there is one)
    local d="$1" name steps planner=""
    name="$([[ "$d" == "$OUTPUT" ]] && echo "(output/ itself)" || basename "$d")"
    steps=$(tail -1 "$d/trajectory.csv" | cut -d, -f1)
    local log
    for log in "$d/log.txt" "$d/run_log.txt"; do
        [[ -f "$log" ]] || continue
        planner=$(grep -m1 -oE "=== RESULT \([A-Za-z]+\)" "$log" | sed -E 's/.*\((.*)\)/\1/' || true)
        break
    done
    printf '  %-28s %5s steps  %s\n' "$name" "$steps" "$planner"
}

RUN=""
MODE="window"
PNG_STEP=""
VIS_ARGS=()
while [[ $# -gt 0 ]]; do
    case "$1" in
        -h | --help) usage 0 ;;
        --list)
            echo "runs in output/, newest first:"
            while IFS= read -r d; do describe_run "$d"; done < <(list_runs)
            exit 0 ;;
        --video) MODE="video"; shift ;;
        --gif) MODE="gif"; shift ;;
        --png) MODE="png"; PNG_STEP="${2:?--png needs a step number}"; shift 2 ;;
        --paths) MODE="paths"; shift ;;
        --map | --traj | --save | --still | --static)
            echo "error: $1 is set by this script; use the visualizer directly for it" >&2; exit 1 ;;
        -*) VIS_ARGS+=("$1"); shift ;;
        *)
            if [[ -z "$RUN" && ${#VIS_ARGS[@]} -eq 0 ]]; then RUN="$1"; else VIS_ARGS+=("$1"); fi
            shift ;;
    esac
done

# Which run.
if [[ -z "$RUN" ]]; then
    DIR="$(list_runs | head -1)"
    [[ -n "$DIR" ]] || { echo "error: no runs in output/ yet; make one with scripts/run_planner.sh" >&2; exit 1; }
elif [[ -d "$OUTPUT/$RUN" ]]; then
    DIR="$OUTPUT/$RUN"
elif [[ -d "$RUN" ]]; then
    DIR="$(cd "$RUN" && pwd)"
else
    echo "error: no run called '$RUN'. Runs in output/:" >&2
    while IFS= read -r d; do describe_run "$d"; done < <(list_runs) >&2
    exit 1
fi
for f in map.txt trajectory.csv; do
    [[ -f "$DIR/$f" ]] || { echo "error: $DIR has no $f" >&2; exit 1; }
done
NAME="$([[ "$DIR" == "$OUTPUT" ]] && echo "latest run" || basename "$DIR")"

# Python and matplotlib.
command -v python3 > /dev/null || { echo "error: python3 not found" >&2; exit 1; }
python3 -c "import matplotlib, numpy" 2> /dev/null || {
    echo "error: matplotlib/numpy missing; install with: pip3 install -r visualization/requirements.txt" >&2; exit 1; }

has_title=0
for a in "${VIS_ARGS[@]+"${VIS_ARGS[@]}"}"; do [[ "$a" == "--title" ]] && has_title=1; done
CMD=(python3 "$VIS" --map "$DIR/map.txt" --traj "$DIR/trajectory.csv")
[[ $has_title -eq 1 ]] || CMD+=(--title "$NAME")
CMD+=("${VIS_ARGS[@]+"${VIS_ARGS[@]}"}")

case "$MODE" in
    window)
        echo "showing $NAME ($(tail -1 "$DIR/trajectory.csv" | cut -d, -f1) steps)  -- space = pause, arrows = step, up/down = speed"
        "${CMD[@]}" > /dev/null ;;
    video)
        command -v ffmpeg > /dev/null || { echo "error: ffmpeg not found; use --gif instead (or brew install ffmpeg)" >&2; exit 1; }
        "${CMD[@]}" --save "$DIR/run.mp4" | tail -1 ;;
    gif)   "${CMD[@]}" --save "$DIR/run.gif" | tail -1 ;;
    png)   "${CMD[@]}" --still "$PNG_STEP" --save "$DIR/t$PNG_STEP.png" | tail -1 ;;
    paths) "${CMD[@]}" --static --save "$DIR/paths.png" | tail -1 ;;
esac
