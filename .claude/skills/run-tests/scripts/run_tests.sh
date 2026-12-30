#!/usr/bin/env bash
# Run a few test directories of one checkout with a memory cap; see ../SKILL.md. The
# project's Python environment has to be active.
set -euo pipefail

checkout=""
memory_gigabytes=16
workers=4
paths=()
pytest_arguments=()
while [ $# -gt 0 ]; do
    case $1 in
        --checkout) checkout=$2; shift 2 ;;
        --memory) memory_gigabytes=${2%G}; shift 2 ;;
        --workers) workers=$2; shift 2 ;;
        --as-ci) export CI=true; shift ;;
        --) shift; pytest_arguments=("$@"); break ;;
        -*) echo "Unknown option $1; pytest's own options go after --" >&2; exit 2 ;;
        *) paths+=("$1"); shift ;;
    esac
done

[ -n "$checkout" ] || checkout=$(git rev-parse --show-toplevel)
cd "$checkout"
checkout=$PWD
if [ ! -f semantic_digital_twin/pyproject.toml ]; then
    echo "$checkout is no checkout of cognitive_robot_abstract_machine; use --checkout" >&2
    exit 2
fi
if [ ${#paths[@]} -eq 0 ]; then
    echo "Name the test directories to run" >&2
    exit 2
fi
for path in "${paths[@]}"; do
    file=${path%%::*}
    if [ ! -e "$file" ]; then
        echo "$file does not exist in $checkout" >&2
        exit 2
    fi
    if [ "$(realpath "$file")" = "$checkout/test" ] || [ "$(realpath "$file")" = "$checkout" ]; then
        echo "Never the whole test suite at once; name the tests of one package" >&2
        exit 2
    fi
done

free_gigabytes=$(awk '/MemAvailable/ {print int($2 / 1048576)}' /proc/meminfo)
if [ "$free_gigabytes" -lt "$memory_gigabytes" ]; then
    echo "Only ${free_gigabytes}G are free, the run may need ${memory_gigabytes}G" >&2
    exit 3
fi

# a worktree has to test its own packages, not those of the checkout that is installed
source_directories=$(find . -maxdepth 3 -type d -name src -not -path "./.*" | sed "s|^\.|$checkout|" | paste -sd:)
export PYTHONPATH="$checkout:$source_directories${PYTHONPATH:+:$PYTHONPATH}"
export CRAM_ORM_BUILD=${CRAM_ORM_BUILD:-never}

command=(python -m pytest -q -n "$workers" "${paths[@]}" ${pytest_arguments[@]+"${pytest_arguments[@]}"})
echo "Testing ${paths[*]} in $checkout, at most ${memory_gigabytes}G, $workers workers"
if systemd-run --user --scope -q true 2> /dev/null; then
    exec systemd-run --user --scope -q -p MemoryMax="${memory_gigabytes}G" -p MemorySwapMax=0 "${command[@]}" < /dev/null
fi
# without systemd, as in a container, only the memory of each process can be capped
ulimit -v $((memory_gigabytes * 1048576))
exec "${command[@]}" < /dev/null
