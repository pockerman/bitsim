#!/usr/bin/env bash
# Run every Python example, examples/<section>/<name>/<name>.py, the Python version of
# <name>.cpp, and fail if one fails. Each runs in a directory of its own, as it may write files.
# Usage: ci/run_python_examples.sh [python]
set -euo pipefail

python="${1:-python3}"
# a path, such as .venv/bin/python, made absolute, as the examples run elsewhere. Not resolved:
# a virtual environment's python is a link, and is only that environment's under its own name
if [[ "$python" == */* ]]; then
    python="$(cd "$(dirname "$python")" && pwd)/$(basename "$python")"
fi
root="$(cd "$(dirname "$0")/.." && pwd)"
work_dir="$(mktemp -d)"
trap 'rm -rf "$work_dir"' EXIT

n=0
failed=()
for example in "$root"/examples/*/*/*.py; do
    name="$(basename "$example" .py)"
    [ "$(basename "$(dirname "$example")")" = "$name" ] || continue # a helper, e.g. plot.py
    mkdir -p "$work_dir/$name"
    if (cd "$work_dir/$name" && "$python" "$example" > output.txt 2>&1); then
        echo "ok      $name"
    else
        echo "FAILED  $name"
        tail -20 "$work_dir/$name/output.txt"
        failed+=("$name")
    fi
    n=$((n + 1))
done

echo "$n Python examples, ${#failed[@]} failed"
[ "${#failed[@]}" -eq 0 ]
