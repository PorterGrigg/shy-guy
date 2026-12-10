#!/usr/bin/env bash
set -euo pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
project_root="$(cd -- "$script_dir/../.." && pwd)"
source_root="$project_root/firmware/src"

test -w "${TMPDIR:-/tmp}" || { echo "Compiler temp folder is not writable." >&2; exit 1; }

g++ -std=c++14 -O2 -Wall -Wextra -pedantic \
  -static -static-libgcc -static-libstdc++ \
  -I"$source_root" \
  "$script_dir/main.cpp" \
  "$source_root/JointPlanner.cpp" \
  "$source_root/DemoScenarios.cpp" \
  -o "$script_dir/host_planner.exe"
