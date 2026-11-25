#!/usr/bin/env bash
# check_headers.sh - verify the module contracts:
#   1. every public header under include/robot_mitsu_core compiles ON ITS OWN
#      (g++ -std=c++17 -fsyntax-only on a one-line translation unit);
#   2. the layering rules hold (which module may include which).
# Usage: scripts/check_headers.sh [-j N]      (needs: source /opt/ros/humble/setup.bash)
# Exit code 0 = all good.
set -u
here="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
jobs="$(nproc 2>/dev/null || echo 4)"
[ "${1:-}" = "-j" ] && jobs="${2:-$jobs}"
inc=(-I "$here/include" -isystem "$here/third_party" -isystem /usr/include/eigen3)
# every include/<pkg> directory of every prefix on AMENT_PREFIX_PATH (ROS 2
# Humble installs headers as <prefix>/include/<pkg>/<pkg>/...)
IFS=':' read -r -a prefixes <<< "${AMENT_PREFIX_PATH:-/opt/ros/humble}"
[[ " ${prefixes[*]} " == *" /opt/ros/humble "* ]] || prefixes+=(/opt/ros/humble)
for prefix in "${prefixes[@]}"; do
  [ -d "$prefix/include" ] || continue
  for d in "$prefix"/include/*/; do inc+=(-isystem "${d%/}"); done
done
tmp="$(mktemp -d)"
trap 'rm -rf "$tmp"' EXIT

check_one() {
  local h="$1" rel="${1#"$here/include/"}"
  local tu="$tmp/$(echo "$rel" | tr '/.' '__').cpp"
  printf '#include "%s"\n' "$rel" > "$tu"
  if "${CXX:-g++}" -std=c++17 -Wall -Wextra -Wpedantic -fsyntax-only "${inc[@]}" "$tu" 2> "$tu.log"; then
    echo "ok    $rel"
  else
    echo "FAIL  $rel"; sed 's/^/      /' "$tu.log" | head -30
    return 1
  fi
}

fail=0
pids=()
mapfile -t headers < <(find "$here/include/robot_mitsu_core" -name '*.hpp' | sort)
for h in "${headers[@]}"; do
  check_one "$h" &
  pids+=($!)
  while [ "$(jobs -rp | wc -l)" -ge "$jobs" ]; do sleep 0.05; done
done
for p in "${pids[@]}"; do wait "$p" || fail=1; done

# ---- layering: <module> may include only these modules --------------------
declare -A allowed=(
  [common]="common"
  [plc]="common plc"
  [store]="common store"
  [motion]="common plc store motion"
  [seq]="common plc store motion seq"
  [server]="server"
  [app]="common plc store motion seq server app"
)
for mod in "${!allowed[@]}"; do
  for f in "$here/include/robot_mitsu_core/$mod"/*.hpp "$here/src/$mod"/*.cpp "$here/src/$mod"/stub/*.cpp; do
    [ -f "$f" ] || continue
    while IFS= read -r line; do
      dep="$(echo "$line" | sed -E 's|.*"robot_mitsu_core/([a-z]+)/.*|\1|')"
      case " ${allowed[$mod]} " in
        *" $dep "*) ;;
        *) echo "LAYER $mod may not include $dep: ${f#"$here/"}: $line"; fail=1 ;;
      esac
    done < <(grep -h '#include "robot_mitsu_core/' "$f" || true)
  done
done

[ "$fail" -eq 0 ] && echo "check_headers: ${#headers[@]} headers OK, layering OK" || echo "check_headers: FAILED"
exit "$fail"
