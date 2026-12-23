#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
profile=${1:-full}
[[ $profile == full || $profile == smoke ]] || { echo 'Usage: ./benchmark.sh [full|smoke]' >&2; exit 2; }
repo=https://github.com/ros-navigation/navigation2.git
revision=${NAV2_REVISION:-$(git ls-remote --exit-code "$repo" refs/heads/main | cut -f1)}
[[ $revision =~ ^[0-9a-f]{40}$ ]] || { echo "Expected Nav2 commit SHA" >&2; exit 1; }
echo "Nav2 $revision"
image="nav2-collision:$revision"
docker info >/dev/null || { echo "Start Docker and retry." >&2; exit 1; }
if [[ ${REBUILD:-0} == 1 ]] || ! docker image inspect "$image" >/dev/null 2>&1; then
  docker build --build-arg "NAV2_REVISION=$revision" -t "$image" .
fi
mkdir -p runs
out=$(mktemp -d "$PWD/runs/$profile.XXXXXXXX")
echo "$revision" > "$out/revision.txt"
docker image inspect "$image" --format '{{.Id}} {{.Architecture}}' > "$out/environment.txt"
echo "Output: $out"
docker run --rm --network none --user "$(id -u):$(id -g)" -e HOME=/tmp \
  -v "$PWD:/suite:ro" -v "$out:/results" "$image" "$profile"
echo "Report: $out/report.md"
