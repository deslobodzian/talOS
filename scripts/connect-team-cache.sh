#!/usr/bin/env bash
# Connects a developer/student laptop to the team's private GCP Bazel remote
# cache (bazel-remote-cache:9092) over a Google Cloud Identity-Aware Proxy
# (IAP) TCP tunnel: zero public IP, authenticated via Google IAM.
#
# One-time GCP admin step (grants read-only IAP tunnel access to a team member
# or Google Group):
#   gcloud compute instances add-iam-policy-binding bazel-remote-cache \
#     --project="$PROJECT_ID" --zone="$ZONE" \
#     --member="group:programming@team.org" \
#     --role="roles/iap.tunnelResourceAccessor"
#
# Everyday developer/student usage (works in both talOS and dependent robot
# repositories that import talos.bazelrc, e.g. robot-repo):
#   PROJECT_ID=<your-gcp-project> scripts/connect-team-cache.sh
#   # In another terminal:
#   bazel test --config=team_cache --config=fast //...
#   bazel build --config=team_cache --config=systemcore //main_processor:robot_bundle
#
# Warming the cache for a dependent robot repo (e.g. a season robot repo with
# talos/ as a git submodule): Bazel gives the submodule canonical repo name
# `@@talos+`, which differs from root `@@//` inside talOS itself. Run one CI
# build on the robot repo's `main` (via scripts/gcp-spot-run.sh
# --include-submodules --cache-upload true) whenever you bump the talos/
# submodule so every student cloning the robot repo gets 100% cache hits on
# @talos//..., @mujoco//..., @tomlplusplus//..., and @googletest//... .
#
# Flags:
#   --port PORT      Local loopback port to bind (default: 9092)
#   --print-bazelrc  Print a ~/.bazelrc snippet enabling the team cache + local
#                    disk cache automatically, then exit
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
GCP_ENV_NO_CLI=1
# shellcheck source=scripts/gcp-cicd.env.sh
. "$SCRIPT_DIR/gcp-cicd.env.sh"

LOCAL_PORT="${LOCAL_PORT:-9092}"
PRINT_BAZELRC=0

while [ "$#" -gt 0 ]; do
  case "$1" in
    --port)
      [ "$#" -ge 2 ] || { echo "error: --port requires a value" >&2; exit 2; }
      LOCAL_PORT="$2"
      shift 2
      ;;
    --print-bazelrc)
      PRINT_BAZELRC=1
      shift
      ;;
    -h|--help)
      sed -n '2,28p' "$0" | sed 's/^# \{0,1\}//'
      exit 0
      ;;
    *)
      echo "usage: PROJECT_ID=<id> $0 [--port 9092] [--print-bazelrc]" >&2
      exit 2
      ;;
  esac
done

if [ "$PRINT_BAZELRC" = 1 ]; then
  cat <<EOF
# ~/.bazelrc snippet for talOS & dependent robot repositories:
# Local disk cache survives branch switches and bazel clean:
build --disk_cache=~/.cache/talos-bazel-disk
build --experimental_disk_cache_gc_max_size=40G
# Optional: enable read-only team remote cache by default while tunnel is up:
# build --config=remote_cache --remote_cache=grpc://127.0.0.1:${LOCAL_PORT}
EOF
  exit 0
fi

case "$PROJECT_ID" in
  *"<"*|"")
    echo "error: PROJECT_ID is not set; run: PROJECT_ID=<gcp-project-id> $0" >&2
    exit 2
    ;;
esac

command -v gcloud >/dev/null || {
  echo "error: gcloud CLI is not installed (https://cloud.google.com/sdk/docs/install)" >&2
  exit 2
}

echo "Opening IAP tunnel 127.0.0.1:${LOCAL_PORT} -> ${CACHE_VM}:9092 (${PROJECT_ID}/${ZONE})..."
echo "Build with: bazel test --config=team_cache --config=fast //..."
exec gcloud compute start-iap-tunnel "$CACHE_VM" 9092 \
  --project="$PROJECT_ID" \
  --zone="$ZONE" \
  --local-host-port="127.0.0.1:${LOCAL_PORT}"
