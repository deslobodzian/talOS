#!/usr/bin/env bash
# Runs a CI job script on an ephemeral Google Cloud Spot VM booted from the
# pre-baked `talos-ci-linux` image, sharing the private bazel-remote cache at
# $CACHE_IP:9092 (scripts/gcp-cicd.env.sh).
#
# Guarantees:
#   - Signal traps (INT/TERM/HUP) are registered before EXIT and
#     always delete the VM; --state-file records VM_NAME/VM_ZONE so a caller's
#     `if: always()` step can also delete it if this process is SIGKILLed; and
#     --max-run-duration + --instance-termination-action=DELETE caps lifetime
#     server-side in GCP.
#   - Retries across all zones in $BUILD_ZONES (us-east4-{a,b,c}) on Spot
#     exhaustion or transient CPUS_ALL_REGIONS quota contention, and retries
#     transient `gcloud compute scp` failures (such as OS Login key
#     propagation lag right after IAP SSH readiness) up to $SCP_MAX_ATTEMPTS
#     times (default 5, $SCP_RETRY_SLEEP_S seconds apart, default 5).
#   - Transfers exact git history via `git bundle` (plus optional submodule
#     bundles for dependent robot repositories) with zero GitHub credentials
#     on the VM.
#   - Writes ~/.bazelrc on the VM to point every Bazel workspace (talOS,
#     examples/robot_repo, examples/wrist_repo, dependent robot repositories)
#     at the private remote cache, controlling upload via
#     --cache-upload true|false (true on main only).
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
GCP_ENV_NO_CLI=1
# shellcheck source=scripts/gcp-cicd.env.sh
. "$SCRIPT_DIR/gcp-cicd.env.sh"

# Linux CI compiles with the major GCC version that builds the robot's code.
SYSTEMCORE_VERSIONS="$SCRIPT_DIR/../talOS/build/toolchains/systemcore/versions.bzl"
GCC_MAJOR="$(sed -n 's/^SYSTEMCORE_GCC_MAJOR = "\([0-9]*\)"$/\1/p' "$SYSTEMCORE_VERSIONS")"
[ -n "$GCC_MAJOR" ] || { echo "error: no SYSTEMCORE_GCC_MAJOR in $SYSTEMCORE_VERSIONS" >&2; exit 1; }

# Override env defaults so this script runs cleanly without --apply.
VM_NAME=""
MACHINE_TYPE="c2d-standard-8"
DISK_GB="60"
MAX_MINUTES="45"
IMAGE_FAMILY="${CI_IMAGE_FAMILY:-talos-ci-linux}"
IMAGE_PROJECT=""
ZONES="${BUILD_ZONES:-us-east4-a us-east4-b us-east4-c}"
REPO_DIR="$PWD"
BASE_SHA=""
CACHE_UPLOAD="false"
INCLUDE_SUBMODULES="false"
JOB_SCRIPT=""
ARTIFACT_REMOTE_DIR=""
ARTIFACT_LOCAL_DIR=""
FETCH_ARTIFACTS_ALWAYS="false"
QUOTA_WAIT_SECONDS="720"
QUOTA_POLL_BASE_S=20
QUOTA_POLL_JITTER_MAX_S=15
SCP_MAX_ATTEMPTS="${SCP_MAX_ATTEMPTS:-5}"
SCP_RETRY_SLEEP_S="${SCP_RETRY_SLEEP_S:-5}"
STATE_FILE=""
RUN_LABEL="${GITHUB_RUN_ID:-local}"
EXTRA_ENVS=()
EXTRA_REPOS=()

usage() {
  cat <<'EOF'
usage: gcp-spot-run.sh --project ID --vm-name NAME --script FILE [options]
  --project ID                  GCP project id
  --vm-name NAME                Compute Engine VM name (sanitized to RFC1035)
  --script FILE                 Local bash script to execute inside the repo on the VM
  --machine-type TYPE           Machine type (default: c2d-standard-8)
  --disk-gb N                   Boot disk size in GiB (default: 60)
  --max-minutes N               GCP max-run-duration in minutes (default: 45)
  --image-family FAMILY         GCP image family (default: talos-ci-linux)
  --image-project PROJECT       GCP image project (default: --project)
  --zones "z1 z2 ..."           Space-separated zones to try (default: us-east4-{a,b,c})
  --subnet NAME                 VPC subnet name (default: talos-ci-us-east4)
  --build-sa EMAIL              Build VM service account email
  --repo-dir DIR                Local git checkout to bundle (default: $PWD)
  --base-sha SHA                Base commit SHA to ensure present and export as BASE
  --cache-upload true|false     Upload local Bazel cache results (default: false)
  --include-submodules          Also bundle initialized git submodules recursively (e.g. a dependent robot repository's talos/, vision/)
  --env KEY=VALUE               Export KEY=VALUE to the remote script (repeatable)
  --extra-repo NAME=DIR         Also bundle git repo DIR (and its initialized submodules) to ~/extra-repos/NAME (repeatable)
  --artifact-remote-dir DIR     Remote directory to tar & download on failure
  --artifact-local-dir DIR      Local directory to unpack downloaded artifacts into
  --fetch-artifacts-always      Download artifacts even when the remote script succeeds
  --quota-wait-seconds N        Max seconds to wait on quota/Spot capacity (default: 720)
  --state-file FILE             Write VM_NAME / VM_ZONE here immediately on create
EOF
}

BUILD_SA_EMAIL=""
while [ "$#" -gt 0 ]; do
  case "$1" in
    --project) PROJECT_ID="$2"; shift 2 ;;
    --vm-name) VM_NAME="$2"; shift 2 ;;
    --machine-type) MACHINE_TYPE="$2"; shift 2 ;;
    --disk-gb) DISK_GB="$2"; shift 2 ;;
    --max-minutes) MAX_MINUTES="$2"; shift 2 ;;
    --image-family) IMAGE_FAMILY="$2"; shift 2 ;;
    --image-project) IMAGE_PROJECT="$2"; shift 2 ;;
    --zones) ZONES="$2"; shift 2 ;;
    --subnet) SUBNET="$2"; shift 2 ;;
    --build-sa) BUILD_SA_EMAIL="$2"; shift 2 ;;
    --repo-dir) REPO_DIR="$2"; shift 2 ;;
    --base-sha) BASE_SHA="$2"; shift 2 ;;
    --cache-upload) CACHE_UPLOAD="$2"; shift 2 ;;
    --include-submodules) INCLUDE_SUBMODULES="true"; shift ;;
    --env) EXTRA_ENVS+=("$2"); shift 2 ;;
    --extra-repo) EXTRA_REPOS+=("$2"); shift 2 ;;
    --script) JOB_SCRIPT="$2"; shift 2 ;;
    --artifact-remote-dir) ARTIFACT_REMOTE_DIR="$2"; shift 2 ;;
    --artifact-local-dir) ARTIFACT_LOCAL_DIR="$2"; shift 2 ;;
    --fetch-artifacts-always) FETCH_ARTIFACTS_ALWAYS="true"; shift ;;
    --quota-wait-seconds) QUOTA_WAIT_SECONDS="$2"; shift 2 ;;
    --state-file) STATE_FILE="$2"; shift 2 ;;
    -h|--help) usage; exit 0 ;;
    *) echo "error: unknown flag: $1" >&2; usage >&2; exit 2 ;;
  esac
done

die() { echo "::error::gcp-spot-run: $*" >&2; exit 1; }

[ -n "$PROJECT_ID" ] && [[ "$PROJECT_ID" != *"<"* ]] || die "--project is required"
[ -n "$VM_NAME" ] || die "--vm-name is required"
[ -n "$JOB_SCRIPT" ] && [ -f "$JOB_SCRIPT" ] || die "--script must name an existing file"
case "$CACHE_UPLOAD" in true|false) ;; *) die "--cache-upload must be true or false" ;; esac
case "$DISK_GB" in ''|*[!0-9]*) die "--disk-gb must be a whole number" ;; esac
case "$MAX_MINUTES" in ''|*[!0-9]*) die "--max-minutes must be a whole number" ;; esac
case "$QUOTA_WAIT_SECONDS" in ''|*[!0-9]*) die "--quota-wait-seconds must be a whole number" ;; esac
case "$SCP_MAX_ATTEMPTS" in ''|*[!0-9]*) die "SCP_MAX_ATTEMPTS must be a positive whole number" ;; esac
[ "$SCP_MAX_ATTEMPTS" -ge 1 ] || die "SCP_MAX_ATTEMPTS must be a positive whole number"
case "$SCP_RETRY_SLEEP_S" in ''|*[!0-9]*) die "SCP_RETRY_SLEEP_S must be a whole number" ;; esac

[ -n "$IMAGE_PROJECT" ] || IMAGE_PROJECT="$PROJECT_ID"
[ -n "$BUILD_SA_EMAIL" ] || BUILD_SA_EMAIL="$(sa_email "$BUILD_SA")"

# Sanitize VM_NAME to RFC1035: lowercase [a-z0-9-], start with letter, <= 63 chars, no trailing '-'.
VM_NAME="$(printf '%s' "$VM_NAME" | tr '[:upper:]_' '[:lower:]-' | tr -cd 'a-z0-9-' | sed 's/^-*//' | cut -c1-63 | sed 's/-*$//')"
[[ "$VM_NAME" =~ ^[a-z][a-z0-9-]*$ ]] || die "invalid sanitized --vm-name: '$VM_NAME'"

# Sanitize GCP label value (lowercase letters, digits, hyphens, underscores, <= 63 chars).
SAFE_RUN_LABEL="$(printf '%s' "$RUN_LABEL" | tr '[:upper:]' '[:lower:]' | tr -cd 'a-z0-9_-' | cut -c1-63)"
[ -n "$SAFE_RUN_LABEL" ] || SAFE_RUN_LABEL="local"

WORK_TMP="$(mktemp -d)"
CREATED_ZONE=""
TEMP_BASE_REF=""

cleanup() {
  local rc=$?
  set +e
  if [ -n "$TEMP_BASE_REF" ]; then
    git -C "$REPO_DIR" update-ref -d "$TEMP_BASE_REF" 2>/dev/null || true
  fi
  if [ -n "$CREATED_ZONE" ]; then
    echo "gcp-spot-run: deleting Spot VM $VM_NAME in $CREATED_ZONE..."
    gcloud compute instances delete "$VM_NAME" \
      --project="$PROJECT_ID" --zone="$CREATED_ZONE" --quiet >/dev/null 2>&1 || true
  fi
  rm -rf "$WORK_TMP"
  exit "$rc"
}
# Trap terminating signals BEFORE EXIT.
trap 'exit 130' INT
trap 'exit 143' TERM
trap 'exit 129' HUP
trap cleanup EXIT

# 1. Package git repo(s) locally before renting VM seconds.
#    - Full clones use `git bundle` (fast, compact, preserves full history + $BASE).
#    - Shallow clones (`actions/checkout` default `fetch-depth: 1`) cannot be
#      unpacked via `git bundle` (missing parent commits); pack only the raw
#      object database + shallow boundary (never `.git/config`, so no GitHub
#      Actions auth header ever leaves the runner).
pack_git_repo() {
  local src_dir="$1" out_prefix="$2" extra_sha="${3:-}"
  local head_sha git_dir is_shallow
  head_sha="$(git -C "$src_dir" rev-parse HEAD)"
  git_dir="$(git -C "$src_dir" rev-parse --absolute-git-dir)"
  is_shallow="$(git -C "$src_dir" rev-parse --is-shallow-repository)"
  if [ "$is_shallow" = "false" ]; then
    local refs=("HEAD")
    local tmp_ref=""
    if [ -n "$extra_sha" ] && ! git -C "$src_dir" merge-base --is-ancestor "$extra_sha" HEAD 2>/dev/null; then
      tmp_ref="refs/talos-ci/base-$$"
      git -C "$src_dir" update-ref "$tmp_ref" "$extra_sha"
      TEMP_BASE_REF="$tmp_ref"
      refs+=("$tmp_ref")
    fi
    git -C "$src_dir" bundle create -q "${out_prefix}.bundle" "${refs[@]}"
    echo "bundle"
  else
    local parts=()
    for p in objects shallow packed-refs; do
      [ -e "$git_dir/$p" ] && parts+=("$p")
    done
    tar cf "${out_prefix}.shallow.tar" -C "$git_dir" "${parts[@]}"
    echo "shallow"
  fi
}

HEAD_SHA="$(git -C "$REPO_DIR" rev-parse HEAD)"
mkdir -p "$WORK_TMP/payload"
REPO_PACK_MODE="$(pack_git_repo "$REPO_DIR" "$WORK_TMP/payload/repo" "$BASE_SHA")"

SUBMODULE_MANIFEST="$WORK_TMP/payload/submodules.txt"
: > "$SUBMODULE_MANIFEST"
idx=0
pack_submodules() {
  local root_dir="$1"
  local base_dir="$2"
  local rel_prefix="$3"
  local out_prefix="$4"
  local manifest="$5"
  local entry sub_rel
  [ -f "$base_dir/.gitmodules" ] || return 0
  while IFS= read -r -d '' entry; do
    sub_rel="${entry#*$'\n'}"
    [ -n "$sub_rel" ] || continue
    local full_rel="${rel_prefix:+${rel_prefix}/}${sub_rel}"
    local sub_dir="$root_dir/$full_rel"
    if [ -d "$sub_dir/.git" ] || [ -f "$sub_dir/.git" ]; then
      local sub_sha sub_mode
      sub_sha="$(git -C "$sub_dir" rev-parse HEAD)"
      sub_mode="$(pack_git_repo "$sub_dir" "$WORK_TMP/payload/${out_prefix}_${idx}")"
      printf '%s\0%s\0%s\0%s_%d\0' "$full_rel" "$sub_sha" "$sub_mode" "$out_prefix" "$idx" >> "$manifest"
      idx=$((idx + 1))
      pack_submodules "$root_dir" "$sub_dir" "$full_rel" "$out_prefix" "$manifest"
    fi
  done < <(git -C "$base_dir" config --file .gitmodules --null --get-regexp '^submodule\..*\.path$' || true)
}
if [ "$INCLUDE_SUBMODULES" = "true" ]; then
  pack_submodules "$REPO_DIR" "$REPO_DIR" "" "sub" "$SUBMODULE_MANIFEST"
fi

EXTRA_REPOS_MANIFEST="$WORK_TMP/payload/extra_repos.txt"
: > "$EXTRA_REPOS_MANIFEST"
SEEN_EXTRA_REPOS=""
extra_idx=0
for spec in "${EXTRA_REPOS[@]+"${EXTRA_REPOS[@]}"}"; do
  [[ "$spec" == *=* ]] || die "--extra-repo must be NAME=DIR: $spec"
  extra_name="${spec%%=*}"
  extra_dir="${spec#*=}"
  [[ "$extra_name" =~ ^[A-Za-z0-9._-]+$ ]] && [ "$extra_name" != "." ] && [ "$extra_name" != ".." ] \
    || die "invalid --extra-repo name: '$extra_name'"
  case " $SEEN_EXTRA_REPOS " in
    *" $extra_name "*) die "duplicate --extra-repo name: '$extra_name'" ;;
  esac
  SEEN_EXTRA_REPOS="$SEEN_EXTRA_REPOS $extra_name"
  [ -d "$extra_dir" ] || die "--extra-repo directory does not exist: $extra_dir"
  git -C "$extra_dir" rev-parse --is-inside-work-tree >/dev/null 2>&1 \
    || die "--extra-repo is not a git repository: $extra_dir"
  extra_sha="$(git -C "$extra_dir" rev-parse HEAD)"
  extra_mode="$(pack_git_repo "$extra_dir" "$WORK_TMP/payload/extra_${extra_idx}")"
  printf '%s\0%s\0%s\0extra_%d\0' "$extra_name" "$extra_sha" "$extra_mode" "$extra_idx" >> "$EXTRA_REPOS_MANIFEST"
  : > "$WORK_TMP/payload/extra_${extra_idx}_submodules.txt"
  pack_submodules "$extra_dir" "$extra_dir" "" "extra_${extra_idx}_sub" "$WORK_TMP/payload/extra_${extra_idx}_submodules.txt"
  extra_idx=$((extra_idx + 1))
done

cp "$JOB_SCRIPT" "$WORK_TMP/payload/job.sh"
chmod +x "$WORK_TMP/payload/job.sh"

{
  printf 'export HEAD_SHA=%q\n' "$HEAD_SHA"
  printf 'export REPO_PACK_MODE=%q\n' "$REPO_PACK_MODE"
  if [ -n "$BASE_SHA" ]; then
    printf 'export BASE=%q\n' "$BASE_SHA"
  fi
  printf 'export CC=%q\n' "gcc-$GCC_MAJOR"
  printf 'export CXX=%q\n' "g++-$GCC_MAJOR"
  printf 'export CACHE_IP=%q\n' "$CACHE_IP"
  printf 'export CACHE_UPLOAD=%q\n' "$CACHE_UPLOAD"
  printf 'export ARTIFACT_REMOTE_DIR=%q\n' "$ARTIFACT_REMOTE_DIR"
  for kv in "${EXTRA_ENVS[@]+"${EXTRA_ENVS[@]}"}"; do
    key="${kv%%=*}"
    val="${kv#*=}"
    [[ "$key" =~ ^[A-Za-z_][A-Za-z0-9_]*$ ]] || die "invalid --env key: $key"
    printf 'export %s=%q\n' "$key" "$val"
  done
} > "$WORK_TMP/payload/env.sh"

tar cf "$WORK_TMP/payload.tar" -C "$WORK_TMP/payload" .
PAYLOAD_MB="$(du -m "$WORK_TMP/payload.tar" | awk '{print $1}')"
echo "gcp-spot-run: prepared payload (${PAYLOAD_MB} MiB, HEAD=${HEAD_SHA:0:12}, machine=$MACHINE_TYPE, disk=${DISK_GB}GB, cache_upload=$CACHE_UPLOAD)"

# 2. Provision Spot VM across configured zones with quota/capacity retry.
start_ts="$(date +%s)"
deadline_ts=$((start_ts + QUOTA_WAIT_SECONDS))
# shellcheck disable=SC2206
ZONE_LIST=($ZONES)
[ "${#ZONE_LIST[@]}" -gt 0 ] || die "--zones must list at least one zone"

attempt=0
while true; do
  attempt=$((attempt + 1))
  retryable=0
  last_err=""
  for z in "${ZONE_LIST[@]}"; do
    echo "gcp-spot-run: creating Spot VM $VM_NAME ($MACHINE_TYPE, ${DISK_GB}GB, image=$IMAGE_FAMILY) in $z (attempt $attempt)..."
    err_file="$WORK_TMP/create.err"
    if gcloud compute instances create "$VM_NAME" \
        --project="$PROJECT_ID" --zone="$z" \
        --machine-type="$MACHINE_TYPE" \
        --provisioning-model=SPOT \
        --instance-termination-action=DELETE \
        --max-run-duration="${MAX_MINUTES}m" \
        --image-family="$IMAGE_FAMILY" --image-project="$IMAGE_PROJECT" \
        --boot-disk-size="${DISK_GB}GB" --boot-disk-type=pd-balanced \
        --network-interface="subnet=$SUBNET,no-address" \
        --tags="$BUILD_TAG" \
        --service-account="$BUILD_SA_EMAIL" --scopes=logging-write \
        --metadata=enable-oslogin=TRUE \
        --labels="purpose=ci,run=$SAFE_RUN_LABEL" >/dev/null 2>"$err_file"; then
      CREATED_ZONE="$z"
      if [ -n "$STATE_FILE" ]; then
        mkdir -p "$(dirname "$STATE_FILE")"
        {
          printf 'VM_NAME=%q\n' "$VM_NAME"
          printf 'VM_ZONE=%q\n' "$CREATED_ZONE"
          printf 'PROJECT_ID=%q\n' "$PROJECT_ID"
        } > "$STATE_FILE"
      fi
      break 2
    fi
    last_err="$(cat "$err_file")"
    if printf '%s' "$last_err" | grep -qiE 'QUOTA_EXCEEDED|Quota .* exceeded|ZONE_RESOURCE_POOL_EXHAUSTED|STOCKOUT|RESOURCE_EXHAUSTED|rateLimitExceeded'; then
      retryable=1
      echo "::notice::gcp-spot-run: $z unavailable ($(printf '%s' "$last_err" | tr '\n' ' ' | cut -c1-200))"
      # If the failure is regional/global quota, no need to hammer remaining zones in the same second.
      if printf '%s' "$last_err" | grep -qiE 'QUOTA_EXCEEDED|Quota .* exceeded'; then
        break
      fi
    else
      echo "$last_err" >&2
      die "gcloud compute instances create failed in $z"
    fi
  done

  now_ts="$(date +%s)"
  if [ "$retryable" = 0 ] || [ "$now_ts" -ge "$deadline_ts" ]; then
    echo "$last_err" >&2
    die "could not provision Spot VM $VM_NAME ($MACHINE_TYPE) within ${QUOTA_WAIT_SECONDS}s"
  fi
  jitter_s=$((RANDOM % (QUOTA_POLL_JITTER_MAX_S + 1)))
  sleep_s=$((QUOTA_POLL_BASE_S + jitter_s))
  rem=$((deadline_ts - now_ts))
  [ "$rem" -lt "$sleep_s" ] && sleep_s="$rem"
  echo "gcp-spot-run: waiting ${sleep_s}s for GCP quota/Spot capacity (${rem}s remaining)..."
  sleep "$sleep_s"
done

# 3. Wait for IAP SSH.
ssh_ready=0
for i in $(seq 1 36); do
  if gcloud compute ssh "$VM_NAME" --project="$PROJECT_ID" --zone="$CREATED_ZONE" \
       --tunnel-through-iap --command=true 2>/dev/null; then
    ssh_ready=1
    break
  fi
  echo "gcp-spot-run: waiting for IAP SSH ($i/36)..."
  sleep 5
done
[ "$ssh_ready" = 1 ] || die "Spot VM $VM_NAME never accepted IAP SSH"

scp_with_retry() {
  local attempt=1 rc=0
  while [ "$attempt" -le "$SCP_MAX_ATTEMPTS" ]; do
    if gcloud compute scp "$@"; then
      return 0
    else
      rc=$?
    fi
    if [ "$attempt" -lt "$SCP_MAX_ATTEMPTS" ]; then
      echo "::notice::gcp-spot-run: gcloud compute scp failed (exit $rc, attempt $attempt/$SCP_MAX_ATTEMPTS); retrying in ${SCP_RETRY_SLEEP_S}s..." >&2
      if [ "$SCP_RETRY_SLEEP_S" -gt 0 ]; then
        sleep "$SCP_RETRY_SLEEP_S"
      fi
    fi
    attempt=$((attempt + 1))
  done
  return "$rc"
}

# 4. Copy payload and run job script on the Spot VM.
scp_with_retry "$WORK_TMP/payload.tar" "$VM_NAME":payload.tar \
  --project="$PROJECT_ID" --zone="$CREATED_ZONE" --tunnel-through-iap --quiet \
  || die "gcloud compute scp upload to Spot VM $VM_NAME failed after $SCP_MAX_ATTEMPTS attempt(s)"

job_rc=0
gcloud compute ssh "$VM_NAME" --project="$PROJECT_ID" --zone="$CREATED_ZONE" \
  --tunnel-through-iap --command='bash -s' <<'REMOTE' || job_rc=$?
set -euo pipefail
mkdir -p ~/ci-payload /tmp/ci-temp /tmp/ci-artifacts
tar xf ~/payload.tar -C ~/ci-payload
rm -f ~/payload.tar

# shellcheck disable=SC1091
. ~/ci-payload/env.sh

# Bazel's C++ toolchain takes its compiler from CC. Falling back to the image's
# default would hide that CI no longer tests with the robot's GCC version.
if ! command -v "$CC" >/dev/null || ! command -v "$CXX" >/dev/null; then
  echo "error: this CI image has no $CC and $CXX; rebuild it with scripts/build-ci-image.sh --apply" >&2
  exit 1
fi
"$CXX" --version | head -n 1

# Claim pre-baked caches and short output base /b for this OS Login user.
# /opt/talos-ci/gradle holds tens of thousands of GradleRIO/WPILib files, so
# skip chowning it unless the job needs Gradle write access (explicit
# TALOS_CI_NEEDS_GRADLE=1 or auto-detected gradle/gradlew in job.sh).
sudo install -d -o "$(id -u)" -g "$(id -g)" /b
owner_of() {
  stat -c '%u:%g' "$1" 2>/dev/null || stat -f '%u:%g' "$1" 2>/dev/null || echo ""
}
talos_ci_root="${TALOS_CI_CACHE_DIR:-/opt/talos-ci}"
my_ug="$(id -u):$(id -g)"
if [ -d "$talos_ci_root/bazelisk" ] && [ "$(owner_of "$talos_ci_root/bazelisk")" != "$my_ug" ]; then
  sudo chown -R "$my_ug" "$talos_ci_root/bazelisk"
fi
needs_gradle="${TALOS_CI_NEEDS_GRADLE:-auto}"
if [ "$needs_gradle" = "auto" ]; then
  if grep -qE '(^|[^[:alnum:]_])(gradlew|gradle)([^[:alnum:]_]|$)' ~/ci-payload/job.sh; then
    needs_gradle=1
  else
    needs_gradle=0
  fi
fi
if [ "$needs_gradle" = "1" ] && [ -d "$talos_ci_root/gradle" ] && [ "$(owner_of "$talos_ci_root/gradle")" != "$my_ug" ]; then
  sudo chown -R "$my_ug" "$talos_ci_root/gradle"
fi
export BAZELISK_HOME="$talos_ci_root/bazelisk"
export GRADLE_USER_HOME="$talos_ci_root/gradle"
export JAVA_HOME=/usr/lib/jvm/java-17-openjdk-amd64
export RUNNER_TEMP=/tmp/ci-temp
export ARTIFACTS_DIR="${ARTIFACT_REMOTE_DIR:-/tmp/ci-artifacts}"
mkdir -p "$ARTIFACTS_DIR"

# Re-assert kernel settings in case image sysctl was overridden.
sudo sysctl -qw vm.mmap_rnd_bits=28 kernel.apparmor_restrict_unprivileged_userns=0 || true

# Point every Bazel workspace on this VM at the private bazel-remote cache.
cat > ~/.bazelrc <<EOF
startup --output_user_root=/b
build --remote_cache=grpc://${CACHE_IP}:9092
build --disk_cache=
build --remote_cache_compression
build --remote_timeout=60
build --remote_upload_local_results=${CACHE_UPLOAD}
EOF

# Unpack exact git history into ~/work (supports both full bundles and shallow clones).
unpack_git_repo() {
  local dst="$1" sha="$2" mode="$3" prefix="$4"
  git init -q -- "$dst"
  if [ "$mode" = "bundle" ]; then
    git -C "$dst" fetch -q "${prefix}.bundle" HEAD
    if git -C "$dst" ls-remote "${prefix}.bundle" 'refs/talos-ci/*' | grep -q .; then
      git -C "$dst" fetch -q "${prefix}.bundle" 'refs/talos-ci/*:refs/talos-ci/*'
    fi
    git -C "$dst" checkout -q --detach "$sha"
  else
    tar xf "${prefix}.shallow.tar" -C "$dst/.git"
    git -C "$dst" checkout -f -q --detach "$sha"
  fi
}

unpack_git_repo ~/work "$HEAD_SHA" "$REPO_PACK_MODE" ~/ci-payload/repo
cd ~/work
if [ -s ~/ci-payload/submodules.txt ]; then
  while IFS= read -r -d '' sub_path \
     && IFS= read -r -d '' sub_sha \
     && IFS= read -r -d '' sub_mode \
     && IFS= read -r -d '' sub_name; do
    [ -n "$sub_path" ] || continue
    rm -rf -- "$sub_path"
    unpack_git_repo "$sub_path" "$sub_sha" "$sub_mode" "$HOME/ci-payload/$sub_name"
  done < ~/ci-payload/submodules.txt
fi
if [ -s ~/ci-payload/extra_repos.txt ]; then
  rm -rf ~/extra-repos
  mkdir -p ~/extra-repos
  while IFS= read -r -d '' extra_name \
     && IFS= read -r -d '' extra_sha \
     && IFS= read -r -d '' extra_mode \
     && IFS= read -r -d '' extra_prefix; do
    [ -n "$extra_name" ] || continue
    extra_dst="$HOME/extra-repos/$extra_name"
    unpack_git_repo "$extra_dst" "$extra_sha" "$extra_mode" "$HOME/ci-payload/$extra_prefix"
    if [ -s "$HOME/ci-payload/${extra_prefix}_submodules.txt" ]; then
      while IFS= read -r -d '' sub_path \
         && IFS= read -r -d '' sub_sha \
         && IFS= read -r -d '' sub_mode \
         && IFS= read -r -d '' sub_name; do
        [ -n "$sub_path" ] || continue
        rm -rf -- "$extra_dst/$sub_path"
        unpack_git_repo "$extra_dst/$sub_path" "$sub_sha" "$sub_mode" "$HOME/ci-payload/$sub_name"
      done < "$HOME/ci-payload/${extra_prefix}_submodules.txt"
    fi
  done < ~/ci-payload/extra_repos.txt
fi
rm -f ~/ci-payload/*.bundle ~/ci-payload/*.shallow.tar

bash -euo pipefail ~/ci-payload/job.sh
REMOTE

# 5. Fetch artifacts if requested (on failure, or always when --fetch-artifacts-always).
if [ -n "$ARTIFACT_REMOTE_DIR" ] && [ -n "$ARTIFACT_LOCAL_DIR" ] && \
   { [ "$job_rc" -ne 0 ] || [ "$FETCH_ARTIFACTS_ALWAYS" = "true" ]; }; then
  mkdir -p "$ARTIFACT_LOCAL_DIR"
  if gcloud compute ssh "$VM_NAME" --project="$PROJECT_ID" --zone="$CREATED_ZONE" \
       --tunnel-through-iap --command="
         if [ -d $(printf '%q' "$ARTIFACT_REMOTE_DIR") ] && [ -n \"\$(ls -A $(printf '%q' "$ARTIFACT_REMOTE_DIR") 2>/dev/null)\" ]; then
           tar czf ~/ci-artifacts.tar.gz -C $(printf '%q' "$ARTIFACT_REMOTE_DIR") .
         else
           exit 42
         fi" 2>/dev/null; then
    if scp_with_retry "$VM_NAME":ci-artifacts.tar.gz "$WORK_TMP/ci-artifacts.tar.gz" \
         --project="$PROJECT_ID" --zone="$CREATED_ZONE" --tunnel-through-iap --quiet; then
      tar xzf "$WORK_TMP/ci-artifacts.tar.gz" -C "$ARTIFACT_LOCAL_DIR"
    else
      echo "::warning::gcp-spot-run: failed to download remote artifacts after $SCP_MAX_ATTEMPTS attempt(s)" >&2
    fi
  else
    echo "gcp-spot-run: no remote artifacts to download (VM may be gone or directory empty)"
  fi
fi

exit "$job_rc"
