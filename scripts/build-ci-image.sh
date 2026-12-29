#!/usr/bin/env bash
# Builds the pre-baked Ubuntu 24.04 Linux CI image (family: talos-ci-linux) in
# Google Cloud so Spot CI VMs boot straight into Bazel, clang-18, buildifier,
# Chrome, Node/pnpm, JDK 17 and the GradleRIO RoboRIO toolchain with zero
# apt-get or toolchain downloads per run.
#
#   scripts/build-ci-image.sh            # print the commands (dry run)
#   PROJECT_ID=my-project scripts/build-ci-image.sh --apply
#
# Creates a temporary builder VM, provisions it over IAP SSH, stops it,
# snapshots its disk into a Compute Engine image in family $CI_IMAGE_FAMILY,
# and deletes the builder VM (via trap even on failure).
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
cd "$SCRIPT_DIR"
# shellcheck source=scripts/gcp-cicd.env.sh
. ./gcp-cicd.env.sh

P=(--project="$PROJECT_ID")
STAMP="$(date -u +%Y%m%d-%H%M%S)"
BUILDER_VM="talos-ci-image-builder-${STAMP}"
IMAGE_NAME="${CI_IMAGE_FAMILY}-${STAMP}"
BUILDER_MACHINE="${BUILDER_MACHINE:-c2d-standard-8}"
BUILDER_DISK_GB="${BUILDER_DISK_GB:-50}"

eval "$(grep -E '^(BAZELISK_VERSION|BAZELISK_SHA256_amd64|BUILDIFIER_VERSION|BUILDIFIER_SHA256_amd64|PNPM_VERSION|NODE_MAJOR) =' "$REPO_ROOT/tools/setup.py" | sed 's/ = /=/')"
GCC_MAJOR="$(sed -n 's/^SYSTEMCORE_GCC_MAJOR = "\([0-9]*\)"$/\1/p' "$REPO_ROOT/talOS/build/toolchains/systemcore/versions.bzl")"
[ -n "$GCC_MAJOR" ] || { echo "error: no SYSTEMCORE_GCC_MAJOR in versions.bzl" >&2; exit 1; }
BAZEL_VERSION="$(tr -d '[:space:]' < "$REPO_ROOT/.bazelversion")"

if [ "$APPLY" = 0 ]; then
  echo "# Would build image $IMAGE_NAME (family $CI_IMAGE_FAMILY) in $PROJECT_ID/$ZONE"
  echo "# Tools baked: Bazelisk $BAZELISK_VERSION (Bazel $BAZEL_VERSION), buildifier $BUILDIFIER_VERSION, GCC $GCC_MAJOR, Node $NODE_MAJOR, pnpm $PNPM_VERSION, clang-format-18, clang-tidy-18, google-chrome-stable, openjdk-17-jdk, GradleRIO RoboRIO toolchain"
  run gcloud compute instances create "$BUILDER_VM" "${P[@]}" --zone="$ZONE" \
    --machine-type="$BUILDER_MACHINE" \
    --image-family=ubuntu-2404-lts-amd64 --image-project=ubuntu-os-cloud \
    --boot-disk-size="${BUILDER_DISK_GB}GB" --boot-disk-type=pd-balanced \
    --network-interface="subnet=$SUBNET,no-address" \
    --tags="$BUILD_TAG" \
    --service-account="$(sa_email "$BUILD_SA")" --scopes=logging-write \
    --metadata=enable-oslogin=TRUE \
    --labels=purpose=ci-image-builder
  echo "# ... provision tools, warm GradleRIO + Bazel $BAZEL_VERSION, stop VM ..."
  run gcloud compute images create "$IMAGE_NAME" "${P[@]}" \
    --family="$CI_IMAGE_FAMILY" \
    --source-disk="$BUILDER_VM" --source-disk-zone="$ZONE" \
    --storage-location="$REGION" \
    --description="talOS pre-baked Linux CI image (Bazel $BAZEL_VERSION, GCC $GCC_MAJOR, clang-18, Chrome, JDK 17, GradleRIO)"
  run gcloud compute instances delete "$BUILDER_VM" "${P[@]}" --zone="$ZONE" --quiet
  exit 0
fi

TMPDIR_WORK="$(mktemp -d)"
cleanup() {
  rm -rf "$TMPDIR_WORK"
  if gcloud compute instances describe "$BUILDER_VM" "${P[@]}" --zone="$ZONE" >/dev/null 2>&1; then
    echo "# Cleaning up builder VM $BUILDER_VM..."
    gcloud compute instances delete "$BUILDER_VM" "${P[@]}" --zone="$ZONE" --quiet || true
  fi
}
trap 'exit 130' INT
trap 'exit 143' TERM
trap 'exit 129' HUP
trap cleanup EXIT

echo "# Creating builder VM $BUILDER_VM ($BUILDER_MACHINE, ${BUILDER_DISK_GB}GB) in $ZONE..."
gcloud compute instances create "$BUILDER_VM" "${P[@]}" --zone="$ZONE" \
  --machine-type="$BUILDER_MACHINE" \
  --image-family=ubuntu-2404-lts-amd64 --image-project=ubuntu-os-cloud \
  --boot-disk-size="${BUILDER_DISK_GB}GB" --boot-disk-type=pd-balanced \
  --network-interface="subnet=$SUBNET,no-address" \
  --tags="$BUILD_TAG" \
  --service-account="$(sa_email "$BUILD_SA")" --scopes=logging-write \
  --metadata=enable-oslogin=TRUE \
  --labels=purpose=ci-image-builder

echo "# Waiting for IAP SSH on $BUILDER_VM..."
ssh_ready=0
for attempt in $(seq 1 36); do
  if gcloud compute ssh "$BUILDER_VM" "${P[@]}" --zone="$ZONE" \
       --tunnel-through-iap --command=true 2>/dev/null; then
    ssh_ready=1
    break
  fi
  echo "waiting for SSH ($attempt/36)"
  sleep 5
done
[ "$ssh_ready" = 1 ] || { echo "error: builder VM never accepted SSH" >&2; exit 1; }

echo "# Packing .bazelversion for Bazelisk warm-up..."
tar czf "$TMPDIR_WORK/bazel-seed.tar.gz" -C "$REPO_ROOT" .bazelversion
gcloud compute scp "$TMPDIR_WORK/bazel-seed.tar.gz" "$BUILDER_VM":bazel-seed.tar.gz \
  "${P[@]}" --zone="$ZONE" --tunnel-through-iap

echo "# Provisioning $BUILDER_VM..."
gcloud compute ssh "$BUILDER_VM" "${P[@]}" --zone="$ZONE" --tunnel-through-iap \
  --command="BAZELISK_VERSION=$BAZELISK_VERSION BAZELISK_SHA256=$BAZELISK_SHA256_amd64 BUILDIFIER_VERSION=$BUILDIFIER_VERSION BUILDIFIER_SHA256=$BUILDIFIER_SHA256_amd64 PNPM_VERSION=$PNPM_VERSION NODE_MAJOR=$NODE_MAJOR BAZEL_VERSION=$BAZEL_VERSION GCC_MAJOR=$GCC_MAJOR bash -s" <<'REMOTE'
set -euo pipefail
export DEBIAN_FRONTEND=noninteractive

echo "==> Base packages, GCC ${GCC_MAJOR}, clang-18"
sudo apt-get update -qq
sudo apt-get install -y -qq \
  build-essential "gcc-${GCC_MAJOR}" "g++-${GCC_MAJOR}" git curl ca-certificates gnupg unzip zip xz-utils \
  python3 python3-pip python3-venv python3-yaml \
  clang-format-18 clang-tidy-18 \
  procps iproute2
"g++-${GCC_MAJOR}" --version

echo "==> Google Chrome (for TALOS_REQUIRE_BROWSER=1 //studio:drive_browser_test)"
curl -fsSL --retry 3 https://dl.google.com/linux/linux_signing_key.pub \
  | sudo gpg --dearmor -o /usr/share/keyrings/google-chrome.gpg
echo "deb [arch=amd64 signed-by=/usr/share/keyrings/google-chrome.gpg] https://dl.google.com/linux/chrome/deb/ stable main" \
  | sudo tee /etc/apt/sources.list.d/google-chrome.list >/dev/null
sudo apt-get update -qq
sudo apt-get install -y -qq google-chrome-stable
google-chrome --version

echo "==> Node.js ${NODE_MAJOR} + pnpm ${PNPM_VERSION}"
curl -fsSL --retry 3 "https://deb.nodesource.com/setup_${NODE_MAJOR}.x" | sudo -E bash -
sudo apt-get install -y -qq nodejs
sudo corepack enable
sudo corepack prepare "pnpm@${PNPM_VERSION}" --activate
node --version
pnpm --version

echo "==> Bazelisk ${BAZELISK_VERSION} + Buildifier ${BUILDIFIER_VERSION} (SHA-256 verified)"
curl -fsSL --retry 3 -o /tmp/bazelisk \
  "https://github.com/bazelbuild/bazelisk/releases/download/${BAZELISK_VERSION}/bazelisk-linux-amd64"
echo "${BAZELISK_SHA256}  /tmp/bazelisk" | sha256sum -c -
sudo install -m 0755 /tmp/bazelisk /usr/local/bin/bazel
rm -f /tmp/bazelisk

curl -fsSL --retry 3 -o /tmp/buildifier \
  "https://github.com/bazelbuild/buildtools/releases/download/v${BUILDIFIER_VERSION}/buildifier-linux-amd64"
echo "${BUILDIFIER_SHA256}  /tmp/buildifier" | sha256sum -c -
sudo install -m 0755 /tmp/buildifier /usr/local/bin/buildifier
rm -f /tmp/buildifier
buildifier --version

echo "==> Persistent sysctl (TSan mmap_rnd_bits + unprivileged userns) and /b"
sudo tee /etc/sysctl.d/99-talos-ci.conf >/dev/null <<'SYSCTL'
vm.mmap_rnd_bits = 28
kernel.apparmor_restrict_unprivileged_userns = 0
SYSCTL
sudo sysctl --system >/dev/null
sudo install -d -m 1777 /b

echo "==> Pre-warm Bazel ${BAZEL_VERSION} binary into /opt/talos-ci/bazelisk"
sudo install -d -m 0755 -o "$(id -u)" -g "$(id -g)" /opt/talos-ci /opt/talos-ci/bazelisk
mkdir -p /tmp/warm
tar xzf ~/bazel-seed.tar.gz -C /tmp/warm
(cd /tmp/warm && BAZELISK_HOME=/opt/talos-ci/bazelisk bazel --version)

echo "==> Make /opt/talos-ci readable/usable by any OS Login user and clean temp files"
sudo chmod -R a+rX /opt/talos-ci
rm -rf /tmp/warm ~/bazel-seed.tar.gz ~/.cache "/tmp/hsperfdata_$(id -un)"
sudo apt-get clean
sudo rm -rf /var/lib/apt/lists/*
echo "==> Provisioning complete!"
REMOTE

echo "# Stopping builder VM $BUILDER_VM..."
gcloud compute instances stop "$BUILDER_VM" "${P[@]}" --zone="$ZONE" --quiet

echo "# Creating Compute Engine image $IMAGE_NAME (family: $CI_IMAGE_FAMILY)..."
gcloud compute images create "$IMAGE_NAME" "${P[@]}" \
  --family="$CI_IMAGE_FAMILY" \
  --source-disk="$BUILDER_VM" --source-disk-zone="$ZONE" \
  --storage-location="$REGION" \
  --description="talOS pre-baked Linux CI image (Bazel $BAZEL_VERSION, GCC $GCC_MAJOR, clang-18, Chrome, JDK 17, GradleRIO)"

echo "# Done! Image $IMAGE_NAME is live in family $CI_IMAGE_FAMILY."
