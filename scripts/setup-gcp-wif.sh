#!/usr/bin/env bash
# Workload Identity Federation for GitHub Actions: lets workflows of
# GITHUB_REPO and GITHUB_EXTRA_REPOS (excluding pull_request_target), and no
# other repository, act as the github-ci service account with no stored key.
#
#   scripts/setup-gcp-wif.sh            # print the commands
#   PROJECT_ID=... GITHUB_EXTRA_REPOS="owner/robot-repo" scripts/setup-gcp-wif.sh --apply
#
# Run scripts/setup-gcp-cicd.sh first (it creates the build VM's service
# account). Free of charge; it only changes IAM.
set -euo pipefail
cd "$(dirname "$0")"
# shellcheck source=scripts/gcp-cicd.env.sh
. ./gcp-cicd.env.sh

P=(--project="$PROJECT_ID")
if [ "$APPLY" = 1 ]; then
  PROJECT_NUMBER="$(gcloud projects describe "$PROJECT_ID" --format='value(projectNumber)')"
else
  PROJECT_NUMBER="<PROJECT_NUMBER>"
fi
POOL_PATH="projects/$PROJECT_NUMBER/locations/global/workloadIdentityPools/$WIF_POOL"

# Build the exact allowlist of authorized repositories (primary + extra).
REPOS=("$GITHUB_REPO")
if [ -n "$GITHUB_EXTRA_REPOS" ]; then
  # Split on whitespace without pathname expansion (no globbing of e.g. org/*).
  while IFS= read -r line; do
    extra_repos=()
    read -r -a extra_repos <<< "$line"
    for extra in "${extra_repos[@]+"${extra_repos[@]}"}"; do
      REPOS+=("$extra")
    done
  done <<< "$GITHUB_EXTRA_REPOS"
fi
for r in "${REPOS[@]}"; do
  if [[ ! "$r" =~ ^[A-Za-z0-9._-]+/[A-Za-z0-9._-]+$ ]]; then
    echo "setup-gcp-wif: invalid repository slug: '$r' (expected owner/repo)" >&2
    exit 2
  fi
done
COND_PARTS=()
for r in "${REPOS[@]}"; do
  COND_PARTS+=("assertion.repository == '$r'")
done
ATTR_COND="${COND_PARTS[0]}"
for ((i = 1; i < ${#COND_PARTS[@]}; i++)); do
  ATTR_COND="$ATTR_COND || ${COND_PARTS[$i]}"
done
ATTR_COND="($ATTR_COND) && assertion.event_name != 'pull_request_target'"

echo "# --- Pool and OIDC provider, restricted to: ${REPOS[*]}"
ensure gcloud iam workload-identity-pools describe "$WIF_POOL" "${P[@]}" --location=global -- \
  gcloud iam workload-identity-pools create "$WIF_POOL" "${P[@]}" --location=global \
    --display-name="GitHub Actions"
# The condition is what keeps every other repository on GitHub out: without
# it any repository's token is accepted by the provider.
if [ "$APPLY" = 1 ] && gcloud iam workload-identity-pools providers describe "$WIF_PROVIDER" "${P[@]}" \
    --location=global --workload-identity-pool="$WIF_POOL" >/dev/null 2>&1; then
  run gcloud iam workload-identity-pools providers update-oidc "$WIF_PROVIDER" "${P[@]}" \
    --location=global --workload-identity-pool="$WIF_POOL" \
    --attribute-mapping="google.subject=assertion.sub,attribute.repository=assertion.repository,attribute.ref=assertion.ref" \
    --attribute-condition="$ATTR_COND"
else
  run gcloud iam workload-identity-pools providers create-oidc "$WIF_PROVIDER" "${P[@]}" \
    --location=global --workload-identity-pool="$WIF_POOL" \
    --issuer-uri=https://token.actions.githubusercontent.com \
    --attribute-mapping="google.subject=assertion.sub,attribute.repository=assertion.repository,attribute.ref=assertion.ref" \
    --attribute-condition="$ATTR_COND"
fi

echo "# --- The service account GitHub Actions impersonates"
ensure gcloud iam service-accounts describe "$(sa_email "$GITHUB_SA")" "${P[@]}" -- \
  gcloud iam service-accounts create "$GITHUB_SA" "${P[@]}" \
    --display-name="GitHub Actions CI"
for r in "${REPOS[@]}"; do
  run gcloud iam service-accounts add-iam-policy-binding "$(sa_email "$GITHUB_SA")" "${P[@]}" \
    --role=roles/iam.workloadIdentityUser \
    --member="principalSet://iam.googleapis.com/$POOL_PATH/attribute.repository/$r"
done

echo "# --- What it may do: create and delete build VMs, and SSH to them through IAP"
# Project-wide Compute roles: it could also stop or delete the cache VM. A
# custom role limited to instances create/delete/get and setMetadata is the
# tighter alternative.
for role in roles/compute.instanceAdmin.v1 roles/iap.tunnelResourceAccessor \
            roles/compute.osAdminLogin; do
  run gcloud projects add-iam-policy-binding "$PROJECT_ID" --condition=None \
    --member="serviceAccount:$(sa_email "$GITHUB_SA")" --role="$role"
done
# Needed to start a VM that runs as the build service account, and only that one.
run gcloud iam service-accounts add-iam-policy-binding "$(sa_email "$BUILD_SA")" "${P[@]}" \
  --role=roles/iam.serviceAccountUser \
  --member="serviceAccount:$(sa_email "$GITHUB_SA")"

echo "# --- Repository variables for GCP Spot CI (not secrets: none grants access by itself)"
for r in "${REPOS[@]}"; do
  cat <<EOF
#   gh variable set GCP_PROJECT_ID --repo $r --body '$PROJECT_ID'
#   gh variable set GCP_WIF_PROVIDER --repo $r --body '$POOL_PATH/providers/$WIF_PROVIDER'
#   gh variable set GCP_CI_SERVICE_ACCOUNT --repo $r --body '$(sa_email "$GITHUB_SA")'
EOF
done
