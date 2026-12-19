#!/usr/bin/env bash
# Workload Identity Federation for GitHub Actions: lets workflows of
# GITHUB_REPO and GITHUB_EXTRA_REPOS (excluding pull_request_target), and no
# other repository, act as the github-ci service account with no stored key.
#
#   scripts/setup-gcp-wif.sh            # print the commands
#   PROJECT_ID=... GITHUB_EXTRA_REPOS="owner/robot-repo" scripts/setup-gcp-wif.sh --apply
#   PROJECT_ID=... scripts/setup-gcp-wif.sh --apply --narrow
#
# Each --apply run sets the provider to exactly GITHUB_REPO and
# GITHUB_EXTRA_REPOS. A run that would drop a repository the provider admits,
# or replace a condition this script did not write, is refused unless given
# --narrow. Dropping repositories from a condition this script wrote also
# removes each one's workloadIdentityUser binding on the github-ci service
# account; replacing a condition it did not write leaves that account's
# bindings as they are. A provider gcloud cannot read, for any reason but its
# absence, stops the run before anything changes. To add a repository, pass
# every repository already admitted plus the new one in GITHUB_EXTRA_REPOS.
#
# Run scripts/setup-gcp-cicd.sh first (it creates the build VM's service
# account). Free of charge; it only changes IAM.
set -euo pipefail
cd "$(dirname "$0")"
NARROW=0
args=()
for arg in "$@"; do
  case "$arg" in
    --narrow) NARROW=1 ;;
    *) args+=("$arg") ;;
  esac
done
set -- "${args[@]+"${args[@]}"}"
GCP_ENV_USAGE='[--apply] [--narrow]'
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
# The provider's attribute condition admitting exactly the given repositories.
condition_for() {
  local cond="assertion.repository == '$1'"
  shift
  local r
  for r in "$@"; do
    cond="$cond || assertion.repository == '$r'"
  done
  printf '%s' "($cond) && assertion.event_name != 'pull_request_target'"
}
ATTR_COND="$(condition_for "${REPOS[@]}")"

contains() {
  local needle="$1" item
  shift
  for item in "$@"; do
    [ "$item" = "$needle" ] && return 0
  done
  return 1
}

# Under --apply, read the live provider's condition before changing anything,
# so a rerun cannot silently drop a repository it admits.
[[ "$CACHE_VM" =~ ^[A-Za-z0-9-]+$ ]] || {
  echo "setup-gcp-wif: invalid CACHE_VM name: '$CACHE_VM'" >&2
  exit 2
}
SPOT_VM_ROLE="${SPOT_VM_ROLE:-talosCiSpotVm}"
[[ "$SPOT_VM_ROLE" =~ ^[A-Za-z0-9_.]+$ ]] || {
  echo "setup-gcp-wif: invalid SPOT_VM_ROLE name: '$SPOT_VM_ROLE'" >&2
  exit 2
}
PROVIDER_EXISTS=0
DROPPED=()
if [ "$APPLY" = 1 ]; then
  describe_err="$(mktemp)"
  if LIVE_COND="$(gcloud iam workload-identity-pools providers describe "$WIF_PROVIDER" "${P[@]}" \
      --location=global --workload-identity-pool="$WIF_POOL" \
      --format='value(attributeCondition)' 2>"$describe_err")"; then
    PROVIDER_EXISTS=1
  elif ! grep -q 'NOT_FOUND' "$describe_err"; then
    # Only NOT_FOUND (no such provider, or no such pool) means a first setup.
    # A refused or failed read says nothing about what the provider admits.
    {
      echo "setup-gcp-wif: could not read provider $WIF_PROVIDER; nothing was changed. gcloud said:"
      cat "$describe_err"
    } >&2
    rm -f "$describe_err"
    exit 1
  fi
  rm -f "$describe_err"
fi
if [ "$PROVIDER_EXISTS" = 1 ]; then
  admitted=()
  rest="$LIVE_COND"
  slug_re="assertion\.repository == '([A-Za-z0-9._-]+/[A-Za-z0-9._-]+)'"
  while [[ $rest =~ $slug_re ]]; do
    admitted+=("${BASH_REMATCH[1]}")
    rest="${rest#*"${BASH_REMATCH[0]}"}"
  done
  readable=0
  if [ "${#admitted[@]}" -gt 0 ]; then
    if [ "$LIVE_COND" = "$(condition_for "${admitted[@]}")" ]; then
      readable=1
    elif [ "${#admitted[@]}" = 1 ] && [ "$LIVE_COND" = "assertion.repository == '${admitted[0]}'" ]; then
      readable=1
    fi
  fi
  if [ "$readable" = 0 ]; then
    if [ "$NARROW" = 0 ]; then
      {
        echo "setup-gcp-wif: provider $WIF_PROVIDER's attribute condition was not written by this script,"
        echo "so it cannot tell which repositories the provider admits. Its condition:"
        echo "  $LIVE_COND"
        echo "Rerun with --narrow to replace it with: ${REPOS[*]}"
      } >&2
      exit 1
    fi
    {
      echo "setup-gcp-wif: --narrow replaces a condition this script did not write:"
      echo "  $LIVE_COND"
      echo "The github-ci service account's bindings for whatever it admitted were not reviewed."
    } >&2
  else
    for r in "${admitted[@]}"; do
      if ! contains "$r" "${REPOS[@]}" && ! contains "$r" "${DROPPED[@]+"${DROPPED[@]}"}"; then
        DROPPED+=("$r")
      fi
    done
    if [ "${#DROPPED[@]}" -gt 0 ]; then
      if [ "$NARROW" = 0 ]; then
        keep=("${REPOS[@]:1}" "${DROPPED[@]}")
        {
          echo "setup-gcp-wif: provider $WIF_PROVIDER admits repositories this run would drop:"
          for r in "${DROPPED[@]}"; do echo "  $r"; done
          echo "To keep them, rerun with GITHUB_EXTRA_REPOS=\"${keep[*]}\"."
          echo "To remove them and their service account binding, rerun with --narrow."
        } >&2
        exit 1
      fi
      for r in "${DROPPED[@]}"; do echo "# narrowing: removing $r"; done
    fi
  fi
fi

echo "# --- Pool and OIDC provider, restricted to: ${REPOS[*]}"
if [ "$APPLY" != 1 ]; then
  echo "# With --apply an existing provider is updated to exactly this list; dropping a repository it admits needs --narrow."
fi
ensure gcloud iam workload-identity-pools describe "$WIF_POOL" "${P[@]}" --location=global -- \
  gcloud iam workload-identity-pools create "$WIF_POOL" "${P[@]}" --location=global \
    --display-name="GitHub Actions"
# The condition is what keeps every other repository on GitHub out: without
# it any repository's token is accepted by the provider.
if [ "$PROVIDER_EXISTS" = 1 ]; then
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
# --narrow: the dropped repositories lose their binding as well as the
# provider's admission. gcloud fails when the binding is already absent.
REMOVE_FAILED=0
for r in "${DROPPED[@]+"${DROPPED[@]}"}"; do
  if ! run gcloud iam service-accounts remove-iam-policy-binding "$(sa_email "$GITHUB_SA")" "${P[@]}" \
      --role=roles/iam.workloadIdentityUser \
      --member="principalSet://iam.googleapis.com/$POOL_PATH/attribute.repository/$r"; then
    echo "setup-gcp-wif: the workloadIdentityUser binding of $r on $(sa_email "$GITHUB_SA") was not removed" >&2
    REMOVE_FAILED=1
  fi
done

echo "# --- What it may do: least-privilege Spot VMs (talos-* only, excluding $CACHE_VM) and IAP SSH"
# Replace broad project-wide compute.instanceAdmin.v1 and unconditional OS Login /
# IAP bindings with a minimal custom role plus CEL IAM conditions so non-Instance
# creation/lookup calls (disks, subnetworks, images, zones, instances.list) work
# while instance/disk lifecycle and SSH/IAP target only talos-* VMs and never
# $CACHE_VM (REQ-OPS-57).
SPOT_VM_PERMS_CSV="compute.disks.create,compute.disks.delete,compute.disks.get,compute.disks.list,compute.disks.setLabels,compute.disks.use,compute.images.get,compute.images.getFromFamily,compute.images.list,compute.images.useReadOnly,compute.instances.create,compute.instances.delete,compute.instances.get,compute.instances.list,compute.instances.setLabels,compute.instances.setMetadata,compute.instances.setServiceAccount,compute.instances.setTags,compute.machineTypes.get,compute.machineTypes.list,compute.projects.get,compute.subnetworks.get,compute.subnetworks.list,compute.subnetworks.use,compute.zoneOperations.get,compute.zoneOperations.list,compute.zones.get,compute.zones.list"
SPOT_VM_ROLE_NAME="projects/$PROJECT_ID/roles/$SPOT_VM_ROLE"
ROLE_EXISTS=0
if [ "$APPLY" = 1 ]; then
  role_err="$(mktemp)"
  if gcloud iam roles describe "$SPOT_VM_ROLE" "${P[@]}" >/dev/null 2>"$role_err"; then
    ROLE_EXISTS=1
  elif ! grep -q 'NOT_FOUND' "$role_err"; then
    {
      echo "setup-gcp-wif: could not read custom role $SPOT_VM_ROLE; nothing was changed. gcloud said:"
      cat "$role_err"
    } >&2
    rm -f "$role_err"
    exit 1
  fi
  rm -f "$role_err"
fi
if [ "$ROLE_EXISTS" = 1 ]; then
  run gcloud iam roles update "$SPOT_VM_ROLE" "${P[@]}" \
    --stage=GA \
    --description="Least-privilege Spot VM lifecycle role for talOS CI" \
    --permissions="$SPOT_VM_PERMS_CSV" --quiet
else
  run gcloud iam roles create "$SPOT_VM_ROLE" "${P[@]}" \
    --title="talOS CI Spot VM" \
    --stage=GA \
    --description="Least-privilege Spot VM lifecycle role for talOS CI" \
    --permissions="$SPOT_VM_PERMS_CSV" --quiet
fi

SPOT_VM_COND="(resource.type != 'compute.googleapis.com/Instance' || (resource.name.extract('/instances/{name}').startsWith('talos-') && !resource.name.endsWith('/instances/$CACHE_VM'))) && (resource.type != 'compute.googleapis.com/Disk' || (resource.name.extract('/disks/{name}').startsWith('talos-') && !resource.name.endsWith('/disks/$CACHE_VM')))"
IAP_TUNNEL_COND="resource.type != 'iap.googleapis.com/TunnelInstance' || (resource.name.extract('/instances/{name}').startsWith('talos-') && !resource.name.endsWith('/instances/$CACHE_VM'))"
OS_LOGIN_COND="resource.type != 'compute.googleapis.com/Instance' || (resource.name.extract('/instances/{name}').startsWith('talos-') && !resource.name.endsWith('/instances/$CACHE_VM'))"

GITHUB_SA_MEMBER="serviceAccount:$(sa_email "$GITHUB_SA")"
run gcloud projects add-iam-policy-binding "$PROJECT_ID" \
  --condition="expression=$SPOT_VM_COND,title=talos-spot-vm-scoped,description=Scope Spot VM and disk operations to talos-* excluding $CACHE_VM" \
  --member="$GITHUB_SA_MEMBER" --role="$SPOT_VM_ROLE_NAME"
run gcloud projects add-iam-policy-binding "$PROJECT_ID" \
  --condition="expression=$IAP_TUNNEL_COND,title=talos-iap-scoped,description=Scope IAP SSH tunnels to talos-* excluding $CACHE_VM" \
  --member="$GITHUB_SA_MEMBER" --role=roles/iap.tunnelResourceAccessor
run gcloud projects add-iam-policy-binding "$PROJECT_ID" \
  --condition="expression=$OS_LOGIN_COND,title=talos-oslogin-scoped,description=Scope OS Admin Login to talos-* excluding $CACHE_VM" \
  --member="$GITHUB_SA_MEMBER" --role=roles/compute.osAdminLogin

if [ "$APPLY" = 1 ]; then
  policy_json="$(gcloud projects get-iam-policy "$PROJECT_ID" --format=json)"
  if [ -n "$policy_json" ]; then
    legacy_removals="$(POLICY_JSON="$policy_json" python3 - "$GITHUB_SA_MEMBER" <<'PY'
import json, os, sys
member = sys.argv[1]
policy = json.loads(os.environ["POLICY_JSON"])
out = []
for b in policy.get("bindings", []):
    if member not in b.get("members", []):
        continue
    role = b.get("role", "")
    cond = b.get("condition")
    if role == "roles/compute.instanceAdmin.v1":
        out.append((role, "all" if cond else "none"))
    elif role in ("roles/compute.osAdminLogin", "roles/iap.tunnelResourceAccessor") and not cond:
        out.append((role, "none"))
for role, mode in out:
    print(f"{role}\t{mode}")
PY
)"
    while IFS=$'\t' read -r legacy_role legacy_mode; do
      [ -n "$legacy_role" ] || continue
      echo "setup-gcp-wif: warning: removing legacy broad binding $legacy_role ($legacy_mode) for $GITHUB_SA_MEMBER" >&2
      if [ "$legacy_mode" = "all" ]; then
        if ! run gcloud projects remove-iam-policy-binding "$PROJECT_ID" \
            --all --member="$GITHUB_SA_MEMBER" --role="$legacy_role"; then
          echo "setup-gcp-wif: failed to remove legacy binding $legacy_role for $GITHUB_SA_MEMBER" >&2
          REMOVE_FAILED=1
        fi
      else
        if ! run gcloud projects remove-iam-policy-binding "$PROJECT_ID" \
            --condition=None --member="$GITHUB_SA_MEMBER" --role="$legacy_role"; then
          echo "setup-gcp-wif: failed to remove legacy binding $legacy_role for $GITHUB_SA_MEMBER" >&2
          REMOVE_FAILED=1
        fi
      fi
    done <<< "$legacy_removals"
  fi
else
  echo "# Note: --apply also removes any legacy roles/compute.instanceAdmin.v1 or unconditional OS Login/IAP bindings on $GITHUB_SA_MEMBER."
fi
# Needed to start a VM that runs as the build service account, and only that one.
run gcloud iam service-accounts add-iam-policy-binding "$(sa_email "$BUILD_SA")" "${P[@]}" \
  --role=roles/iam.serviceAccountUser \
  --member="$GITHUB_SA_MEMBER"

echo "# --- Repository variables for GCP Spot CI (not secrets: none grants access by itself)"
for r in "${REPOS[@]}"; do
  cat <<EOF
#   gh variable set GCP_PROJECT_ID --repo $r --body '$PROJECT_ID'
#   gh variable set GCP_WIF_PROVIDER --repo $r --body '$POOL_PATH/providers/$WIF_PROVIDER'
#   gh variable set GCP_CI_SERVICE_ACCOUNT --repo $r --body '$(sa_email "$GITHUB_SA")'
EOF
done
if [ "$REMOVE_FAILED" = 1 ]; then
  exit 1
fi
