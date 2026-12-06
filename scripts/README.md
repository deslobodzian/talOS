# Google Cloud CI scripts

A Bazel remote cache, a pre-baked Linux CI image (`talos-ci-linux`), and
on-demand Spot build VMs in Google Cloud (`us-east4`), used by default for the
intense Bazel Linux jobs in `.github/workflows/continuous-integration.yaml` and
`.github/workflows/nightly.yaml` (trusted repository pushes, same-repo pull
requests, and manual dispatches; external fork pull requests fall back to
GitHub's hosted `ubuntu-latest` runners with no GCP access), as well as the
manual 16-core workflow `.github/workflows/ci-cd.yml`.

Every setup script prints the `gcloud` commands it would run and changes
nothing until it is given `--apply`. Settings (project, region, zones,
authorized repositories, image family, cache address) are in `gcp-cicd.env.sh`
and can be overridden from the environment.

| Step | Script | Creates | Costs money |
|---|---|---|---|
| 1 | `setup-gcp-cicd.sh` | APIs, the `talos-ci` network with Cloud NAT, firewall rules, the cache bucket (objects deleted 14 days after upload), the Artifact Registry Docker repository, two VM service accounts | Cloud NAT, storage |
| 2 | `create-bazel-cache-vm.sh` | the persistent `e2-medium` Container-Optimized OS VM running `bazel-remote` (`cache-vm-cloud-init.yaml`) | the VM and its disk, until deleted |
| 3 | `setup-gcp-wif.sh` | the Workload Identity pool and provider for `GITHUB_REPO` (`deslobodzian/talOS`) and any repositories passed in `GITHUB_EXTRA_REPOS` (empty by default; a rerun replaces the list, see [Access](#access)), and the `github-ci` service account | no |
| 4 | `build-ci-image.sh` | the pre-baked Ubuntu 24.04 image in family `talos-ci-linux` (Bazelisk + Bazel, buildifier, clang-format-18, clang-tidy-18, Google Chrome, Node 22 + pnpm, JDK 17, pre-warmed GradleRIO RoboRIO toolchain, sysctls) | image storage (~50¢/mo) |

Runtime orchestration lives in `scripts/gcp-spot-run.sh` (invoked by
`.github/actions/gcp-spot-run/action.yml`), which transfers exact git history
(and submodules for dependent robot repositories) via `git bundle`, retries
across `BUILD_ZONES` (`us-east4-a`, `us-east4-b`, `us-east4-c`) on Spot
exhaustion or `CPUS_ALL_REGIONS` quota contention, retries transient
`gcloud compute scp` failures (up to `SCP_MAX_ATTEMPTS`, default 5, waiting
`SCP_RETRY_SLEEP_S`, default 5 s), points `~/.bazelrc` at
`grpc://$CACHE_IP:9092` (uploading only on `main` pushes), downloads failure
artifacts, and guarantees VM deletion via signal traps, a state-file cleanup
step, and GCP `--max-run-duration`.

```sh
scripts/setup-gcp-cicd.sh                       # read the commands
PROJECT_ID=my-project scripts/setup-gcp-cicd.sh --apply
PROJECT_ID=my-project scripts/build-ci-image.sh --apply
```

After step 4, set the three repository variables `setup-gcp-wif.sh` prints on
each authorized repository. Default machine types (`c2d-standard-16` for
`linux`, `c2d-standard-4` for `sanitizers`, `robot-repo`, and nightly
`linux-soak`, `c2d-standard-16` for manual `ci-cd.yml`) fit the project's
`CPUS_ALL_REGIONS` quota (30 vCPUs peak including the cache VM <= 32 vCPUs)
while lightweight and GradleRIO jobs (`changes`, `lint`, `buildifier`,
`clang-format`, `rio-adapter`, `rio-in-the-loop`, `gate`) run on GitHub
`ubuntu-latest`. Machine types can be overridden via repository variables
(`GCP_LINUX_MACHINE_TYPE`, `GCP_SANITIZER_MACHINE_TYPE`,
`GCP_SOAK_MACHINE_TYPE`, `GCP_AUX_MACHINE_TYPE`).

## Access

- No VM has an external address. Outbound traffic goes through Cloud NAT.
- The cache's gRPC port (9092) accepts connections only from VMs tagged
  `ci-build` in the same network. Its HTTP port listens on loopback.
- SSH to either kind of VM goes through Identity-Aware Proxy with OS Login.
- Only the cache VM's service account can read or write the bucket.
- The Workload Identity provider accepts OIDC tokens only from the repositories
  named in `GITHUB_REPO` (`deslobodzian/talOS`) and `GITHUB_EXTRA_REPOS`
  (empty by default; pass space-separated `owner/repo` entries via the
  environment when running `setup-gcp-wif.sh`, e.g.
  `GITHUB_EXTRA_REPOS="owner/robot-repo"`), and rejects `pull_request_target`
  events at the provider boundary. Each `setup-gcp-wif.sh --apply` run sets
  the provider to exactly the repositories given on that run. A rerun that
  would drop a repository the provider admits, or replace a condition the
  script did not write, is refused unless it is given `--narrow`. Dropping
  repositories from a condition the script wrote also removes each one's
  `roles/iam.workloadIdentityUser` binding on the `github-ci` service account;
  replacing a condition it did not write leaves that account's bindings as
  they are. A provider `gcloud` cannot read, for any reason but its absence,
  stops the run before anything changes. To add a repository, pass every
  repository already admitted plus the new one in `GITHUB_EXTRA_REPOS`.
- External fork pull requests never authenticate to GCP and fall back to
  GitHub's hosted `ubuntu-latest` runners; only pushes to `main` (and manual
  `Cloud Build` runs) upload new entries to `bazel-remote`.

## Using the cache

Automated Spot CI VMs write `--remote_cache=grpc://$CACHE_IP:9092`,
`--disk_cache=`, and `--remote_upload_local_results=<true|false>` into
`~/.bazelrc` via `scripts/gcp-spot-run.sh` so both `talOS` and dependent
workspaces (`examples/robot_repo`, `examples/wrist_repo`, and any dependent
robot repository) share the cache. For manual builds on a VM in the `talos-ci` network, pass
`bazel build --config=gcp //...` (`.bazelrc`). You can also trigger a single
16-core Spot lane on demand:

```sh
gh workflow run "Cloud Build" --ref my-branch -f lane=fast   # replay (default), fast, full, asan, tsan
```

Three more lanes check what the CI workflows do not, and take a count:

```sh
gh workflow run "Cloud Build" --ref main -f lane=soak   -f count=8  -f max_minutes=40   # the bench soak, seeds 0 to 7
gh workflow run "Cloud Build" --ref main -f lane=stress -f count=20 -f max_minutes=60   # every test 20 times, cores loaded
gh workflow run "Cloud Build" --ref main -f lane=rtprio                                 # //talOS/process under a realtime grant
```

Concurrent Spot jobs share the project's `CPUS_ALL_REGIONS` quota (32 vCPUs
total, 30 free beside the 2-vCPU `e2-medium` `bazel-remote-cache`): default
machine sizing runs `c2d-standard-16` (`linux`) and `c2d-standard-4`
(`sanitizers`, `robot-repo`, and nightly `linux-soak` — 30 vCPUs peak <= 32,
while lightweight and GradleRIO jobs run on GitHub `ubuntu-latest`), and
`scripts/gcp-spot-run.sh` fails over across `BUILD_ZONES` and waits up to
`--quota-wait-seconds` (default 720 s) when concurrent jobs contend for CPU
quota or Spot capacity. `soak` takes about four minutes a seed. `stress`
reports a test that fails
even once, which is a flake to fix ([docs/TESTING.md §8](../docs/TESTING.md#8-flakes)).
`rtprio` raises the realtime limit before Bazel starts and fails unless
`ProcessTest.BackgroundThreadLeavesAnInheritedRealtimePolicy`, which skips
on every host without that grant, ran.

`-f max_minutes=40` or `60` gives a lane that does not fit in the default 20
minutes (a sanitizer build with a cold cache, several soak seeds) a
longer-lived VM. When a lane fails, the run's artifact holds every test's
log, and each failed soak seed's. The address in `build:gcp` (`.bazelrc`)
matches `CACHE_IP` in `gcp-cicd.env.sh` (`scripts/gcp-spot-run.sh` reads
`CACHE_IP` directly); change `.bazelrc` and `gcp-cicd.env.sh` together. It is not reachable from a laptop, whose builds keep
using the local disk cache.

The bucket's lifecycle rule deletes an object 14 days after it was uploaded,
whether or not it is still used; `bazel-remote` uploads it again on the next
build that produces it.
