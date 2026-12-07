#!/usr/bin/env bash
#
# Idempotent Mac mini (Apple Silicon) competition coprocessor setup and audit.
#
# Prepares a fresh macOS host for headless FRC robot operation under
# tools/deploy.sh (LaunchDaemon org.talos.robot) without duplicating deploy.sh
# or tools/setup.sh: delegates boot-check and enable-boot to deploy.sh, and
# optional on-Mini build toolchain setup to setup.sh.
#
#   ./tools/mac_mini_setup.sh --check [options]
#   ./tools/mac_mini_setup.sh --apply [--dry-run] [options]
#
# Options:
#   --check                   Read-only audit (no sudo, zero mutations)
#   --apply                   Apply deterministic power, OS, storage, and
#                             network hardening idempotently (uses sudo)
#   --dry-run                 With --apply: validate inputs and print commands
#                             without modifying the host
#   --prefix DIR              Install prefix (default: /opt/talos)
#   --user NAME               Single robot account (default: current user)
#   --team N                  Derive FRC static Ethernet IPv4 10.TE.AM.<octet>,
#                             mask 255.255.255.0, router 10.TE.AM.1 (1..25599)
#   --host-octet N            Final octet with --team (default: 11; 3..254)
#   --ip IPV4                 Explicit static Ethernet IPv4 (not with --team)
#   --mask IPV4               Subnet mask for --ip (default: 255.255.255.0)
#   --router IPV4             Gateway for --ip (default: <a.b.c>.1)
#   --interface SERVICE       macOS network service name (default: Ethernet)
#   --hostname NAME           Set ComputerName, LocalHostName, and HostName
#   --competition-radios-off  Disable Wi-Fi (and Bluetooth via blueutil if
#                             installed; warns otherwise)
#   --dev-build-host          Check/install Bazel + C++/Python build tools via
#                             tools/setup.sh --no-rio --no-studio --no-lint
#   --enable-boot             With --apply: run deploy.sh enable-boot when a
#                             bundle is installed at <prefix>/current
#   --cameras                 Print connected camera inventory and headless
#                             LaunchDaemon TCC verification reminder
#   --min-free-gib N          Minimum recommended free space on / (default: 30)
#   -h, --help                Show this help
#
# Portable to macOS bash 3.2 and POSIX awk/sed/grep.
#
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"
DEPLOY_SH="$SCRIPT_DIR/deploy.sh"
SETUP_SH="$SCRIPT_DIR/setup.sh"

MODE=""
DRY_RUN=0
PREFIX="/opt/talos"
ROBOT_USER=""
TEAM=""
HOST_OCTET="11"
STATIC_IP=""
STATIC_MASK="255.255.255.0"
STATIC_ROUTER=""
INTERFACE="Ethernet"
WANT_HOSTNAME=""
RADIOS_OFF=0
DEV_BUILD_HOST=0
ENABLE_BOOT=0
CHECK_CAMERAS=0
MIN_FREE_GIB="30"

# Extra pmset keys beyond deploy.sh's autorestart=1 and sleep=0 (all verified
# against `pmset -g cap` on Apple Silicon Mac mini).
PMSET_EXTRA_PAIRS=(
  displaysleep 0
  disksleep 0
  powernap 0
  standby 0
  womp 0
  tcpkeepalive 0
  ttyskeepawake 1
)

SU_PREFS="/Library/Preferences/com.apple.SoftwareUpdate"
SU_REQUIRED_OFF=(
  AutomaticDownload
  AutomaticallyInstallMacOSUpdates
  CriticalUpdateInstall
  SplatEnabled
)
SU_RECOMMENDED_OFF=(
  AutomaticCheckEnabled
  ConfigDataInstall
)

FAILURES=0
WARNINGS=0

say()  { printf 'mac-mini-setup: %s\n' "$*"; }
ok()   { printf 'mac-mini-setup: ok    %s\n' "$*"; }
info() { printf 'mac-mini-setup: info  %s\n' "$*"; }
warn() { printf 'mac-mini-setup: WARN  %s\n' "$*" >&2; WARNINGS=$((WARNINGS + 1)); }
fail() { printf 'mac-mini-setup: FAIL  %s\n' "$*" >&2; FAILURES=$((FAILURES + 1)); }
die()  { printf 'mac-mini-setup: error: %s\n' "$*" >&2; exit 2; }

run() {
  if [ "$DRY_RUN" = "1" ]; then
    printf '+ %s\n' "$*"
  else
    "$@"
  fi
}

usage() {
  sed -n '2,38p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
}

# --- Input validation (fail closed, matching deploy.sh / REQ-OPS-27) --------

validate_prefix() {
  local p="$1"
  [ -n "$p" ] || die "invalid --prefix: must not be empty"
  case "$p" in
    /*) ;;
    *) die "invalid --prefix '$p': must be an absolute path" ;;
  esac
  case "/$p/" in
    */../*) die "invalid --prefix '$p': must not contain '..' path segments" ;;
  esac
  if (
    LC_ALL=C
    case "$p" in
      *[!A-Za-z0-9._/+-]*) exit 0 ;;
      *) exit 1 ;;
    esac
  ); then
    die "invalid --prefix '$p': allowed characters are A-Za-z0-9._/+-"
  fi
}

validate_user() {
  local u="$1"
  [ "$u" != "root" ] || die "invalid --user 'root': robot coprocessor service must run as a non-root single account"
  if (
    LC_ALL=C
    case "$u" in
      [a-z_]*)
        case "$u" in
          *[!a-z0-9_.-]*) exit 0 ;;
          *) exit 1 ;;
        esac
        ;;
      *) exit 0 ;;
    esac
  ); then
    die "invalid --user '$u': must match ^[a-z_][a-z0-9_.-]*$"
  fi
}

validate_uint() {
  local name="$1" val="$2" min="$3" max="$4"
  case "$val" in
    ''|*[!0-9]*|0?*) die "invalid $name '$val': expected decimal integer without leading zeros" ;;
  esac
  if [ "${#val}" -gt 9 ] || [ "$val" -lt "$min" ] || [ "$val" -gt "$max" ]; then
    die "invalid $name '$val': must be in [$min, $max]"
  fi
}

validate_ipv4() {
  local name="$1" ip="$2" allow_special="${3:-0}"
  local IFS='.'
  local o1="" o2="" o3="" o4="" extra=""
  read -r o1 o2 o3 o4 extra <<EOF
$ip
EOF
  [ -z "$extra" ] || die "invalid $name '$ip': must be dotted IPv4"
  [ -n "$o1" ] && [ -n "$o2" ] && [ -n "$o3" ] && [ -n "$o4" ] ||
    die "invalid $name '$ip': must be dotted IPv4"
  # Ensure exact dot count (no trailing dot).
  [ "${o1}.${o2}.${o3}.${o4}" = "$ip" ] ||
    die "invalid $name '$ip': must be dotted IPv4"
  local oct
  for oct in "$o1" "$o2" "$o3" "$o4"; do
    case "$oct" in
      ''|*[!0-9]*|0?*) die "invalid $name '$ip': bad octet '$oct'" ;;
    esac
    if [ "${#oct}" -gt 3 ] || [ "$oct" -gt 255 ]; then
      die "invalid $name '$ip': octet '$oct' out of range [0, 255]"
    fi
  done
  if [ "$allow_special" = "0" ]; then
    if [ "$o1" -eq 0 ] || [ "$o1" -eq 127 ] || [ "$o1" -ge 224 ]; then
      die "invalid $name '$ip': loopback, unspecified, multicast, and reserved ranges are not allowed"
    fi
    if [ "$o1" -eq 255 ] && [ "$o2" -eq 255 ] && [ "$o3" -eq 255 ] && [ "$o4" -eq 255 ]; then
      die "invalid $name '$ip': broadcast address is not allowed"
    fi
  fi
}

validate_netmask() {
  local mask="$1"
  validate_ipv4 "--mask" "$mask" 1
  local IFS='.'
  local o1 o2 o3 o4
  read -r o1 o2 o3 o4 <<EOF
$mask
EOF
  # Contiguous leading 1-bits followed by 0-bits, excluding 0.0.0.0 and 255.255.255.255.
  local v=$(( (o1 << 24) | (o2 << 16) | (o3 << 8) | o4 ))
  if [ "$v" -eq 0 ] || [ "$v" -eq 4294967295 ]; then
    die "invalid --mask '$mask': must be a valid non-trivial IPv4 subnet mask"
  fi
  local inv=$(( 4294967295 - v ))
  if [ $(( (inv + 1) & inv )) -ne 0 ]; then
    die "invalid --mask '$mask': mask bits must be contiguous"
  fi
}

validate_hostname() {
  local h="$1"
  [ -n "$h" ] && [ "${#h}" -le 63 ] ||
    die "invalid --hostname '$h': length must be 1..63"
  if (
    LC_ALL=C
    case "$h" in
      -*|*-|*[!A-Za-z0-9-]*) exit 0 ;;
      *) exit 1 ;;
    esac
  ); then
    die "invalid --hostname '$h': must be an RFC-1123 label (letters, digits, internal hyphens)"
  fi
}

validate_interface_name() {
  local iface="$1"
  [ -n "$iface" ] || die "invalid --interface: must not be empty"
  if (
    LC_ALL=C
    case "$iface" in
      -*|*[[:cntrl:]]*|*[\<\>\&\"\'\\]*|*';'*|*'$'*) exit 0 ;;
      *) exit 1 ;;
    esac
  ); then
    die "invalid --interface '$iface': unsafe characters"
  fi
}

# --- Host inspection helpers ------------------------------------------------

require_darwin() {
  local os
  os="$(uname -s)"
  if [ "$os" != "Darwin" ]; then
    die "this tool configures macOS hosts only (current OS: $os)"
  fi
}

find_wifi_device() {
  networksetup -listallhardwareports 2>/dev/null | awk '
    /^Hardware Port: Wi-Fi$/ { found = 1; next }
    found && /^Device: / { print $2; exit }
    /^$/ { found = 0 }
  '
}

network_service_state() {
  # Prints "enabled", "disabled", or "missing" for the named macOS network service.
  local want="$1"
  local line
  while IFS= read -r line; do
    case "$line" in
      "An asterisk"*) continue ;;
      "*"*)
        if [ "${line#\*}" = "$want" ] || [ "${line#\* }" = "$want" ]; then
          printf 'disabled\n'
          return 0
        fi
        ;;
      *)
        if [ "$line" = "$want" ]; then
          printf 'enabled\n'
          return 0
        fi
        ;;
    esac
  done <<EOF
$(networksetup -listallnetworkservices 2>/dev/null || true)
EOF
  printf 'missing\n'
}

bluetooth_state() {
  if command -v blueutil >/dev/null 2>&1; then
    local p
    p="$(blueutil --power 2>/dev/null || true)"
    case "$p" in
      0) printf 'Off\n'; return 0 ;;
      1) printf 'On\n'; return 0 ;;
    esac
  fi
  if command -v system_profiler >/dev/null 2>&1; then
    local st
    st="$(system_profiler SPBluetoothDataType 2>/dev/null | awk '
      /^[[:space:]]*State:[[:space:]]*(On|Off)/ { print $2; exit }
    ')"
    if [ -n "$st" ]; then
      printf '%s\n' "$st"
      return 0
    fi
  fi
  printf 'Unknown\n'
}

filevault_status() {
  { fdesetup status 2>&1 || true; } | sed -n 1p
}

run_as_robot_user() {
  if [ "$(id -un)" = "$ROBOT_USER" ]; then
    run "$@"
  else
    # -H sets HOME to ROBOT_USER's home so macOS `defaults write` updates
    # ROBOT_USER's preferences instead of the invoking admin's HOME.
    run sudo -H -u "$ROBOT_USER" "$@"
  fi
}

user_home_dir() {
  local u="$1"
  if command -v dscl >/dev/null 2>&1; then
    local dir
    dir="$(dscl . -read "/Users/$u" NFSHomeDirectory 2>/dev/null | awk '{print $2; exit}')"
    if [ -n "$dir" ]; then
      printf '%s\n' "$dir"
      return 0
    fi
  fi
  if [ "$(id -un)" = "$u" ] && [ -n "${HOME:-}" ]; then
    printf '%s\n' "$HOME"
    return 0
  fi
  printf '/Users/%s\n' "$u"
}

# --- Checks (read-only, no sudo) --------------------------------------------

check_platform() {
  local arch ver major minor
  arch="$(uname -m)"
  if [ "$arch" = "arm64" ]; then
    ok "architecture is Apple Silicon (arm64)"
  else
    warn "architecture is '$arch' (expected Apple Silicon arm64)"
  fi

  ver="$(sw_vers -productVersion 2>/dev/null || true)"
  if [ -z "$ver" ]; then
    fail "could not read macOS version via sw_vers"
  else
    major="${ver%%.*}"
    minor="${ver#*.}"
    minor="${minor%%.*}"
    [ "$minor" != "$ver" ] || minor="0"
    case "$major:$minor" in
      *[!0-9:]*)
        fail "unparseable macOS version '$ver'"
        ;;
      *)
        if [ "$major" -gt 13 ] || { [ "$major" -eq 13 ] && [ "$minor" -ge 4 ]; }; then
          ok "macOS $ver (>= 13.4)"
        else
          fail "macOS $ver is older than 13.4 (minimum deployment target in talos.bazelrc)"
        fi
        ;;
    esac
  fi

  local avail_kib avail_gib
  avail_kib="$(df -k / 2>/dev/null | awk 'NR == 2 { print $4 }')"
  case "$avail_kib" in
    ''|*[!0-9]*)
      warn "could not read available disk space on /"
      ;;
    *)
      avail_gib=$((avail_kib / 1048576))
      if [ "$avail_gib" -lt 10 ]; then
        fail "only ${avail_gib} GiB free on / (need >= 10 GiB minimum, >= ${MIN_FREE_GIB} GiB recommended)"
      elif [ "$avail_gib" -lt "$MIN_FREE_GIB" ]; then
        warn "only ${avail_gib} GiB free on / (recommended >= ${MIN_FREE_GIB} GiB for bundles and match logs)"
      else
        ok "${avail_gib} GiB free on / (>= ${MIN_FREE_GIB} GiB)"
      fi
      ;;
  esac
}

check_clt_and_python() {
  local clt=""
  if clt="$(xcode-select -p 2>/dev/null)" && [ -n "$clt" ]; then
    ok "Xcode Command Line Tools present ($clt)"
  else
    fail "Xcode Command Line Tools missing (run: xcode-select --install)"
  fi

  local py_bin="${TALOS_BOOT_PYTHON3:-/usr/bin/python3}"
  local py_ver=""
  if [ -x "$py_bin" ] && py_ver="$("$py_bin" --version 2>&1)"; then
    ok "boot python3 available ($py_bin: $py_ver)"
  else
    fail "boot python3 unavailable at $py_bin (required on launchd PATH; install Xcode CLT)"
  fi
}

check_single_account() {
  if id -u "$ROBOT_USER" >/dev/null 2>&1; then
    ok "robot account '$ROBOT_USER' exists (uid $(id -u "$ROBOT_USER"))"
  else
    fail "robot account '$ROBOT_USER' does not exist"
  fi

  if command -v dscl >/dev/null 2>&1; then
    local accounts count list
    accounts="$(dscl . list /Users UniqueID 2>/dev/null | awk '
      $2 >= 500 && $2 < 65534 && $1 !~ /^_/ { print $1 }
    ')"
    count="$(printf '%s\n' "$accounts" | awk 'NF { c++ } END { print c + 0 }')"
    list="$(printf '%s\n' "$accounts" | awk 'NF { out = out (out ? ", " : "") $1 } END { print out }')"
    if [ "$count" -eq 1 ]; then
      ok "single interactive macOS account ($list) matches single-account shm policy (FIELD-5)"
    elif [ "$count" -gt 1 ]; then
      warn "found $count interactive macOS accounts ($list); keep the competition Mini single-account because POSIX shm segments use mode 0666 (FIELD-5)"
    else
      info "could not enumerate interactive accounts via dscl"
    fi
  fi
}

check_deploy_boot_check() {
  if [ ! -x "$DEPLOY_SH" ]; then
    fail "tools/deploy.sh not found at $DEPLOY_SH"
    return 0
  fi
  if "$DEPLOY_SH" boot-check; then
    ok "tools/deploy.sh boot-check passed"
  else
    fail "tools/deploy.sh boot-check failed (see details above)"
    local fv
    fv="$(filevault_status)"
    if [ "$fv" != "FileVault is Off." ]; then
      info "to turn FileVault off: System Settings > Privacy & Security > FileVault > Turn Off, wait for decryption to finish, then reboot"
    fi
  fi
}

check_pmset_hardening() {
  local settings
  settings="$(pmset -g 2>&1 || true)"
  local i=0 key want have
  while [ "$i" -lt "${#PMSET_EXTRA_PAIRS[@]}" ]; do
    key="${PMSET_EXTRA_PAIRS[$i]}"
    want="${PMSET_EXTRA_PAIRS[$((i + 1))]}"
    i=$((i + 2))
    have="$(printf '%s\n' "$settings" | awk -v k="$key" '$1 == k { print $2; exit }')"
    if [ "$have" = "$want" ]; then
      ok "pmset $key $have"
    else
      fail "pmset $key is ${have:-not reported}, want $want (--apply fixes with sudo pmset -a)"
    fi
  done

  # On Apple Silicon macOS 15+/26+, `lowpowermode` surfaces as `powermode`
  # (0 = Automatic/normal, 1 = Low Power, 2 = High Power); older macOS reports
  # `lowpowermode 0|1`.
  local pm lpm
  pm="$(printf '%s\n' "$settings" | awk '$1 == "powermode" { print $2; exit }')"
  lpm="$(printf '%s\n' "$settings" | awk '$1 == "lowpowermode" { print $2; exit }')"
  if [ -n "$pm" ]; then
    if [ "$pm" = "1" ]; then
      fail "pmset powermode is 1 (Low Power Mode active); want 0 (--apply runs sudo pmset -a lowpowermode 0)"
    else
      ok "pmset powermode $pm (Low Power Mode off)"
    fi
  elif [ -n "$lpm" ]; then
    if [ "$lpm" = "0" ]; then
      ok "pmset lowpowermode 0"
    else
      fail "pmset lowpowermode is $lpm, want 0 (--apply fixes with sudo pmset -a lowpowermode 0)"
    fi
  else
    info "pmset powermode/lowpowermode not reported on this host"
  fi
}

check_background_os() {
  local key have
  for key in "${SU_REQUIRED_OFF[@]}"; do
    have="$(defaults read "$SU_PREFS" "$key" 2>/dev/null || echo "unset")"
    if [ "$have" = "0" ]; then
      ok "SoftwareUpdate $key = 0"
    else
      fail "SoftwareUpdate $key = $have (want 0 so macOS never auto-downloads/restarts in the pit; --apply fixes)"
    fi
  done
  for key in "${SU_RECOMMENDED_OFF[@]}"; do
    have="$(defaults read "$SU_PREFS" "$key" 2>/dev/null || echo "unset")"
    if [ "$have" = "0" ]; then
      ok "SoftwareUpdate $key = 0"
    else
      warn "SoftwareUpdate $key = $have (recommended 0; --apply fixes)"
    fi
  done

  if command -v mdutil >/dev/null 2>&1; then
    local md
    md="$(mdutil -s / 2>&1 || true)"
    case "$md" in
      *"Indexing disabled"*)
        ok "Spotlight indexing disabled on /"
        ;;
      *"Indexing enabled"*)
        warn "Spotlight indexing enabled on / (can cause APFS latency spikes, INC-3; --apply runs sudo mdutil -i off /)"
        ;;
      *)
        info "Spotlight status on /: $(printf '%s' "$md" | tr '\n' ' ')"
        ;;
    esac
  fi

  if command -v tmutil >/dev/null 2>&1; then
    local tm_auto
    tm_auto="$(defaults read /Library/Preferences/com.apple.TimeMachine AutoBackup 2>/dev/null || echo "0")"
    if [ "$tm_auto" = "0" ]; then
      ok "Time Machine AutoBackup is off"
    else
      warn "Time Machine AutoBackup = $tm_auto (--apply runs sudo tmutil disable)"
    fi
    local snap_count
    snap_count="$(tmutil listlocalsnapshots / 2>/dev/null | grep -c '^com\.apple\.' || true)"
    if [ "$snap_count" -gt 0 ]; then
      warn "found $snap_count APFS local snapshot(s) on / (may consume 256 GB SSD space / spike fsync; inspect with: tmutil listlocalsnapshots /)"
    else
      ok "no APFS local snapshots on /"
    fi
  fi

  local appnap crash_dialog
  if [ "$(id -un)" = "$ROBOT_USER" ]; then
    appnap="$(defaults read -g NSAppSleepDisabled 2>/dev/null || echo "unset")"
    crash_dialog="$(defaults read com.apple.CrashReporter DialogType 2>/dev/null || echo "unset")"
  else
    local home_dir
    home_dir="$(user_home_dir "$ROBOT_USER")"
    appnap="$(defaults read "$home_dir/Library/Preferences/.GlobalPreferences" NSAppSleepDisabled 2>/dev/null || echo "unset")"
    crash_dialog="$(defaults read "$home_dir/Library/Preferences/com.apple.CrashReporter" DialogType 2>/dev/null || echo "unset")"
  fi
  if [ "$appnap" = "1" ]; then
    ok "App Nap disabled (NSAppSleepDisabled = 1)"
  else
    warn "App Nap not disabled for '$ROBOT_USER' (NSAppSleepDisabled = $appnap; --apply fixes)"
  fi
  if [ "$crash_dialog" = "none" ]; then
    ok "CrashReporter modal dialogs disabled (DialogType = none)"
  else
    warn "CrashReporter DialogType = $crash_dialog (recommended 'none' on headless Mini; --apply fixes)"
  fi
}

check_ssh() {
  if launchctl print system/com.openssh.sshd >/dev/null 2>&1; then
    ok "SSH Remote Login (com.openssh.sshd) is enabled"
  else
    fail "SSH Remote Login (com.openssh.sshd) is not enabled (System Settings > General > Sharing > Remote Login)"
  fi

  local home_dir auth_keys
  home_dir="$(user_home_dir "$ROBOT_USER")"
  auth_keys="$home_dir/.ssh/authorized_keys"
  if [ -s "$auth_keys" ]; then
    ok "SSH authorized_keys present ($auth_keys)"
  else
    warn "no SSH keys in $auth_keys (add pit laptop public key with ssh-copy-id for passwordless deploys)"
  fi
}

check_radios() {
  local wifi_dev
  wifi_dev="$(find_wifi_device)"
  if [ -z "$wifi_dev" ]; then
    info "no Wi-Fi hardware port found"
  else
    local wifi_out
    wifi_out="$(networksetup -getairportpower "$wifi_dev" 2>&1 || true)"
    case "$wifi_out" in
      *": Off"*)
        ok "Wi-Fi ($wifi_dev) is Off"
        ;;
      *": On"*)
        if [ "$RADIOS_OFF" = "1" ]; then
          fail "Wi-Fi ($wifi_dev) is On (competition requires radios off; --apply --competition-radios-off disables it)"
        else
          warn "Wi-Fi ($wifi_dev) is On (disable before competition with --competition-radios-off)"
        fi
        ;;
      *)
        if [ "$RADIOS_OFF" = "1" ]; then
          fail "could not confirm Wi-Fi ($wifi_dev) is Off: ${wifi_out:-no output}"
        else
          warn "Wi-Fi ($wifi_dev) state unreadable: ${wifi_out:-no output}"
        fi
        ;;
    esac
  fi

  local bt
  bt="$(bluetooth_state)"
  case "$bt" in
    Off)
      ok "Bluetooth is Off"
      ;;
    On)
      if [ "$RADIOS_OFF" = "1" ]; then
        fail "Bluetooth is On (turn off in System Settings > Bluetooth or install blueutil)"
      else
        warn "Bluetooth is On (disable before competition in System Settings > Bluetooth)"
      fi
      ;;
    *)
      if [ "$RADIOS_OFF" = "1" ]; then
        fail "could not confirm Bluetooth is Off (state=$bt; turn off in System Settings > Bluetooth or install blueutil)"
      else
        warn "Bluetooth state could not be read ($bt)"
      fi
      ;;
  esac
}

check_network_and_hostname() {
  local fw_bin="${TALOS_SOCKETFILTERFW:-/usr/libexec/ApplicationFirewall/socketfilterfw}"
  if [ -x "$fw_bin" ]; then
    local fw_out
    fw_out="$("$fw_bin" --getglobalstate 2>&1 || true)"
    case "$fw_out" in
      *"State = 0"*|*"disabled"*)
        ok "Application Firewall is disabled (trusted robot VLAN)"
        ;;
      *)
        warn "Application Firewall appears enabled ($fw_out); ensure UDP 5803 (RoboRIO) and TCP 5800 (Studio) are permitted or disable on the trusted robot VLAN"
        ;;
    esac
  fi

  local svc_state
  svc_state="$(network_service_state "$INTERFACE")"
  if [ "$svc_state" = "missing" ]; then
    if [ -n "$STATIC_IP" ]; then
      fail "network service '$INTERFACE' not found (check: networksetup -listallnetworkservices)"
    else
      warn "network service '$INTERFACE' not found"
    fi
  elif [ "$svc_state" = "disabled" ]; then
    fail "network service '$INTERFACE' is disabled"
  else
    local net_info cur_ip cur_mask cur_router is_manual
    net_info="$(networksetup -getinfo "$INTERFACE" 2>&1 || true)"
    cur_ip="$(printf '%s\n' "$net_info" | awk -F': ' '/^IP address:/ { print $2; exit }')"
    cur_mask="$(printf '%s\n' "$net_info" | awk -F': ' '/^Subnet mask:/ { print $2; exit }')"
    cur_router="$(printf '%s\n' "$net_info" | awk -F': ' '/^Router:/ { print $2; exit }')"
    is_manual=0
    printf '%s\n' "$net_info" | grep -q '^Manual Configuration$' && is_manual=1

    if [ -n "$STATIC_IP" ]; then
      if [ "$is_manual" = "1" ] && [ "$cur_ip" = "$STATIC_IP" ] &&
         [ "$cur_mask" = "$STATIC_MASK" ] && [ "$cur_router" = "$STATIC_ROUTER" ]; then
        ok "$INTERFACE static IPv4 $cur_ip / $cur_mask gw $cur_router"
      else
        fail "$INTERFACE is '${cur_ip:-none}' (manual=$is_manual, mask=${cur_mask:-none}, router=${cur_router:-none}); want static $STATIC_IP / $STATIC_MASK gw $STATIC_ROUTER"
      fi
    else
      info "$INTERFACE current IPv4: ${cur_ip:-none} (manual=$is_manual, mask=${cur_mask:-none}, router=${cur_router:-none}); pass --team N or --ip IPV4 to check/set static FRC IP"
    fi
  fi

  if [ -n "$WANT_HOSTNAME" ]; then
    local cur_local cur_host
    cur_local="$(scutil --get LocalHostName 2>/dev/null || true)"
    cur_host="$(scutil --get HostName 2>/dev/null || true)"
    if [ "$cur_local" = "$WANT_HOSTNAME" ] && [ "$cur_host" = "$WANT_HOSTNAME" ]; then
      ok "hostname is $WANT_HOSTNAME (LocalHostName and HostName)"
    else
      fail "hostname is LocalHostName='${cur_local:-unset}' HostName='${cur_host:-unset}', want '$WANT_HOSTNAME'"
    fi
  fi
}

check_storage_and_boot_service() {
  local d
  for d in "$PREFIX" "$PREFIX/bundles" "$PREFIX/logs"; do
    if [ -d "$d" ]; then
      ok "directory present: $d"
    else
      fail "directory missing: $d (--apply creates it)"
    fi
  done
  if [ -d "$PREFIX/logs" ] && [ "$(id -un)" = "$ROBOT_USER" ] && [ ! -w "$PREFIX/logs" ]; then
    fail "$PREFIX/logs is not writable by $ROBOT_USER"
  fi

  if [ -x "$PREFIX/current/run.sh" ]; then
    ok "installed bundle present: $PREFIX/current -> $(readlink "$PREFIX/current" 2>/dev/null || echo "$PREFIX/current")"
  else
    info "no bundle installed at $PREFIX/current yet (deploy one with tools/deploy_remote.sh or tools/deploy.sh install)"
  fi

  if launchctl print system/org.talos.robot >/dev/null 2>&1; then
    ok "LaunchDaemon system/org.talos.robot is loaded"
  else
    info "LaunchDaemon system/org.talos.robot is not loaded yet (enable after first bundle install: tools/deploy.sh enable-boot --prefix $PREFIX --user $ROBOT_USER)"
  fi
}

check_dev_build_host() {
  [ "$DEV_BUILD_HOST" = "1" ] || return 0
  if [ ! -x "$SETUP_SH" ]; then
    fail "tools/setup.sh not found at $SETUP_SH"
    return 0
  fi
  if "$SETUP_SH" --check --no-rio --no-studio --no-lint; then
    ok "build toolchain ready for --mode remote-build (tools/setup.sh --check)"
  else
    fail "build toolchain incomplete for --mode remote-build (--apply --dev-build-host installs it)"
  fi
}

check_cameras_inventory() {
  [ "$CHECK_CAMERAS" = "1" ] || return 0
  if command -v system_profiler >/dev/null 2>&1; then
    local cams
    cams="$(system_profiler SPCameraDataType 2>/dev/null | grep -E '^[[:space:]]{4}[^[:space:]]|Unique ID:|Model ID:' || true)"
    if [ -n "$cams" ]; then
      info "detected cameras (SPCameraDataType):"
      printf '%s\n' "$cams" | sed 's/^/  /'
    else
      warn "no cameras reported by system_profiler SPCameraDataType"
    fi
  fi
  info "camera TCC check (DEPLOY-1): after rebooting headless with no GUI login, verify every camera node reports healthy frames in Studio or session logs"
}

cmd_check() {
  FAILURES=0
  WARNINGS=0
  say "auditing macOS competition coprocessor (read-only, no sudo)"
  check_platform
  check_clt_and_python
  check_single_account
  check_deploy_boot_check
  check_pmset_hardening
  check_background_os
  check_ssh
  check_radios
  check_network_and_hostname
  check_storage_and_boot_service
  check_dev_build_host
  check_cameras_inventory

  if [ "$FAILURES" -eq 0 ]; then
    say "PASS: all required checks passed ($WARNINGS warning(s))"
    return 0
  fi
  say "FAILED: $FAILURES required check(s) failed, $WARNINGS warning(s)" >&2
  return 1
}

# --- Apply (idempotent, sudo for system settings) ---------------------------

cmd_apply() {
  local dry_note=""
  [ "$DRY_RUN" = "1" ] && dry_note=", dry-run"
  say "configuring macOS competition coprocessor (user=$ROBOT_USER prefix=$PREFIX$dry_note)"

  # Verify prerequisites that require manual/interactive action before mutating.
  id -u "$ROBOT_USER" >/dev/null 2>&1 || die "robot account '$ROBOT_USER' does not exist"
  local user_group
  user_group="$(id -gn "$ROBOT_USER" 2>/dev/null || echo staff)"

  if ! xcode-select -p >/dev/null 2>&1; then
    if [ "$DRY_RUN" = "1" ]; then
      warn "Xcode Command Line Tools missing; real --apply requires: xcode-select --install"
    else
      die "Xcode Command Line Tools missing; run 'xcode-select --install' first, then re-run --apply"
    fi
  fi

  local fv
  fv="$(filevault_status)"
  if [ "$fv" != "FileVault is Off." ]; then
    warn "FileVault is not off (${fv:-unknown}); continuing safe settings, but headless boot CANNOT start until FileVault is disabled (System Settings > Privacy & Security > FileVault > Turn Off)"
  fi

  # Validate requested network service before mutating anything.
  if [ -n "$STATIC_IP" ]; then
    local svc_state
    svc_state="$(network_service_state "$INTERFACE")"
    case "$svc_state" in
      missing)  die "network service '$INTERFACE' not found (check: networksetup -listallnetworkservices)" ;;
      disabled) die "network service '$INTERFACE' is disabled; enable it before setting static IPv4" ;;
    esac
  fi

  # 1. Power & deterministic runtime settings (superset of deploy.sh PMSET_BOOT).
  say "applying deterministic power settings (pmset -a)"
  run sudo pmset -a autorestart 1 sleep 0 "${PMSET_EXTRA_PAIRS[@]}" lowpowermode 0

  # 2. Disable automatic macOS software updates and background APFS contention.
  say "disabling automatic macOS updates and background APFS contention"
  local key
  for key in "${SU_REQUIRED_OFF[@]}" "${SU_RECOMMENDED_OFF[@]}"; do
    run sudo defaults write "$SU_PREFS" "$key" -bool false
  done
  if command -v mdutil >/dev/null 2>&1; then
    run sudo mdutil -i off /
  fi
  if command -v tmutil >/dev/null 2>&1; then
    run sudo tmutil disable
  fi
  run_as_robot_user defaults write -g NSAppSleepDisabled -bool true
  run_as_robot_user defaults write com.apple.CrashReporter DialogType none

  # 3. Ensure SSH Remote Login is enabled.
  if ! launchctl print system/com.openssh.sshd >/dev/null 2>&1; then
    say "enabling SSH Remote Login"
    if [ "$DRY_RUN" = "1" ]; then
      run sudo systemsetup -setremotelogin on
    else
      if ! sudo systemsetup -setremotelogin on >/dev/null 2>&1; then
        warn "systemsetup could not enable Remote Login (macOS requires Full Disk Access); enable manually in System Settings > General > Sharing > Remote Login"
      fi
    fi
  else
    ok "SSH Remote Login already enabled"
  fi

  # 4. Competition radios off (when explicitly requested).
  if [ "$RADIOS_OFF" = "1" ]; then
    local wifi_dev
    wifi_dev="$(find_wifi_device)"
    if [ -n "$wifi_dev" ]; then
      say "turning Wi-Fi ($wifi_dev) off"
      run sudo networksetup -setairportpower "$wifi_dev" off
    else
      info "no Wi-Fi hardware port found; skipping Wi-Fi radio disable"
    fi
    if command -v blueutil >/dev/null 2>&1; then
      say "turning Bluetooth off via blueutil"
      run blueutil --power 0
    else
      local bt
      bt="$(bluetooth_state)"
      if [ "$bt" != "Off" ]; then
        warn "Bluetooth state is '$bt' and blueutil is not installed; turn Bluetooth off manually in System Settings > Bluetooth"
      fi
    fi
  fi

  # 5. Static FRC Ethernet IPv4 and hostname (when requested).
  if [ -n "$STATIC_IP" ]; then
    say "setting static IPv4 on $INTERFACE: $STATIC_IP / $STATIC_MASK gw $STATIC_ROUTER"
    run sudo networksetup -setmanual "$INTERFACE" "$STATIC_IP" "$STATIC_MASK" "$STATIC_ROUTER"
  fi
  if [ -n "$WANT_HOSTNAME" ]; then
    say "setting hostname to $WANT_HOSTNAME"
    run sudo scutil --set ComputerName "$WANT_HOSTNAME"
    run sudo scutil --set LocalHostName "$WANT_HOSTNAME"
    run sudo scutil --set HostName "$WANT_HOSTNAME"
  fi

  # 6. Storage prefix directories owned by the single robot account.
  say "ensuring $PREFIX directory layout for $ROBOT_USER:$user_group"
  run sudo install -d -m 0755 -o "$ROBOT_USER" -g "$user_group" \
    "$PREFIX" "$PREFIX/bundles" "$PREFIX/logs"

  # 7. Optional on-Mini build host toolchain (delegated to tools/setup.sh).
  if [ "$DEV_BUILD_HOST" = "1" ]; then
    [ -x "$SETUP_SH" ] || die "tools/setup.sh not found at $SETUP_SH"
    say "installing on-Mini build toolchain via tools/setup.sh --no-rio --no-studio --no-lint"
    run "$SETUP_SH" --no-rio --no-studio --no-lint
  fi

  # 8. Optional LaunchDaemon activation (delegated to tools/deploy.sh).
  if [ "$ENABLE_BOOT" = "1" ]; then
    [ -x "$DEPLOY_SH" ] || die "tools/deploy.sh not found at $DEPLOY_SH"
    if [ -x "$PREFIX/current/run.sh" ] || [ "$DRY_RUN" = "1" ]; then
      local boot_args=(enable-boot --prefix "$PREFIX" --user "$ROBOT_USER")
      [ "$DRY_RUN" = "1" ] && boot_args+=(--dry-run)
      say "enabling boot LaunchDaemon via tools/deploy.sh"
      run "$DEPLOY_SH" "${boot_args[@]}"
    else
      warn "--enable-boot skipped: no bundle installed at $PREFIX/current yet (deploy a bundle first, then re-run with --enable-boot or run deploy.sh enable-boot)"
    fi
  fi

  if [ "$CHECK_CAMERAS" = "1" ]; then
    check_cameras_inventory
  fi

  if [ "$DRY_RUN" = "1" ]; then
    say "dry-run complete: no host settings were modified"
    return 0
  fi

  say "running post-apply audit"
  cmd_check
}

# --- Argument parsing -------------------------------------------------------

parse_args() {
  local saw_mask=0 saw_router=0 saw_octet=0
  while [ $# -gt 0 ]; do
    case "$1" in
      --check)
        [ -z "$MODE" ] || die "specify only one of --check or --apply"
        MODE="check"; shift ;;
      --apply)
        [ -z "$MODE" ] || die "specify only one of --check or --apply"
        MODE="apply"; shift ;;
      --dry-run)
        DRY_RUN=1; shift ;;
      --prefix)
        [ $# -ge 2 ] || die "--prefix requires a directory"
        PREFIX="$2"; shift 2 ;;
      --user)
        [ $# -ge 2 ] || die "--user requires a user name"
        ROBOT_USER="$2"; shift 2 ;;
      --team)
        [ $# -ge 2 ] || die "--team requires a team number (1..25599)"
        TEAM="$2"; shift 2 ;;
      --host-octet)
        [ $# -ge 2 ] || die "--host-octet requires an integer (3..254)"
        HOST_OCTET="$2"; saw_octet=1; shift 2 ;;
      --ip)
        [ $# -ge 2 ] || die "--ip requires an IPv4 address"
        STATIC_IP="$2"; shift 2 ;;
      --mask)
        [ $# -ge 2 ] || die "--mask requires an IPv4 subnet mask"
        STATIC_MASK="$2"; saw_mask=1; shift 2 ;;
      --router)
        [ $# -ge 2 ] || die "--router requires an IPv4 address"
        STATIC_ROUTER="$2"; saw_router=1; shift 2 ;;
      --interface)
        [ $# -ge 2 ] || die "--interface requires a macOS network service name"
        INTERFACE="$2"; shift 2 ;;
      --hostname)
        [ $# -ge 2 ] || die "--hostname requires an RFC-1123 host name"
        WANT_HOSTNAME="$2"; shift 2 ;;
      --competition-radios-off)
        RADIOS_OFF=1; shift ;;
      --dev-build-host)
        DEV_BUILD_HOST=1; shift ;;
      --enable-boot)
        ENABLE_BOOT=1; shift ;;
      --cameras)
        CHECK_CAMERAS=1; shift ;;
      --min-free-gib)
        [ $# -ge 2 ] || die "--min-free-gib requires an integer"
        MIN_FREE_GIB="$2"; shift 2 ;;
      -h|--help)
        usage; exit 0 ;;
      *)
        die "unknown argument: $1 (see --help)" ;;
    esac
  done

  [ -n "$MODE" ] || die "specify --check or --apply (see --help)"
  if [ "$MODE" = "check" ] && [ "$DRY_RUN" = "1" ]; then
    die "--dry-run applies to --apply only (--check is already read-only)"
  fi
  if [ "$MODE" = "check" ] && [ "$ENABLE_BOOT" = "1" ]; then
    die "--enable-boot applies to --apply only"
  fi

  validate_prefix "$PREFIX"
  if [ -z "$ROBOT_USER" ]; then
    local invoker
    invoker="$(id -un)"
    if [ "$invoker" = "root" ]; then
      if [ -n "${SUDO_USER:-}" ] && [ "$SUDO_USER" != "root" ]; then
        ROBOT_USER="$SUDO_USER"
        info "running under sudo without --user; targeting SUDO_USER '$ROBOT_USER'"
      else
        die "refusing root as the robot account; pass --user <robot_account> or run as the robot user without sudo"
      fi
    else
      ROBOT_USER="$invoker"
    fi
  fi
  validate_user "$ROBOT_USER"
  validate_interface_name "$INTERFACE"
  validate_uint "--min-free-gib" "$MIN_FREE_GIB" 1 100000

  if [ -n "$TEAM" ] && [ -n "$STATIC_IP" ]; then
    die "specify either --team or --ip, not both"
  fi
  if [ "$saw_octet" = "1" ] && [ -z "$TEAM" ]; then
    die "--host-octet requires --team"
  fi
  if [ -n "$TEAM" ]; then
    validate_uint "--team" "$TEAM" 1 25599
    validate_uint "--host-octet" "$HOST_OCTET" 3 254
    local te=$((TEAM / 100))
    local am=$((TEAM % 100))
    STATIC_IP="10.${te}.${am}.${HOST_OCTET}"
    if [ "$saw_mask" = "0" ]; then
      STATIC_MASK="255.255.255.0"
    fi
    if [ "$saw_router" = "0" ]; then
      STATIC_ROUTER="10.${te}.${am}.1"
    fi
  fi
  if [ -n "$STATIC_IP" ]; then
    validate_ipv4 "--ip" "$STATIC_IP" 0
    validate_netmask "$STATIC_MASK"
    if [ -z "$STATIC_ROUTER" ]; then
      STATIC_ROUTER="${STATIC_IP%.*}.1"
    fi
    validate_ipv4 "--router" "$STATIC_ROUTER" 0
  elif [ "$saw_mask" = "1" ] || [ "$saw_router" = "1" ]; then
    die "--mask and --router require --ip or --team"
  fi

  if [ -n "$WANT_HOSTNAME" ]; then
    validate_hostname "$WANT_HOSTNAME"
  fi
}

main() {
  parse_args "$@"
  require_darwin
  case "$MODE" in
    check) cmd_check ;;
    apply) cmd_apply ;;
  esac
}

main "$@"
