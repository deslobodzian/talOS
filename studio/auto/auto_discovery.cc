#include "studio/auto/auto_discovery.h"

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

#ifdef __APPLE__
#include <crt_externs.h>
#else
extern char** environ;
#endif
#endif

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstddef>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <filesystem>
#include <map>
#include <numbers>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

#include "frc/trajectory/spatial_path.h"
#include "studio/auto/auto_actions_scan.h"
#include "studio/auto/auto_api.h"
#include "studio/auto/auto_discovery_internal.h"
#include "studio/auto/auto_http_util.h"
#include "studio/auto/auto_toml.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/configuration/config_toml.h"

namespace studio::auto_builder::internal {
namespace {

namespace fs = std::filesystem;
using frc::trajectory::ParseSpatialPathSpec;
using frc::trajectory::SerializeSpatialPathSpec;
using frc::trajectory::SpatialPathSpec;

constexpr double kStarterSampleSpacing_m = 0.05;
constexpr double kStarterCorridor_m = 0.35;
constexpr double kStarterMaxSpeed_mps = 3.5;
constexpr double kStarterMaxAccel_mps2 = 3.5;
// Distances from the Blue wall, which is at +length_m / 2.
constexpr double kStarterStartFromWall_m = 2.0;
constexpr double kStarterMidFromWall_m = 5.5;
constexpr double kStarterEndFromWall_m = 7.5;
constexpr double kStarterMidYOffset_m = 1.2;
constexpr double kStarterEdgeMarginY_m = 1.5;
constexpr double kStarterMidYaw_rad = 0.25;
constexpr double kStarterStartTangentStrength = 1.2;

constexpr std::size_t kSha256HexLen = 64;
constexpr std::size_t kBundleStdoutCapBytes = 1024;
constexpr std::size_t kPipeReadBufBytes = 256;
constexpr int kConfigHashTimeoutMs = 5000;
constexpr int kChildReapPollMs = 5;

#ifdef _WIN32

std::wstring Utf8ToWide(std::string_view text) {
  if (text.empty()) return {};
  const int needed = ::MultiByteToWideChar(
      CP_UTF8, 0, text.data(), static_cast<int>(text.size()), nullptr, 0);
  if (needed <= 0) return {};
  std::wstring out(static_cast<std::size_t>(needed), L'\0');
  ::MultiByteToWideChar(CP_UTF8, 0, text.data(), static_cast<int>(text.size()),
                        out.data(), needed);
  return out;
}

std::wstring QuoteWinArg(std::string_view arg) {
  const std::wstring w = Utf8ToWide(arg);
  if (!w.empty() && w.find_first_of(L" \t\n\v\"") == std::wstring::npos) {
    return w;
  }
  std::wstring out;
  out.push_back(L'"');
  for (std::size_t i = 0; i < w.size(); ++i) {
    std::size_t backslashes = 0;
    while (i < w.size() && w[i] == L'\\') {
      ++backslashes;
      ++i;
    }
    if (i == w.size()) {
      out.append(backslashes * 2, L'\\');
      break;
    }
    if (w[i] == L'"') {
      out.append(backslashes * 2 + 1, L'\\');
      out.push_back(L'"');
    } else {
      out.append(backslashes, L'\\');
      out.push_back(w[i]);
    }
  }
  out.push_back(L'"');
  return out;
}

std::wstring BuildWinCommandLine(const std::vector<std::string>& args) {
  std::wstring cmd;
  for (std::size_t i = 0; i < args.size(); ++i) {
    if (i > 0) cmd.push_back(L' ');
    cmd += QuoteWinArg(args[i]);
  }
  return cmd;
}

std::wstring BuildWinEnvBlock(
    const std::vector<std::pair<std::string, std::string>>& overrides) {
  auto ci_less = [](const std::wstring& a, const std::wstring& b) {
    return ::_wcsicmp(a.c_str(), b.c_str()) < 0;
  };
  std::map<std::wstring, std::wstring, decltype(ci_less)> merged(ci_less);
  LPWCH raw = ::GetEnvironmentStringsW();
  if (raw != nullptr) {
    for (const wchar_t* p = raw; *p != L'\0'; p += std::wcslen(p) + 1) {
      const std::wstring_view entry{p};
      const std::size_t eq = entry.find(L'=');
      if (eq == std::wstring_view::npos || eq == 0) continue;
      merged[std::wstring{entry.substr(0, eq)}] =
          std::wstring{entry.substr(eq + 1)};
    }
    ::FreeEnvironmentStringsW(raw);
  }
  for (const auto& [k, v] : overrides) {
    if (k.empty() || k.find('=') != std::string::npos) continue;
    merged[Utf8ToWide(k)] = Utf8ToWide(v);
  }
  std::wstring block;
  for (const auto& [k, v] : merged) {
    block += k;
    block.push_back(L'=');
    block += v;
    block.push_back(L'\0');
  }
  block.push_back(L'\0');
  return block;
}

#else

struct ScopedSpawnFileActions {
  posix_spawn_file_actions_t actions{};
  bool initialized = false;

  ~ScopedSpawnFileActions() {
    if (initialized) {
      ::posix_spawn_file_actions_destroy(&actions);
    }
  }
};

bool SetFdFlag(int fd, int get_cmd, int set_cmd, int flag) {
  const int cur = ::fcntl(fd, get_cmd, 0);
  if (cur < 0) return false;
  return ::fcntl(fd, set_cmd, cur | flag) == 0;
}

std::vector<std::string> BuildSpawnEnvironment(
    const std::vector<std::pair<std::string, std::string>>& overrides) {
  std::map<std::string, std::string> merged;
#ifdef __APPLE__
  char** raw_env = *_NSGetEnviron();
#else
  char** raw_env = environ;
#endif
  if (raw_env != nullptr) {
    for (char** entry = raw_env; *entry != nullptr; ++entry) {
      const std::string_view sv(*entry);
      const std::size_t eq = sv.find('=');
      if (eq == std::string_view::npos || eq == 0) continue;
      merged[std::string(sv.substr(0, eq))] = std::string(sv.substr(eq + 1));
    }
  }
  for (const auto& [k, v] : overrides) {
    if (k.empty() || k.find('=') != std::string::npos) continue;
    merged[k] = v;
  }
  std::vector<std::string> out;
  out.reserve(merged.size());
  for (const auto& [k, v] : merged) {
    out.push_back(k + "=" + v);
  }
  return out;
}

#endif

fs::path DiscoverConfigPath(const fs::path& robot_dir,
                            const fs::path& explicit_config) {
  if (!explicit_config.empty()) return explicit_config;
  const fs::path candidates[] = {
      robot_dir / "main_processor" / "configuration" / "robot.toml",
      robot_dir / "configuration" / "robot.toml",
      robot_dir / "robot.toml",
  };
  std::error_code ec;
  for (const fs::path& candidate : candidates) {
    if (fs::is_regular_file(candidate, ec)) return candidate;
  }
  throw std::runtime_error("cannot find robot.toml under --robot-dir " +
                           robot_dir.string() +
                           " (checked main_processor/configuration/robot.toml, "
                           "configuration/robot.toml, robot.toml)");
}

}  // namespace

void RebuildKnownTrajectories(WorkspaceState& state) {
  state.known_trajectories = state.config_trajectories;
  for (const LoadedPath& lp : state.paths) {
    state.known_trajectories.insert(lp.name);
  }
}

fs::path ResolveTrajectoryEntryPath(const fs::path& abs_toml,
                                    std::string_view raw_path) {
  const fs::path base = abs_toml.parent_path();
  const fs::path rel{std::string(raw_path)};
  return (rel.is_absolute() || base.empty() ? rel : (base / rel))
      .lexically_normal();
}

bool SameNormalizedPath(const fs::path& a, const fs::path& b) {
  const fs::path norm_a = a.lexically_normal();
  const fs::path norm_b = b.lexically_normal();
  if (norm_a == norm_b) return true;
  std::error_code ec_a;
  std::error_code ec_b;
  const fs::path canon_a = fs::weakly_canonical(norm_a, ec_a);
  const fs::path canon_b = fs::weakly_canonical(norm_b, ec_b);
  return !ec_a && !ec_b && canon_a == canon_b;
}

std::string RelativePathFromToml(const fs::path& abs_toml,
                                 const fs::path& abs_target) {
  return abs_target.lexically_relative(abs_toml.parent_path()).generic_string();
}

void ApplyTrajectoriesPatchToState(WorkspaceState& state,
                                   const fs::path& abs_toml,
                                   const TrajectoriesPatch& patch) {
  std::vector<fs::path> old_paths;
  std::vector<fs::path> new_paths;

  for (const std::string& key : patch.remove_keys) {
    if (patch.set_entries.contains(key)) continue;
    if (const auto it = state.config_trajectory_files.find(key);
        it != state.config_trajectory_files.end()) {
      old_paths.push_back(it->second);
      state.config_trajectory_files.erase(it);
    }
    state.config_trajectories.erase(key);
  }

  for (const auto& [key, raw_rel] : patch.set_entries) {
    if (const auto it = state.config_trajectory_files.find(key);
        it != state.config_trajectory_files.end()) {
      old_paths.push_back(it->second);
    }
    const fs::path resolved = ResolveTrajectoryEntryPath(abs_toml, raw_rel);
    state.config_trajectories.insert(key);
    state.config_trajectory_files[key] = resolved;
    new_paths.push_back(resolved);
  }

  for (const fs::path& old_p : old_paths) {
    bool still_referenced = false;
    for (const auto& [_, active_p] : state.config_trajectory_files) {
      if (SameNormalizedPath(old_p, active_p)) {
        still_referenced = true;
        break;
      }
    }
    if (!still_referenced) {
      state.config_files.erase(
          std::remove_if(state.config_files.begin(), state.config_files.end(),
                         [&](const fs::path& cf) {
                           return SameNormalizedPath(cf, old_p);
                         }),
          state.config_files.end());
    }
  }

  std::error_code ec;
  for (const fs::path& new_p : new_paths) {
    const fs::path norm = fs::absolute(new_p, ec).lexically_normal();
    if (ec || !fs::is_regular_file(norm, ec)) continue;
    const bool already = std::any_of(
        state.config_files.begin(), state.config_files.end(),
        [&](const fs::path& cf) { return SameNormalizedPath(cf, norm); });
    if (!already) state.config_files.push_back(norm);
  }
  std::sort(state.config_files.begin(), state.config_files.end());
  RebuildKnownTrajectories(state);
}

void LoadDiskWorkspace(WorkspaceState& state) {
  std::error_code ec;
  const fs::path abs_explicit_config =
      state.options.config_path.empty()
          ? fs::path{}
          : fs::absolute(state.options.config_path, ec).lexically_normal();
  state.robot_dir =
      state.options.robot_dir.empty()
          ? abs_explicit_config.parent_path()
          : fs::absolute(state.options.robot_dir, ec).lexically_normal();
  state.config_path =
      fs::absolute(DiscoverConfigPath(state.robot_dir, abs_explicit_config), ec)
          .lexically_normal();
  state.config_dir = state.config_path.parent_path();
  state.trajectories_dir = state.config_dir / "trajectories";

  std::set<fs::path> tracked_files;
  std::map<std::string, fs::path> subsystem_files;
  auto read_cb = [&](const std::string& path) {
    const fs::path norm = fs::absolute(path, ec).lexically_normal();
    if (!ec && norm != state.config_path) tracked_files.insert(norm);
    auto doc = talos::config::detail::ParseTomlFile(path);
    if (auto sub = doc["subsystem"]["name"].value<std::string>()) {
      subsystem_files.try_emplace(*sub, norm);
    }
    return doc;
  };
  auto data_cb = [&](const std::string& path, const std::string& /*label*/) {
    const fs::path norm = fs::absolute(path, ec).lexically_normal();
    if (!ec && fs::is_regular_file(norm, ec)) tracked_files.insert(norm);
  };

  toml::table resolved = talos::config::ResolveRobotConfig(
      state.config_path.string(), read_cb, data_cb);
  talos::config::RobotConfig cfg = talos::config::ParseRobotConfigTable(
      std::move(resolved), /*validate_hardware=*/false);
  state.config_files.assign(tracked_files.begin(), tracked_files.end());

  std::set<std::string> sub_names;
  for (const auto& [sname, _] : cfg.subsystems) sub_names.insert(sname);
  if (const auto* subs_tbl =
          talos::config::TomlData(cfg)["subsystems"].as_table()) {
    for (const auto& [sname, _] : *subs_tbl) {
      sub_names.insert(std::string(sname.str()));
    }
  }
  state.subsystems.assign(sub_names.begin(), sub_names.end());

  if (cfg.field) {
    state.field = {cfg.field->length_m, cfg.field->width_m};
    state.field_config = *cfg.field;
  } else {
    state.field_config = talos::config::FieldConfig{
        .length_m = state.field.length_m,
        .width_m = state.field.width_m,
    };
  }
  PopulateDynamicsFromConfig(cfg, state);

  const toml::table* chassis_tbl = nullptr;
  if (const auto* sim_tbl =
          talos::config::TomlData(cfg)["simulation"].as_table()) {
    chassis_tbl = (*sim_tbl)["chassis"].as_table();
  }
  const toml::table* dt_geom_tbl = nullptr;
  if (const auto* dt_tbl =
          talos::config::GetSubsystemTable(cfg, "drivetrain")) {
    dt_geom_tbl = (*dt_tbl)["geometry"].as_table();
  }
  std::optional<fs::path> mujoco_robot_model;
  if (cfg.simulation.mujoco && !cfg.simulation.mujoco->robot_model.empty()) {
    mujoco_robot_model = fs::path(cfg.simulation.mujoco->robot_model);
  }
  state.robot_footprint =
      ComputeRobotFootprint(state.dynamics, cfg.simulation.swerve_modules,
                            chassis_tbl, dt_geom_tbl, mujoco_robot_model);

  if (const auto it = subsystem_files.find("autonomous");
      it != subsystem_files.end()) {
    const fs::path rel = it->second.lexically_relative(state.config_dir);
    state.autonomous_toml_path = rel.generic_string();
    state.autonomous_toml_text = ReadWholeFile(it->second);
    state.autonomous_toml_sha256 = Sha256Hex(state.autonomous_toml_text);
  }
  if (const auto it = cfg.trajectories.find("autonomous");
      it != cfg.trajectories.end()) {
    for (const auto& [tname, tpath] : it->second) {
      state.config_trajectories.insert(tname);
      state.config_trajectory_files.emplace(tname, fs::path(tpath));
    }
  }
  if (const auto* auto_tbl =
          talos::config::GetSubsystemTable(cfg, "autonomous")) {
    ParseAutonomousPoses(*auto_tbl, state.poses);
    ParseAutonomousActions(*auto_tbl, state.actions);
    ParseAutonomousRoutines(*auto_tbl, state.routines);
  }

  std::set<fs::path> manifest_seen;
  for (const fs::path& mp : {state.config_dir / "auto_actions.json",
                             state.robot_dir / "auto_actions.json"}) {
    const fs::path norm = mp.lexically_normal();
    if (manifest_seen.insert(norm).second) {
      DiscoverActionManifest(norm, state.actions, state.load_warnings);
    }
  }

  if (const auto layout_path =
          FindVisionLayoutPath(cfg, state.config_dir, subsystem_files)) {
    LoadAprilTagsFile(*layout_path, state.apriltags, state.load_warnings);
  }

  if (fs::is_directory(state.trajectories_dir, ec)) {
    std::vector<fs::path> found;
    for (const auto& entry :
         fs::directory_iterator(state.trajectories_dir, ec)) {
      const std::string fname = entry.path().filename().string();
      if (!fname.ends_with(".path.json")) continue;
      if (entry.is_symlink(ec)) {
        state.load_warnings.push_back("trajectories/" + fname +
                                      ": skipped symlink");
        continue;
      }
      if (!entry.is_regular_file(ec)) continue;
      found.push_back(entry.path());
    }
    std::sort(found.begin(), found.end());
    for (const fs::path& p : found) {
      const std::string text = ReadWholeFile(p);
      const auto parsed = ParseSpatialPathSpec(text, p.filename().string());
      if (!parsed.ok()) {
        state.load_warnings.push_back(parsed.error);
        continue;
      }
      SpatialPathSpec spec = parsed.spec;
      if (spec.name.empty()) {
        std::string stem = p.filename().string();
        constexpr std::string_view kSuffix = ".path.json";
        if (stem.ends_with(kSuffix)) stem.erase(stem.size() - kSuffix.size());
        spec.name = stem;
      }
      const std::string rel =
          p.lexically_relative(state.config_dir).generic_string();
      const std::string canonical = SerializeSpatialPathSpec(spec);
      const std::string disk_sha = Sha256Hex(text);
      state.path_disk_sha256[rel] = disk_sha;
      state.paths.push_back(
          {spec.name, rel, disk_sha, canonical, std::move(spec)});
    }
  }

  if (state.paths.empty()) {
    SpatialPathSpec starter;
    starter.name = "auto_path";
    starter.sample_spacing_m = kStarterSampleSpacing_m;
    starter.default_corridor_m = kStarterCorridor_m;
    starter.default_max_speed_mps = kStarterMaxSpeed_mps;
    starter.default_max_accel_mps2 = kStarterMaxAccel_mps2;
    // Blue drives toward -X. A short field stops the path at the same distance
    // from the Red wall as it starts from the Blue one.
    const double half_length_m = 0.5 * state.field.length_m;
    const auto x_from_blue_wall = [&](double from_wall_m) {
      return half_length_m -
             std::min(state.field.length_m - kStarterStartFromWall_m,
                      from_wall_m);
    };
    starter.waypoints = {
        {half_length_m - kStarterStartFromWall_m, 0.0, std::numbers::pi,
         std::nullopt, std::numbers::pi, kStarterStartTangentStrength, true,
         0.0, std::nullopt},
        {x_from_blue_wall(kStarterMidFromWall_m),
         -std::min(0.5 * state.field.width_m - kStarterEdgeMarginY_m,
                   kStarterMidYOffset_m),
         kStarterMidYaw_rad - std::numbers::pi, std::nullopt, std::nullopt,
         std::nullopt, false, std::nullopt, std::nullopt},
        {x_from_blue_wall(kStarterEndFromWall_m), 0.0, std::numbers::pi,
         std::nullopt, std::nullopt, std::nullopt, true, 0.0, std::nullopt},
    };
    const std::string canon = SerializeSpatialPathSpec(starter);
    state.paths.push_back({starter.name, "trajectories/auto_path.path.json",
                           Sha256Hex(canon), canon, std::move(starter)});
  }

  RebuildKnownTrajectories(state);
  if (state.routines.empty()) {
    state.routines.push_back({"default_auto",
                              {"mpcc " + state.paths.front().name},
                              false,
                              0.0,
                              0.0,
                              0.0});
  }
  state.config_sha256 = ComputeConfigSha256(state);
}

bool ReloadWorkspace(WorkspaceState& state, std::string& out_error) {
  WorkspaceState next;
  next.options = state.options;
  next.demo = state.demo;
  next.save_seq = state.save_seq;
  try {
    if (next.demo) {
      InitDemoWorkspace(next);
    } else {
      LoadDiskWorkspace(next);
    }
  } catch (const std::exception& e) {
    out_error = e.what();
    return false;
  }
  state = std::move(next);
  return true;
}

std::string ComputeConfigSha256(const WorkspaceState& state) {
  if (state.demo || state.config_path.empty() ||
      state.options.bundle_builder_path.empty()) {
    return {};
  }
  std::error_code ec;
  if (!fs::is_regular_file(state.options.bundle_builder_path, ec)) return {};

  std::vector<std::string> argv_storage;
  argv_storage.push_back(state.options.bundle_builder_path.string());
  argv_storage.push_back("--config-sha256");
  argv_storage.push_back("--config");
  argv_storage.push_back(state.config_path.string());
  for (const fs::path& cf : state.config_files) {
    if (fs::is_regular_file(cf, ec)) {
      argv_storage.push_back("--config-file");
      argv_storage.push_back(cf.string());
    }
  }
#ifdef _WIN32
  SECURITY_ATTRIBUTES sa{};
  sa.nLength = sizeof(sa);
  sa.bInheritHandle = TRUE;
  HANDLE rd_handle = nullptr;
  HANDLE wr_handle = nullptr;
  if (!::CreatePipe(&rd_handle, &wr_handle, &sa, 0)) return {};
  ::SetHandleInformation(rd_handle, HANDLE_FLAG_INHERIT, 0);

  STARTUPINFOW si{};
  si.cb = sizeof(si);
  si.dwFlags = STARTF_USESTDHANDLES;
  si.hStdInput = ::GetStdHandle(STD_INPUT_HANDLE);
  si.hStdOutput = wr_handle;
  si.hStdError = ::GetStdHandle(STD_ERROR_HANDLE);

  std::wstring app_name =
      fs::path{argv_storage.front()}.make_preferred().wstring();
  std::wstring cmdline = BuildWinCommandLine(argv_storage);
  std::wstring env_block = BuildWinEnvBlock(state.options.bundle_builder_env);
  PROCESS_INFORMATION pi{};
  const BOOL ok = ::CreateProcessW(app_name.c_str(), cmdline.data(), nullptr,
                                   nullptr, TRUE, CREATE_UNICODE_ENVIRONMENT,
                                   env_block.data(), nullptr, &si, &pi);
  ::CloseHandle(wr_handle);
  if (!ok) {
    ::CloseHandle(rd_handle);
    return {};
  }
  ::CloseHandle(pi.hThread);

  std::string out;
  bool truncated = false;
  std::thread reader([&] {
    char buf[kPipeReadBufBytes];
    for (;;) {
      DWORD got = 0;
      if (!::ReadFile(rd_handle, buf, static_cast<DWORD>(sizeof(buf)), &got,
                      nullptr) ||
          got == 0) {
        break;
      }
      if (out.size() + static_cast<std::size_t>(got) > kBundleStdoutCapBytes) {
        truncated = true;
        break;
      }
      out.append(buf, static_cast<std::size_t>(got));
    }
  });

  const DWORD wait_rc = ::WaitForSingleObject(
      pi.hProcess, static_cast<DWORD>(kConfigHashTimeoutMs));
  bool timed_out = (wait_rc != WAIT_OBJECT_0);
  if (timed_out) {
    ::TerminateProcess(pi.hProcess, 1);
    ::WaitForSingleObject(pi.hProcess, INFINITE);
  }
  reader.join();
  ::CloseHandle(rd_handle);
  DWORD exit_code = 1;
  ::GetExitCodeProcess(pi.hProcess, &exit_code);
  ::CloseHandle(pi.hProcess);
  if (timed_out || truncated || exit_code != 0) return {};
  std::string trimmed = TrimCopy(out);
  return trimmed.size() == kSha256HexLen ? trimmed : std::string{};
#else
  std::vector<char*> argv;
  argv.reserve(argv_storage.size() + 1);
  for (std::string& s : argv_storage) argv.push_back(s.data());
  argv.push_back(nullptr);

  int pipefd[2];
  if (::pipe(pipefd) != 0) return {};
  ScopedFd rd(pipefd[0]);
  ScopedFd wr(pipefd[1]);
  if (!SetFdFlag(rd.get(), F_GETFD, F_SETFD, FD_CLOEXEC) ||
      !SetFdFlag(wr.get(), F_GETFD, F_SETFD, FD_CLOEXEC) ||
      !SetFdFlag(rd.get(), F_GETFL, F_SETFL, O_NONBLOCK)) {
    return {};
  }

  ScopedSpawnFileActions file_actions;
  if (::posix_spawn_file_actions_init(&file_actions.actions) != 0) {
    return {};
  }
  file_actions.initialized = true;
  if (::posix_spawn_file_actions_adddup2(&file_actions.actions, wr.get(),
                                         STDOUT_FILENO) != 0) {
    return {};
  }
  if (rd.get() != STDOUT_FILENO && ::posix_spawn_file_actions_addclose(
                                       &file_actions.actions, rd.get()) != 0) {
    return {};
  }
  if (wr.get() != STDOUT_FILENO && ::posix_spawn_file_actions_addclose(
                                       &file_actions.actions, wr.get()) != 0) {
    return {};
  }

  std::vector<std::string> env_storage =
      BuildSpawnEnvironment(state.options.bundle_builder_env);
  std::vector<char*> envp;
  envp.reserve(env_storage.size() + 1);
  for (std::string& s : env_storage) envp.push_back(s.data());
  envp.push_back(nullptr);

  pid_t pid = -1;
  if (::posix_spawn(&pid, argv[0], &file_actions.actions, nullptr, argv.data(),
                    envp.data()) != 0) {
    return {};
  }
  wr.reset();

  const auto deadline = std::chrono::steady_clock::now() +
                        std::chrono::milliseconds(kConfigHashTimeoutMs);
  std::string out;
  char buf[kPipeReadBufBytes];
  bool eof = false;
  bool timed_out = false;
  bool truncated = false;
  while (!eof && !timed_out && !truncated) {
    const auto now = std::chrono::steady_clock::now();
    if (now >= deadline) {
      timed_out = true;
      break;
    }
    const auto remaining_ms =
        std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now)
            .count();
    const int poll_timeout_ms =
        static_cast<int>(std::max<std::int64_t>(1, remaining_ms));
    struct pollfd pfd {
      rd.get(), POLLIN, 0
    };
    const int poll_rc = ::poll(&pfd, 1, poll_timeout_ms);
    if (poll_rc < 0) {
      if (errno == EINTR) continue;
      break;
    }
    if (poll_rc == 0) {
      timed_out = true;
      break;
    }
    if ((pfd.revents & (POLLIN | POLLHUP | POLLERR)) == 0) {
      continue;
    }
    while (true) {
      const ssize_t n = ::read(rd.get(), buf, sizeof(buf));
      if (n < 0) {
        if (errno == EINTR) continue;
        if (errno == EAGAIN || errno == EWOULDBLOCK) break;
        eof = true;
        break;
      }
      if (n == 0) {
        eof = true;
        break;
      }
      out.append(buf, static_cast<std::size_t>(n));
      if (out.size() > kBundleStdoutCapBytes) {
        truncated = true;
        break;
      }
    }
  }
  rd.reset();

  auto kill_and_reap = [&]() {
    ::kill(pid, SIGKILL);
    int killed_status = 0;
    while (::waitpid(pid, &killed_status, 0) < 0 && errno == EINTR) {
    }
  };

  if (timed_out || truncated) {
    kill_and_reap();
    return {};
  }

  int status = 0;
  while (true) {
    const pid_t waited = ::waitpid(pid, &status, WNOHANG);
    if (waited == pid) break;
    if (waited < 0) {
      if (errno == EINTR) continue;
      kill_and_reap();
      return {};
    }
    if (std::chrono::steady_clock::now() >= deadline) {
      kill_and_reap();
      return {};
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(kChildReapPollMs));
  }
  if (!WIFEXITED(status) || WEXITSTATUS(status) != 0) return {};
  std::string trimmed = TrimCopy(out);
  return trimmed.size() == kSha256HexLen ? trimmed : std::string{};
#endif
}

}  // namespace studio::auto_builder::internal
