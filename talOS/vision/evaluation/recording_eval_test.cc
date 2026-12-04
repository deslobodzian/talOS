#include <gtest/gtest.h>
#include <sys/wait.h>
#include <unistd.h>

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>
#include <utility>
#include <vector>

namespace talos::vision::evaluation {
namespace {

namespace fs = std::filesystem;

std::string FindRunfile(const std::string& rel_path) {
  if (const char* srcdir = std::getenv("TEST_SRCDIR")) {
    const char* ws = std::getenv("TEST_WORKSPACE");
    const std::string workspace = ws != nullptr ? ws : "_main";
    const fs::path p = fs::path(srcdir) / workspace / rel_path;
    if (fs::exists(p)) return p.string();
    const fs::path p2 = fs::path(srcdir) / rel_path;
    if (fs::exists(p2)) return p2.string();
  }
  return rel_path;
}

struct ProcessResult {
  int exit_code = -1;
  bool signaled = false;
  std::string output;
};

ProcessResult RunBinary(const std::string& bin,
                        const std::vector<std::string>& args) {
  int pipefd[2];
  if (::pipe(pipefd) != 0) return {};
  const pid_t pid = ::fork();
  if (pid == 0) {
    ::close(pipefd[0]);
    ::dup2(pipefd[1], STDOUT_FILENO);
    ::dup2(pipefd[1], STDERR_FILENO);
    ::close(pipefd[1]);
    std::vector<char*> argv;
    argv.reserve(args.size() + 2);
    argv.push_back(const_cast<char*>(bin.c_str()));
    for (const auto& a : args) argv.push_back(const_cast<char*>(a.c_str()));
    argv.push_back(nullptr);
    ::execv(bin.c_str(), argv.data());
    ::_exit(127);
  }
  ::close(pipefd[1]);
  ProcessResult res;
  char buf[4096];
  ssize_t n = 0;
  while ((n = ::read(pipefd[0], buf, sizeof(buf))) > 0) {
    res.output.append(buf, static_cast<std::size_t>(n));
  }
  ::close(pipefd[0]);
  int status = 0;
  ::waitpid(pid, &status, 0);
  if (WIFEXITED(status)) {
    res.exit_code = WEXITSTATUS(status);
  } else if (WIFSIGNALED(status)) {
    res.signaled = true;
    res.exit_code = 128 + WTERMSIG(status);
  }
  return res;
}

// A 640x480 24-bit BMP of tag36h11 ids 0 and 1, 16 px cells (a 128 px
// black square), centred on row 200 at columns 180 - shift_px and
// 460 - shift_px, on gray 200.
void WriteTwoTagBmp(const fs::path& path, int shift_px) {
  constexpr int kW = 640;
  constexpr int kH = 480;
  std::vector<unsigned char> img(static_cast<std::size_t>(kW) * kH, 200);
  auto paint_tag = [&](const char* const rows[10], int cx, int cy, int cell) {
    const int x0 = cx - 5 * cell;
    const int y0 = cy - 5 * cell;
    for (int r = 0; r < 10; ++r) {
      for (int c = 0; c < 10; ++c) {
        const unsigned char val = rows[r][c] == '#' ? 255 : 0;
        for (int dy = 0; dy < cell; ++dy) {
          for (int dx = 0; dx < cell; ++dx) {
            img[static_cast<std::size_t>(y0 + r * cell + dy) * kW +
                static_cast<std::size_t>(x0 + c * cell + dx)] = val;
          }
        }
      }
    }
  };
  static const char* const kTag0[10] = {
      "##########", "#........#", "#.##.#.#.#", "#..###.#.#", "#..##....#",
      "#.#.#....#", "#..#.##..#", "#....#...#", "#........#", "##########",
  };
  static const char* const kTag1[10] = {
      "##########", "#........#", "#.##.##..#", "#..#.###.#", "#.####...#",
      "#..##....#", "#.#.##.#.#", "#...#..#.#", "#........#", "##########",
  };
  paint_tag(kTag0, 180 - shift_px, 200, 16);
  paint_tag(kTag1, 460 - shift_px, 200, 16);

  constexpr std::uint32_t kHeaderSize = 54;
  constexpr std::uint32_t kPixelBytes = kW * kH * 3;
  unsigned char hdr[kHeaderSize] = {};
  hdr[0] = 'B';
  hdr[1] = 'M';
  auto put_u32 = [&](std::size_t off, std::uint32_t v) {
    for (std::size_t b = 0; b < 4; ++b) {
      hdr[off + b] = static_cast<unsigned char>((v >> (8 * b)) & 0xffu);
    }
  };
  put_u32(2, kHeaderSize + kPixelBytes);
  put_u32(10, kHeaderSize);
  put_u32(14, 40);
  put_u32(18, static_cast<std::uint32_t>(kW));
  put_u32(22, static_cast<std::uint32_t>(kH));
  hdr[26] = 1;
  hdr[28] = 24;
  put_u32(34, kPixelBytes);
  std::ofstream bmp(path, std::ios::binary);
  bmp.write(reinterpret_cast<const char*>(hdr), kHeaderSize);
  std::vector<unsigned char> row(static_cast<std::size_t>(kW) * 3);
  for (int y = kH - 1; y >= 0; --y) {
    for (int x = 0; x < kW; ++x) {
      const unsigned char v =
          img[static_cast<std::size_t>(y) * kW + static_cast<std::size_t>(x)];
      row[static_cast<std::size_t>(x) * 3] = v;
      row[static_cast<std::size_t>(x) * 3 + 1] = v;
      row[static_cast<std::size_t>(x) * 3 + 2] = v;
    }
    bmp.write(reinterpret_cast<const char*>(row.data()),
              static_cast<std::streamsize>(row.size()));
  }
}

class RecordingEvalFixture : public ::testing::Test {
 protected:
  void SetUp() override {
    const char* tmpdir = std::getenv("TEST_TMPDIR");
    base_dir_ = fs::path(tmpdir != nullptr ? tmpdir : "/tmp") /
                ("recording_eval_test_" +
                 std::to_string(static_cast<long>(::getpid())));
    frames_dir_ = base_dir_ / "frames";
    fs::remove_all(base_dir_);
    fs::create_directories(frames_dir_);

    const fs::path src_png =
        FindRunfile("talOS/vision/testdata/scene_single_tag0.png");
    ASSERT_TRUE(fs::exists(src_png)) << "Missing: " << src_png;
    fs::copy_file(src_png, frames_dir_ / "frame_0.png");
    fs::copy_file(src_png, frames_dir_ / "frame_1.png");

    std::ofstream ts(frames_dir_ / "timestamps.csv");
    ts << "filename,pts_ns\n"
       << "frame_0.png,1000000000\n"
       << "frame_1.png,1010000000\n";

    const char* bin_env = std::getenv("RECORDING_EVAL_BIN");
    ASSERT_NE(bin_env, nullptr);
    bin_ = FindRunfile(bin_env);
    ASSERT_TRUE(fs::exists(bin_)) << "Missing binary: " << bin_;
  }

  void TearDown() override { fs::remove_all(base_dir_); }

  ProcessResult RunWithMocap(
      const std::string& csv_content,
      const std::string& t_cam_imu = "1,0,0,0,0,1,0,0,0,0,1,0") {
    const fs::path mocap_path = base_dir_ / "mocap.csv";
    {
      std::ofstream out(mocap_path);
      out << csv_content;
    }
    return RunBinary(bin_, {"--frames", frames_dir_.string(), "--intrinsics",
                            "500,500,320,240", "--aprilgrid", "1,1,0.16,0.3",
                            "--decimate", "1", "--threads", "1", "--mocap",
                            mocap_path.string(), "--t-cam-imu", t_cam_imu});
  }

  fs::path base_dir_;
  fs::path frames_dir_;
  std::string bin_;
};

TEST_F(RecordingEvalFixture, MocapCsvRejectsNonNumericFieldsWithoutCrashing) {
  const std::string csv =
      "timestamp,px,py,pz,qw,qx,qy,qz\n"
      "not_a_number,0,0,0,1,0,0,0\n"
      "995000000,bad_x,0,0,1,0,0,0\n"
      "995000000,0,0,0,1,0,0,0\n"
      "1005000000,0,0,0,1,0,0,0\n"
      "1015000000,0,0,0,1,0,0,0\n";
  const auto res = RunWithMocap(csv);
  EXPECT_FALSE(res.signaled) << res.output;
  EXPECT_EQ(res.exit_code, 0) << res.output;
  const std::size_t gt_pos = res.output.find("ground truth (mocap");
  ASSERT_NE(gt_pos, std::string::npos) << res.output;
  EXPECT_EQ(res.output.substr(gt_pos).find("nan"), std::string::npos)
      << res.output;
}

TEST_F(RecordingEvalFixture, MocapCsvRejectsZeroAndNonFiniteQuaternions) {
  const std::string csv =
      "995000000,0,0,0,0,0,0,0\n"
      "1005000000,0,0,0,0,0,0,0\n"
      "1015000000,0,0,0,nan,0,0,0\n";
  const auto res = RunWithMocap(csv);
  EXPECT_FALSE(res.signaled) << res.output;
  EXPECT_EQ(res.exit_code, 0) << res.output;
  const std::size_t gt_pos =
      res.output.find("ground truth: fewer than 2 frames with mocap");
  ASSERT_NE(gt_pos, std::string::npos) << res.output;
  EXPECT_EQ(res.output.substr(gt_pos).find("nan"), std::string::npos)
      << res.output;
}

TEST_F(RecordingEvalFixture, RejectsHostileCliAndCalibrationInputsCleanly) {
  for (const auto& extra_args : std::vector<std::vector<std::string>>{
           {"--frames", frames_dir_.string(), "--intrinsics", "0,500,320,240",
            "--aprilgrid", "1,1,0.16,0.3"},
           {"--frames", frames_dir_.string(), "--intrinsics", "500,500,320,240",
            "--aprilgrid", "1e20,1,0.16,0.3"},
           {"--frames", frames_dir_.string(), "--intrinsics", "500,500,320,240",
            "--aprilgrid", "1,1,0.16,0.3", "--threads", "1e20"},
           {"--frames", frames_dir_.string(), "--intrinsics", "500,500,320,240",
            "--aprilgrid", "1,1,0.16,0.3", "--max-frames", "-1"},
       }) {
    const auto res = RunBinary(bin_, extra_args);
    EXPECT_FALSE(res.signaled) << res.output;
    EXPECT_NE(res.exit_code, 0) << res.output;
  }

  const fs::path bad_pv = base_dir_ / "bad_pv.json";
  {
    std::ofstream out(bad_pv);
    out << R"({"cameraIntrinsics":{"data":["x",0,320,0,500,240,0,0,1]},"distCoeffs":{"data":[0,0,0,0,0]}})";
  }
  const auto pv_res = RunBinary(
      bin_, {"--frames", frames_dir_.string(), "--photonvision-calibration",
             bad_pv.string(), "--aprilgrid", "1,1,0.16,0.3"});
  EXPECT_FALSE(pv_res.signaled) << pv_res.output;
  EXPECT_NE(pv_res.exit_code, 0) << pv_res.output;
}

// Guards: --t-cam-imu takes a 3x4 (12 numbers) or a rigid 4x4 (16, last
// row 0,0,0,1) and refuses any other count or last row, naming the flag,
// rather than reading the first 12 numbers of a mistyped transform.
TEST_F(RecordingEvalFixture, TCamImuAcceptsOnly3x4OrRigid4x4) {
  const std::string csv =
      "995000000,0,0,0,1,0,0,0\n"
      "1015000000,0,0,0,1,0,0,0\n";
  for (const std::string& accepted :
       {std::string("1,0,0,0,0,1,0,0,0,0,1,0"),
        std::string("1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1")}) {
    const auto res = RunWithMocap(csv, accepted);
    EXPECT_EQ(res.exit_code, 0) << accepted << "\n" << res.output;
  }
  for (const auto& [refused, reason] :
       std::vector<std::pair<std::string, std::string>>{
           {"1,0,0,0,0,1,0,0,0,0,1", "expected 12 or 16"},
           {"1,0,0,0,0,1,0,0,0,0,1,0,0", "got 13"},
           {"1,0,0,0,0,1,0,0,0,0,1,0,0,0,0", "got 15"},
           {"1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1,0", "got 17"},
           {"1,0,0,0,0,1,0,0,0,0,1,0,0,0,1,1", "last row"},
           {"1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,2", "last row"}}) {
    const auto res = RunWithMocap(csv, refused);
    EXPECT_FALSE(res.signaled) << res.output;
    EXPECT_EQ(res.exit_code, 2) << refused << "\n" << res.output;
    EXPECT_NE(res.output.find("--t-cam-imu"), std::string::npos) << res.output;
    EXPECT_NE(res.output.find(reason), std::string::npos) << refused << "\n"
                                                          << res.output;
  }
}

TEST_F(RecordingEvalFixture,
       MocapCsvParsesSubnormalDoublesExactStartAndUnsortedRows) {
  // Unsorted timestamps, exact match at times_.front() (1000000000), and
  // subnormal double (1e-320) that sets errno=ERANGE on glibc strtod.
  const std::string csv =
      "1010000000,1e-320,0,0,1,0,0,0\n"
      "1000000000,1e-320,0,0,1,0,0,0\n";
  const auto res = RunWithMocap(csv);
  EXPECT_FALSE(res.signaled) << res.output;
  EXPECT_EQ(res.exit_code, 0) << res.output;
  EXPECT_NE(res.output.find("ground truth (mocap, layout pose held fixed in "
                            "the world): 2 frames"),
            std::string::npos)
      << res.output;
}

TEST_F(RecordingEvalFixture,
       PhotonvisionCalibrationClearsPriorOpencvDistortion) {
  const fs::path pv_path = base_dir_ / "pv8.json";
  {
    std::ofstream out(pv_path);
    out << R"({"cameraIntrinsics":{"data":[500,0,320,0,500,240,0,0,1]},)"
        << R"("distCoeffs":{"data":[0,0,0,0,0,0,0,0]}})";
  }
  const auto res =
      RunBinary(bin_, {"--frames", frames_dir_.string(), "--opencv-distortion",
                       "0,0,0,0,0", "--photonvision-calibration",
                       pv_path.string(), "--aprilgrid", "1,1,0.16,0.3",
                       "--decimate", "1", "--threads", "1"});
  EXPECT_FALSE(res.signaled) << res.output;
  EXPECT_EQ(res.exit_code, 0) << res.output;
}

TEST_F(RecordingEvalFixture, ProjectBehindCameraDoesNotPolluteCornerMetrics) {
  constexpr int kW = 640;
  constexpr int kH = 480;
  std::vector<unsigned char> img(static_cast<std::size_t>(kW) * kH, 200);
  auto paint_tag = [&](const char* const rows[10], int cx, int cy, int cell) {
    const int x0 = cx - 5 * cell;
    const int y0 = cy - 5 * cell;
    for (int r = 0; r < 10; ++r) {
      for (int c = 0; c < 10; ++c) {
        const unsigned char val = rows[r][c] == '#' ? 255 : 0;
        for (int dy = 0; dy < cell; ++dy) {
          for (int dx = 0; dx < cell; ++dx) {
            img[static_cast<std::size_t>(y0 + r * cell + dy) * kW +
                static_cast<std::size_t>(x0 + c * cell + dx)] = val;
          }
        }
      }
    }
  };
  static const char* const kTag0[10] = {
      "##########", "#........#", "#.##.#.#.#", "#..###.#.#", "#..##....#",
      "#.#.#....#", "#..#.##..#", "#....#...#", "#........#", "##########",
  };
  static const char* const kTag1[10] = {
      "##########", "#........#", "#.##.##..#", "#..#.###.#", "#.####...#",
      "#..##....#", "#.#.##.#.#", "#...#..#.#", "#........#", "##########",
  };
  static const char* const kTag2[10] = {
      "##########", "#........#", "#.##.###.#", "#..#..#..#", "#.#......#",
      "#...#..#.#", "#....#...#", "#...###..#", "#........#", "##########",
  };

  // Tags 0 and 1 have 128 px black squares -> range ~3.91 m (<= 8 m, used by
  // MultiTagPoseSolver). Tag 2 has a 48 px black square -> range ~10.4 m
  // (> 8 m, excluded from solver but still valid and in layout).
  paint_tag(kTag0, 180, 200, 16);
  paint_tag(kTag1, 460, 200, 16);
  paint_tag(kTag2, 320, 410, 6);

  const fs::path multi_dir = base_dir_ / "multi_frames";
  fs::create_directories(multi_dir);
  {
    // Uncompressed 24-bit BMP (built into OpenCV with no external codec).
    constexpr std::uint32_t kHeaderSize = 54;
    constexpr std::uint32_t kPixelBytes = kW * kH * 3;
    constexpr std::uint32_t kFileSize = kHeaderSize + kPixelBytes;
    unsigned char hdr[kHeaderSize] = {};
    hdr[0] = 'B';
    hdr[1] = 'M';
    auto put_u32 = [&](std::size_t off, std::uint32_t v) {
      hdr[off] = static_cast<unsigned char>(v & 0xffu);
      hdr[off + 1] = static_cast<unsigned char>((v >> 8) & 0xffu);
      hdr[off + 2] = static_cast<unsigned char>((v >> 16) & 0xffu);
      hdr[off + 3] = static_cast<unsigned char>((v >> 24) & 0xffu);
    };
    put_u32(2, kFileSize);
    put_u32(10, kHeaderSize);
    put_u32(14, 40);
    put_u32(18, static_cast<std::uint32_t>(kW));
    put_u32(22, static_cast<std::uint32_t>(kH));
    hdr[26] = 1;
    hdr[28] = 24;
    put_u32(34, kPixelBytes);
    std::ofstream bmp(multi_dir / "frame_0.bmp", std::ios::binary);
    bmp.write(reinterpret_cast<const char*>(hdr), kHeaderSize);
    std::vector<unsigned char> row(static_cast<std::size_t>(kW) * 3);
    for (int y = kH - 1; y >= 0; --y) {
      for (int x = 0; x < kW; ++x) {
        const unsigned char v =
            img[static_cast<std::size_t>(y) * kW + static_cast<std::size_t>(x)];
        row[static_cast<std::size_t>(x) * 3] = v;
        row[static_cast<std::size_t>(x) * 3 + 1] = v;
        row[static_cast<std::size_t>(x) * 3 + 2] = v;
      }
      bmp.write(reinterpret_cast<const char*>(row.data()),
                static_cast<std::streamsize>(row.size()));
    }
  }
  {
    std::ofstream ts(multi_dir / "timestamps.csv");
    ts << "filename,pts_ns\nframe_0.bmp,1000000000\n";
  }

  // Place tags 0 and 1 in front of the camera (at x=6.0 m) matching their
  // image geometry, and place tag 2 behind the camera (at x=0.5 m) so
  // Project() returns early on p.z() <= 0.05.
  const fs::path layout_path = base_dir_ / "layout.json";
  {
    std::ofstream out(layout_path);
    out << R"({
      "field": {"length": 16.0, "width": 8.0},
      "tags": [
        {"ID": 0, "pose": {"translation": {"x": 6.0, "y": 4.546875, "z": 0.65625},
          "rotation": {"quaternion": {"W": 0.0, "X": 0.0, "Y": 0.0, "Z": 1.0}}}},
        {"ID": 1, "pose": {"translation": {"x": 6.0, "y": 3.453125, "z": 0.65625},
          "rotation": {"quaternion": {"W": 0.0, "X": 0.0, "Y": 0.0, "Z": 1.0}}}},
        {"ID": 2, "pose": {"translation": {"x": 0.5, "y": 4.0, "z": 0.5},
          "rotation": {"quaternion": {"W": 0.0, "X": 0.0, "Y": 0.0, "Z": 1.0}}}}
      ]
    })";
  }

  const auto res =
      RunBinary(bin_, {"--frames", multi_dir.string(), "--intrinsics",
                       "1000,1000,320,240", "--layout", layout_path.string(),
                       "--tag-size-m", "0.5", "--mount", "0,0,0.5,0,0,0",
                       "--decimate", "1", "--threads", "1"});
  EXPECT_FALSE(res.signaled) << res.output;
  EXPECT_EQ(res.exit_code, 0) << res.output;
  EXPECT_NE(res.output.find("multi-tag 1"), std::string::npos) << res.output;
  // Only tags 0 and 1 project in front of the camera; tag 2 must be skipped
  // instead of reading uninitialized Projected::corners.
  EXPECT_NE(
      res.output.find(
          "detected corner vs multi-tag reprojection, worst corner px: n=2 "),
      std::string::npos)
      << res.output;
  EXPECT_NE(res.output.find("; misplaced (> 1/4 side) 0"), std::string::npos)
      << res.output;
}

TEST_F(RecordingEvalFixture, ExpectedInViewCountsTagIdsBeyond999) {
  constexpr int kW = 640;
  constexpr int kH = 480;
  std::vector<unsigned char> img(static_cast<std::size_t>(kW) * kH, 200);
  auto paint_tag = [&](const char* const rows[10], int cx, int cy, int cell) {
    const int x0 = cx - 5 * cell;
    const int y0 = cy - 5 * cell;
    for (int r = 0; r < 10; ++r) {
      for (int c = 0; c < 10; ++c) {
        const unsigned char val = rows[r][c] == '#' ? 255 : 0;
        for (int dy = 0; dy < cell; ++dy) {
          for (int dx = 0; dx < cell; ++dx) {
            img[static_cast<std::size_t>(y0 + r * cell + dy) * kW +
                static_cast<std::size_t>(x0 + c * cell + dx)] = val;
          }
        }
      }
    }
  };
  static const char* const kTag0[10] = {
      "##########", "#........#", "#.##.#.#.#", "#..###.#.#", "#..##....#",
      "#.#.#....#", "#..#.##..#", "#....#...#", "#........#", "##########",
  };
  static const char* const kTag1[10] = {
      "##########", "#........#", "#.##.##..#", "#..#.###.#", "#.####...#",
      "#..##....#", "#.#.##.#.#", "#...#..#.#", "#........#", "##########",
  };
  paint_tag(kTag0, 180, 200, 16);
  paint_tag(kTag1, 460, 200, 16);

  const fs::path multi_dir = base_dir_ / "high_id_frames";
  fs::create_directories(multi_dir);
  {
    constexpr std::uint32_t kHeaderSize = 54;
    constexpr std::uint32_t kPixelBytes = kW * kH * 3;
    constexpr std::uint32_t kFileSize = kHeaderSize + kPixelBytes;
    unsigned char hdr[kHeaderSize] = {};
    hdr[0] = 'B';
    hdr[1] = 'M';
    auto put_u32 = [&](std::size_t off, std::uint32_t v) {
      hdr[off] = static_cast<unsigned char>(v & 0xffu);
      hdr[off + 1] = static_cast<unsigned char>((v >> 8) & 0xffu);
      hdr[off + 2] = static_cast<unsigned char>((v >> 16) & 0xffu);
      hdr[off + 3] = static_cast<unsigned char>((v >> 24) & 0xffu);
    };
    put_u32(2, kFileSize);
    put_u32(10, kHeaderSize);
    put_u32(14, 40);
    put_u32(18, static_cast<std::uint32_t>(kW));
    put_u32(22, static_cast<std::uint32_t>(kH));
    hdr[26] = 1;
    hdr[28] = 24;
    put_u32(34, kPixelBytes);
    std::ofstream bmp(multi_dir / "frame_0.bmp", std::ios::binary);
    bmp.write(reinterpret_cast<const char*>(hdr), kHeaderSize);
    std::vector<unsigned char> row(static_cast<std::size_t>(kW) * 3);
    for (int y = kH - 1; y >= 0; --y) {
      for (int x = 0; x < kW; ++x) {
        const unsigned char v =
            img[static_cast<std::size_t>(y) * kW + static_cast<std::size_t>(x)];
        row[static_cast<std::size_t>(x) * 3] = v;
        row[static_cast<std::size_t>(x) * 3 + 1] = v;
        row[static_cast<std::size_t>(x) * 3 + 2] = v;
      }
      bmp.write(reinterpret_cast<const char*>(row.data()),
                static_cast<std::streamsize>(row.size()));
    }
  }
  {
    std::ofstream ts(multi_dir / "timestamps.csv");
    ts << "filename,pts_ns\nframe_0.bmp,1000000000\n";
  }

  // Tags 0 and 1 establish the multi-tag camera pose; tag 1005 sits in view
  // between them (undetected) so expected-in-view must count it as 2 / 3.
  const fs::path layout_path = base_dir_ / "high_id_layout.json";
  {
    std::ofstream out(layout_path);
    out << R"({
      "field": {"length": 16.0, "width": 8.0},
      "tags": [
        {"ID": 0, "pose": {"translation": {"x": 6.0, "y": 4.546875, "z": 0.65625},
          "rotation": {"quaternion": {"W": 0.0, "X": 0.0, "Y": 0.0, "Z": 1.0}}}},
        {"ID": 1, "pose": {"translation": {"x": 6.0, "y": 3.453125, "z": 0.65625},
          "rotation": {"quaternion": {"W": 0.0, "X": 0.0, "Y": 0.0, "Z": 1.0}}}},
        {"ID": 1005, "pose": {"translation": {"x": 6.0, "y": 4.0, "z": 0.65625},
          "rotation": {"quaternion": {"W": 0.0, "X": 0.0, "Y": 0.0, "Z": 1.0}}}}
      ]
    })";
  }

  const auto res =
      RunBinary(bin_, {"--frames", multi_dir.string(), "--intrinsics",
                       "1000,1000,320,240", "--layout", layout_path.string(),
                       "--tag-size-m", "0.5", "--mount", "0,0,0.5,0,0,0",
                       "--decimate", "1", "--threads", "1"});
  EXPECT_FALSE(res.signaled) << res.output;
  EXPECT_EQ(res.exit_code, 0) << res.output;
  EXPECT_NE(res.output.find("multi-tag 1"), std::string::npos) << res.output;
  EXPECT_NE(res.output.find("expected-in-view detection rate (tags the "
                            "multi-tag pose puts in view, >=12 px): 2 / 3"),
            std::string::npos)
      << res.output;
  EXPECT_NE(res.output.find("1005      0      1"), std::string::npos)
      << res.output;
}

// The mocap truth is world_camera = world_imu * T_cam_imu^-1 (T_cam_imu maps
// IMU coordinates to camera coordinates). The camera translates 0.3125 m
// along its own +x between two frames (the tags 3.90625 m away shift 80 px
// left at fx 1000); T_cam_imu is a 90 degree rotation about the camera's z
// plus 0.2 m along y. The mocap world is camera 1's optical frame, so the
// IMU is at world_camera_i * T_cam_imu: frame 1 at (0, 0.2, 0), frame 2 at
// (0.3125, 0.2, 0), both rotated 90 degrees about z (qw = qz = sqrt(1/2)).
// Composed correctly, the layout's pose in the world is the same in both
// frames: position error 0 mm, up to detection noise. world_imu * T_cam_imu
// (the inverse dropped) moves frame 2's layout by (I - Rz(180)) * 0.3125 x,
// 625 mm; T_cam_imu^-1 * world_imu (the product reversed) by
// (Rz(-90) - I) * 0.3125 x, 442 mm.
TEST_F(RecordingEvalFixture, MocapTruthComposesCameraFromImuOnTheRight) {
  const fs::path dir = base_dir_ / "moving_frames";
  fs::create_directories(dir);
  WriteTwoTagBmp(dir / "frame_0.bmp", 0);
  WriteTwoTagBmp(dir / "frame_1.bmp", 80);
  {
    std::ofstream ts(dir / "timestamps.csv");
    ts << "filename,pts_ns\n"
       << "frame_0.bmp,1000000000\n"
       << "frame_1.bmp,1010000000\n";
  }
  const fs::path layout_path = base_dir_ / "two_tag_layout.json";
  {
    std::ofstream out(layout_path);
    out << R"({
      "field": {"length": 16.0, "width": 8.0},
      "tags": [
        {"ID": 0, "pose": {"translation": {"x": 6.0, "y": 4.546875, "z": 0.65625},
          "rotation": {"quaternion": {"W": 0.0, "X": 0.0, "Y": 0.0, "Z": 1.0}}}},
        {"ID": 1, "pose": {"translation": {"x": 6.0, "y": 3.453125, "z": 0.65625},
          "rotation": {"quaternion": {"W": 0.0, "X": 0.0, "Y": 0.0, "Z": 1.0}}}}
      ]
    })";
  }
  const fs::path mocap_path = base_dir_ / "moving_mocap.csv";
  {
    std::ofstream out(mocap_path);
    out << "1000000000,0,0.2,0,0.7071067811865476,0,0,0.7071067811865476\n"
        << "1010000000,0.3125,0.2,0,0.7071067811865476,0,0,"
           "0.7071067811865476\n";
  }
  const auto res = RunBinary(
      bin_, {"--frames", dir.string(), "--intrinsics", "1000,1000,320,240",
             "--layout", layout_path.string(), "--tag-size-m", "0.5", "--mount",
             "0,0,0.5,0,0,0", "--decimate", "1", "--threads", "1", "--mocap",
             mocap_path.string(), "--t-cam-imu", "0,-1,0,0,1,0,0,0.2,0,0,1,0"});
  ASSERT_EQ(res.exit_code, 0) << res.output;
  const std::string key = "  multi-tag position error: n=2 ";
  const std::size_t at = res.output.find(key);
  ASSERT_NE(at, std::string::npos) << res.output;
  const std::size_t max_at = res.output.find("max=", at);
  ASSERT_NE(max_at, std::string::npos) << res.output;
  const double max_mm = std::strtod(res.output.c_str() + max_at + 4, nullptr);
  // 5 mm: far below the 442 mm the nearer wrong composition gives.
  EXPECT_LT(max_mm, 5.0) << res.output;
}

// One mocap row (EuRoC: t_ns, p xyz, q wxyz) of an IMU at (x, y, 0) turned
// yaw_deg about z.
std::string MocapRow(std::int64_t t_ns, double x, double y, double yaw_deg) {
  const double half = yaw_deg * 3.14159265358979323846 / 360.0;
  char line[256];
  std::snprintf(line, sizeof line, "%lld,%.17g,%.17g,0,%.17g,0,0,%.17g\n",
                static_cast<long long>(t_ns), x, y, std::cos(half),
                std::sin(half));
  return line;
}

// The max= value of the summary line starting with `key`, or -1.
double SummaryMax(const std::string& output, const std::string& key) {
  const std::size_t at = output.find(key);
  if (at == std::string::npos) return -1;
  const std::size_t max_at = output.find("max=", at);
  if (max_at == std::string::npos) return -1;
  return std::strtod(output.c_str() + max_at + 4, nullptr);
}

constexpr const char* kGroundTruthTwoFrames =
    "ground truth (mocap, layout pose held fixed in the world): 2 frames";
constexpr const char* kGroundTruthFewer =
    "ground truth: fewer than 2 frames with mocap";

// The two-tag scene of MocapTruthComposesCameraFromImuOnTheRight, its
// frames at 1.000 s and 1.100 s: the camera moves 0.3125 m along its +x
// between them. With T_cam_imu a 90 degree turn about z plus 0.2 m along y
// (kCamImu), the IMU's true pose is (0, 0.2, 0) at frame 0 and
// (0.3125, 0.2, 0) at frame 1, yaw 90 degrees in both. With T_cam_imu a
// 180 degree turn about z (kCamImuHalfTurn), it is (0, 0, 0) and
// (0.3125, 0, 0), yaw 180 degrees.
class MocapInterpolation : public RecordingEvalFixture {
 protected:
  static constexpr const char* kCamImu = "0,-1,0,0,1,0,0,0.2,0,0,1,0";
  static constexpr const char* kCamImuHalfTurn = "-1,0,0,0,0,-1,0,0,0,0,1,0";

  void SetUp() override {
    RecordingEvalFixture::SetUp();
    scene_ = base_dir_ / "interpolation_frames";
    fs::create_directories(scene_);
    WriteTwoTagBmp(scene_ / "frame_0.bmp", 0);
    WriteTwoTagBmp(scene_ / "frame_1.bmp", 80);
    std::ofstream ts(scene_ / "timestamps.csv");
    ts << "filename,pts_ns\n"
       << "frame_0.bmp,1000000000\n"
       << "frame_1.bmp,1100000000\n";
    std::ofstream layout(base_dir_ / "interpolation_layout.json");
    layout << R"({
      "field": {"length": 16.0, "width": 8.0},
      "tags": [
        {"ID": 0, "pose": {"translation": {"x": 6.0, "y": 4.546875, "z": 0.65625},
          "rotation": {"quaternion": {"W": 0.0, "X": 0.0, "Y": 0.0, "Z": 1.0}}}},
        {"ID": 1, "pose": {"translation": {"x": 6.0, "y": 3.453125, "z": 0.65625},
          "rotation": {"quaternion": {"W": 0.0, "X": 0.0, "Y": 0.0, "Z": 1.0}}}}
      ]
    })";
  }

  ProcessResult Run(const std::string& csv, const std::string& t_cam_imu) {
    const fs::path mocap_path = base_dir_ / "interpolation_mocap.csv";
    {
      std::ofstream out(mocap_path);
      out << csv;
    }
    return RunBinary(
        bin_, {"--frames", scene_.string(), "--intrinsics", "1000,1000,320,240",
               "--layout", (base_dir_ / "interpolation_layout.json").string(),
               "--tag-size-m", "0.5", "--mount", "0,0,0.5,0,0,0", "--decimate",
               "1", "--threads", "1", "--mocap", mocap_path.string(),
               "--t-cam-imu", t_cam_imu});
  }

  fs::path scene_;
};

// Each frame sits a quarter of the way through a 10 ms mocap interval
// whose rows differ in position and yaw, so truth is 0.75 * first row +
// 0.25 * second (yaw interpolates linearly about one axis):
//   frame 0: rows (-0.1, 0.2) yaw 80 and (0.3, 0.2) yaw 120:
//            x = 0.75 * -0.1 + 0.25 * 0.3 = 0, yaw = 60 + 30 = 90;
//   frame 1: rows (0.4125, 0.2) yaw 100 and (0.0125, 0.2) yaw 60:
//            x = 0.309375 + 0.003125 = 0.3125, yaw = 75 + 15 = 90:
// the true poses, so the layout stays put: 0 mm, 0 degrees, up to
// detection noise. Weights swapped (0.25 first, 0.75 second) put frame 0 at
// x 0.2, yaw 110 and frame 1 at x 0.1125, yaw 70: the two layout poses
// differ by 40 degrees. The nearer row instead of interpolating gives yaw
// 80 and 100: 20 degrees.
TEST_F(MocapInterpolation, TruthIsInterpolatedByTimeBetweenTheTwoRows) {
  const std::string csv = MocapRow(997'500'000, -0.1, 0.2, 80) +
                          MocapRow(1'007'500'000, 0.3, 0.2, 120) +
                          MocapRow(1'097'500'000, 0.4125, 0.2, 100) +
                          MocapRow(1'107'500'000, 0.0125, 0.2, 60);
  const auto res = Run(csv, kCamImu);
  ASSERT_EQ(res.exit_code, 0) << res.output;
  ASSERT_NE(res.output.find(kGroundTruthTwoFrames), std::string::npos)
      << res.output;
  const double position_mm =
      SummaryMax(res.output, "  multi-tag position error: n=2 ");
  const double rotation_deg =
      SummaryMax(res.output, "  multi-tag rotation error: n=2 ");
  EXPECT_GE(position_mm, 0.0) << res.output;
  EXPECT_LT(position_mm, 5.0) << res.output;
  EXPECT_GE(rotation_deg, 0.0) << res.output;
  EXPECT_LT(rotation_deg, 1.0) << res.output;
}

// Rotation interpolates the short way across yaw +-180: rows at yaw 170 and
// -170 (quaternions (cos 85, 0, 0, sin 85) and (cos 85, 0, 0, -sin 85), a
// negative dot product) put frame 0, halfway, at yaw 180, its true yaw,
// where frame 1's row is. The long way passes through yaw 0, 180 degrees
// off.
TEST_F(MocapInterpolation, RotationTakesTheShortWayAcrossTheWrap) {
  const std::string csv = MocapRow(995'000'000, 0, 0, 170) +
                          MocapRow(1'005'000'000, 0, 0, -170) +
                          MocapRow(1'100'000'000, 0.3125, 0, 180);
  const auto res = Run(csv, kCamImuHalfTurn);
  ASSERT_EQ(res.exit_code, 0) << res.output;
  ASSERT_NE(res.output.find(kGroundTruthTwoFrames), std::string::npos)
      << res.output;
  const double rotation_deg =
      SummaryMax(res.output, "  multi-tag rotation error: n=2 ");
  EXPECT_GE(rotation_deg, 0.0) << res.output;
  EXPECT_LT(rotation_deg, 1.0) << res.output;
}

// Truth exists only between two rows at most 20 ms apart (exactly 20 ms
// is used, 20 ms + 1 ns is not) and never before the first row or after
// the last. In each case one frame has a row at its own time, so the
// summary shows whether the other got truth.
TEST_F(MocapInterpolation, NoTruthOutsideTheTrackOrAcrossAGapOver20Ms) {
  const std::string frame1 = MocapRow(1'100'000'000, 0.3125, 0.2, 90);
  struct Case {
    const char* name;
    std::string csv;
    const char* expected;
  };
  const Case cases[] = {
      {"rows 20 ms apart",
       MocapRow(995'000'000, 0, 0.2, 90) + MocapRow(1'015'000'000, 0, 0.2, 90) +
           frame1,
       kGroundTruthTwoFrames},
      {"rows 20 ms + 1 ns apart",
       MocapRow(995'000'000, 0, 0.2, 90) + MocapRow(1'015'000'001, 0, 0.2, 90) +
           frame1,
       kGroundTruthFewer},
      {"frame before the first row",
       MocapRow(1'000'000'001, 0, 0.2, 90) + frame1, kGroundTruthFewer},
      {"frame after the last row",
       MocapRow(1'000'000'000, 0, 0.2, 90) +
           MocapRow(1'099'999'999, 0.3125, 0.2, 90),
       kGroundTruthFewer},
  };
  for (const auto& c : cases) {
    SCOPED_TRACE(c.name);
    const auto res = Run(c.csv, kCamImu);
    ASSERT_EQ(res.exit_code, 0) << res.output;
    EXPECT_NE(res.output.find(c.expected), std::string::npos) << res.output;
  }
}

// Guards: recording_eval applies field-rectangle bounds with --layout (and
// reports "field bounds on") and runs in explicit off-field mode without the
// field rectangle on --aprilgrid (reporting "field bounds off (off-field)").
TEST_F(RecordingEvalFixture,
       FieldLayoutEnforcesFieldBoundsAndAprilGridReportsOffFieldMode) {
  const fs::path dir = base_dir_ / "bounds_frames";
  fs::create_directories(dir);
  WriteTwoTagBmp(dir / "frame_0.bmp", 0);
  {
    std::ofstream ts(dir / "timestamps.csv");
    ts << "filename,pts_ns\nframe_0.bmp,1000000000\n";
  }

  // Solved robot x is ~2.09 m: inside a 16x8 m field, outside a 1x8 m field.
  auto write_layout = [&](const fs::path& path, double length_m) {
    std::ofstream out(path);
    out << R"({"field": {"length": )" << length_m << R"(, "width": 8.0},
      "tags": [
        {"ID": 0, "pose": {"translation": {"x": 6.0, "y": 4.546875, "z": 0.65625},
          "rotation": {"quaternion": {"W": 0.0, "X": 0.0, "Y": 0.0, "Z": 1.0}}}},
        {"ID": 1, "pose": {"translation": {"x": 6.0, "y": 3.453125, "z": 0.65625},
          "rotation": {"quaternion": {"W": 0.0, "X": 0.0, "Y": 0.0, "Z": 1.0}}}}
      ]})";
  };
  const fs::path in_bounds_layout = base_dir_ / "in_bounds_layout.json";
  const fs::path out_of_bounds_layout = base_dir_ / "out_of_bounds_layout.json";
  write_layout(in_bounds_layout, 16.0);
  write_layout(out_of_bounds_layout, 1.0);

  const auto in_res = RunBinary(
      bin_, {"--frames", dir.string(), "--intrinsics", "1000,1000,320,240",
             "--layout", in_bounds_layout.string(), "--tag-size-m", "0.5",
             "--mount", "0,0,0.5,0,0,0", "--decimate", "1", "--threads", "1"});
  ASSERT_EQ(in_res.exit_code, 0) << in_res.output;
  EXPECT_NE(in_res.output.find("field bounds on;"), std::string::npos)
      << in_res.output;
  EXPECT_NE(in_res.output.find("frames the node would publish valid: 1"),
            std::string::npos)
      << in_res.output;

  const auto out_res = RunBinary(
      bin_, {"--frames", dir.string(), "--intrinsics", "1000,1000,320,240",
             "--layout", out_of_bounds_layout.string(), "--tag-size-m", "0.5",
             "--mount", "0,0,0.5,0,0,0", "--decimate", "1", "--threads", "1"});
  ASSERT_EQ(out_res.exit_code, 0) << out_res.output;
  EXPECT_NE(out_res.output.find("field bounds on;"), std::string::npos)
      << out_res.output;
  EXPECT_NE(out_res.output.find("frames the node would publish valid: 0"),
            std::string::npos)
      << out_res.output;

  const auto grid_res =
      RunBinary(bin_, {"--frames", frames_dir_.string(), "--intrinsics",
                       "500,500,320,240", "--aprilgrid", "1,1,0.16,0.3",
                       "--decimate", "1", "--threads", "1"});
  ASSERT_EQ(grid_res.exit_code, 0) << grid_res.output;
  EXPECT_NE(grid_res.output.find("field bounds off (off-field);"),
            std::string::npos)
      << grid_res.output;
  EXPECT_NE(grid_res.output.find("frames the node would publish valid: 2"),
            std::string::npos)
      << grid_res.output;
}

}  // namespace
}  // namespace talos::vision::evaluation
