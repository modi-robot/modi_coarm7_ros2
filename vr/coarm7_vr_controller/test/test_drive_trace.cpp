#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <iterator>

#include "drive_trace.hpp"

namespace coarm7_vr_controller {
namespace {
namespace fs = std::filesystem;
using namespace std::chrono_literals;

class TraceTest : public testing::Test {
 protected:
  void SetUp() override {
    char pattern[] = "/tmp/coarm7-trace-XXXXXX";
    ASSERT_NE(::mkdtemp(pattern), nullptr);
    root = pattern;
    base = root / "limits";
  }
  void TearDown() override {
    if (!root.empty()) fs::remove_all(root);
  }
  fs::path trace_file() const {
    for (const auto& item : fs::directory_iterator(root))
      if (item.path().extension() != ".json") return item.path();
    return {};
  }
  std::string summary() const {
    std::ifstream f(trace_file().string() + ".json");
    return std::string(std::istreambuf_iterator<char>(f), {});
  }
  bool drained(size_t rows) const {
    auto path = trace_file();
    for (int i = 0; i < 200; ++i) {
      if (fs::file_size(path) == rows * sizeof(DriveTrace::Row)) return true;
      std::this_thread::sleep_for(10ms);
    }
    return false;
  }
  void push(DriveTrace& trace, size_t i, unsigned flags = 8) {
    command[1] = static_cast<double>(i);
    trace.record(i * 5000000LL, flags, command, measured);
  }
  fs::path root, base;
  std::vector<double> command = std::vector<double>(14);
  std::vector<double> measured = std::vector<double>(14, .5);
};

TEST_F(TraceTest, StreamsTwentyMinutesWithoutTruncatingOrFreezingOnFault) {
  constexpr size_t n = 20 * 60 * 200;
  {
    DriveTrace trace;
    trace.configure(base);
    for (size_t i = 0; i < n; ++i) {
      push(trace, i, i == 100 ? 4 : 0x90210188u);
      if ((i + 1) % 8000 == 0 && i + 1 < n) { ASSERT_TRUE(drained(i + 1)); }
    }
    EXPECT_FALSE(fs::exists(trace_file().string() + ".json"));
  }
  ASSERT_EQ(fs::file_size(trace_file()), n * sizeof(DriveTrace::Row));
  std::ifstream input(trace_file(), std::ios::binary);
  DriveTrace::Row row{};
  for (size_t i = 0; i < n; ++i) {
    ASSERT_TRUE(input.read(reinterpret_cast<char*>(&row), sizeof(row)));
    ASSERT_EQ(row.sequence, i);
    ASSERT_EQ(row.stamp_ns, i * 5000000LL);
    ASSERT_FLOAT_EQ(row.command[1], static_cast<float>(i));
    ASSERT_FLOAT_EQ(row.feedback[13], .5f);
    ASSERT_EQ(row.flags, i == 100 ? 4 : 0x90210188u);
  }
  EXPECT_EQ(summary(), R"({"version":2,"total":240000,"written":240000,"dropped":0,"first_missing":null,"first_fault":100,"errno":0,"complete":true})" "\n");
}

TEST_F(TraceTest, PartialWritePreservesRowsAndReportsStorageFailure) {
  DriveTrace trace([](int fd, const void* src, size_t n) -> ssize_t {
    const auto offset = ::lseek(fd, 0, SEEK_CUR);
    constexpr off_t limit = 7 * 128 + 11;
    if (offset >= limit) {
      errno = ENOSPC;
      return -1;
    }
    return ::write(fd, src, std::min(n, size_t(limit - offset)));
  });
  trace.configure(base);
  for (size_t i = 0; i < 100; ++i) push(trace, i);
  trace.save();
  trace.save();
  ASSERT_EQ(fs::file_size(trace_file()), 7 * sizeof(DriveTrace::Row));
  EXPECT_EQ(summary(), R"({"version":2,"total":100,"written":7,"dropped":93,"first_missing":7,"first_fault":null,"errno":28,"complete":false})" "\n");
}

TEST_F(TraceTest, BackpressureDropsNewSamplesAndExposesGap) {
  static std::atomic<bool> blocked;
  blocked.store(true);
  DriveTrace trace([](int fd, const void* src, size_t n) -> ssize_t {
    while (blocked.load()) std::this_thread::sleep_for(1ms);
    return ::write(fd, src, n);
  });
  trace.configure(base);
  for (size_t i = 0; i < DriveTrace::capacity + 5; ++i) push(trace, i);
  blocked.store(false);
  ASSERT_TRUE(drained(DriveTrace::capacity));
  push(trace, DriveTrace::capacity + 5);
  trace.save();
  EXPECT_EQ(summary(), R"({"version":2,"total":24006,"written":24001,"dropped":5,"first_missing":24000,"first_fault":null,"errno":0,"complete":false})" "\n");
  std::ifstream input(trace_file(), std::ios::binary);
  DriveTrace::Row row{};
  ASSERT_TRUE(input.read(reinterpret_cast<char*>(&row), sizeof(row)));
  EXPECT_EQ(row.sequence, 0u);
  input.seekg(-static_cast<std::streamoff>(sizeof(row)), std::ios::end);
  ASSERT_TRUE(input.read(reinterpret_cast<char*>(&row), sizeof(row)));
  EXPECT_EQ(row.sequence, 24005u);
}

TEST_F(TraceTest, EmptySessionAndOpenFailureLeaveNoSpuriousTrace) {
  {
    DriveTrace trace;
    EXPECT_THROW(trace.configure(root / "absent" / "limits"), std::system_error);
  }
  {
    DriveTrace trace;
    trace.configure(base);
  }
  EXPECT_TRUE(fs::is_empty(root));
}
}  // namespace
}  // namespace coarm7_vr_controller
