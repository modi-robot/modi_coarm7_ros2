#pragma once

#include <fcntl.h>
#include <pthread.h>
#include <sys/statvfs.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>
#include <string>
#include <system_error>
#include <thread>
#include <vector>

namespace coarm7_vr_controller {

// One row per update. The previous command is a controller target, not a
// CAN acknowledgement. The RT producer never waits, allocates or does I/O.
class DriveTrace {
 public:
  struct Row {
    int64_t stamp_ns;
    uint32_t sequence, flags;
    std::array<float, 14> command, feedback;
  };
  static_assert(sizeof(Row) == 128);
  static_assert(std::atomic<uint64_t>::is_always_lock_free);
  static constexpr size_t capacity = 120 * 200;  // backlog, not session length
  using Write = ssize_t (*)(int, const void*, size_t);
  explicit DriveTrace(Write write_fn = ::write) : write_(write_fn) {}
  ~DriveTrace() { save(); }

  // Non-RT lifecycle thread. The file is readable after a crash, but only a
  // matching .json written on orderly shutdown certifies its completeness.
  void configure(const std::string& file) {
    if (!rows_.empty()) throw std::logic_error("Trace already configured");
    rows_.resize(capacity);
    path_ = file + ".commands-XXXXXX";
    fd_ = ::mkostemp(path_.data(), O_CLOEXEC);
    if (fd_ < 0) throw std::system_error(errno, std::generic_category(), "Trace open");
    pthread_attr_t attr;
    int rc = ::pthread_attr_init(&attr);
    if (!rc) {
      sched_param param{};
      rc = ::pthread_attr_setstacksize(&attr, 512 * 1024);
      if (!rc) rc = ::pthread_attr_setinheritsched(&attr, PTHREAD_EXPLICIT_SCHED);
      if (!rc) rc = ::pthread_attr_setschedpolicy(&attr, SCHED_OTHER);
      if (!rc) rc = ::pthread_attr_setschedparam(&attr, &param);
      if (!rc) rc = ::pthread_create(&writer_, &attr, [](void* self) -> void* {
        static_cast<DriveTrace*>(self)->drain();
        return nullptr;
      }, this);
      ::pthread_attr_destroy(&attr);
    }
    if (rc) {
      ::close(fd_);
      ::unlink(path_.c_str());
      fd_ = -1;
      throw std::system_error(rc, std::generic_category(), "Trace worker");
    }
  }

  void record(int64_t stamp, unsigned flags, const std::vector<double>& command,
              const std::vector<double>& measured) noexcept {
    if (fd_ < 0) return;
    const uint64_t seq = total_++;
    if ((flags & 4u) && first_fault_ == none) first_fault_ = seq;
    const uint64_t head = head_.load(std::memory_order_relaxed);
    if (head - tail_.load(std::memory_order_acquire) >= capacity) {
      if (first_drop_ == none) first_drop_ = seq;
      return;  // never overwrite rows the writer is using
    }
    auto& row = rows_[head % capacity];
    row.stamp_ns = stamp;
    row.sequence = static_cast<uint32_t>(seq);
    row.flags = flags;
    for (int i = 0; i < 14; ++i) {
      row.command[i] = static_cast<float>(command[i]);
      row.feedback[i] = static_cast<float>(measured[i]);
    }
    head_.store(head + 1, std::memory_order_release);
  }

  // Only after update has stopped, at controller cleanup or unload.
  void save() noexcept {
    if (fd_ < 0) return;
    stop_.store(true, std::memory_order_release);
    ::pthread_join(writer_, nullptr);
    if (::close(fd_) < 0) error(errno);
    fd_ = -1;
    if (!total_ && !error_) {
      ::unlink(path_.c_str());
      return;
    }
    if (written_ != total_)
      std::fprintf(stderr, "VR trace incomplete: %llu of %llu rows saved in %s\n",
                   static_cast<unsigned long long>(written_),
                   static_cast<unsigned long long>(total_), path_.c_str());
    try {
      if (summary()) return;
    } catch (...) {}
    std::fprintf(stderr, "VR trace summary unavailable: %s\n", path_.c_str());
  }

 private:
  static constexpr uint64_t none = UINT64_MAX;
  void error(int code) noexcept {
    if (error_) return;
    error_ = code;
    std::fprintf(stderr, "VR trace storage error %d: %s\n", code, path_.c_str());
  }

  static size_t append(Write fn, int fd, const void* src, size_t size) noexcept {
    const char* data = static_cast<const char*>(src);
    size_t n = 0;
    while (n < size) {
      const auto rc = fn(fd, data + n, size - n);
      if (rc < 0 && errno == EINTR) continue;
      if (!rc) errno = EIO;
      if (rc <= 0) break;
      n += static_cast<size_t>(rc);
    }
    return n;
  }

  void drain() noexcept {
    using namespace std::chrono_literals;
    using Clock = std::chrono::steady_clock;
    auto check = Clock::time_point{};
    auto sync = Clock::now() + 5s;
    for (;;) {
      // Read stop before head so shutdown observes even the last batch.
      const bool stop = stop_.load(std::memory_order_acquire);
      const uint64_t end = head_.load(std::memory_order_acquire);
      if (written_ == end) {
        if (stop) break;
        std::this_thread::sleep_for(10ms);
        continue;
      }
      const auto now = Clock::now();
      if (now >= check) {
        // Leave room for shutdown logs and preserve the already written prefix.
        struct statvfs space{};
        if (::fstatvfs(fd_, &space) < 0) return error(errno);
        if (space.f_bavail * space.f_frsize < 64ULL * 1024 * 1024)
          return error(ENOSPC);
        check = now + 1s;
      }
      const size_t start = written_ % capacity;
      const size_t count = std::min<size_t>(capacity - start, end - written_);
      const size_t bytes = count * sizeof(Row);
      const size_t n = append(write_, fd_, &rows_[start], bytes);
      written_ += n / sizeof(Row);
      if (n != bytes) {
        error(errno);
        if (n % sizeof(Row) && ::ftruncate(fd_, written_ * sizeof(Row)) < 0)
          std::fprintf(stderr, "VR trace has a partial final row: %s\n", path_.c_str());
        return;
      }
      tail_.store(written_, std::memory_order_release);
      if (now >= sync) {
        if (::fdatasync(fd_) < 0) return error(errno);
        sync = now + 5s;
      }
    }
    if (::fdatasync(fd_) < 0) error(errno);
  }

  bool summary() const {
    const auto number = [](uint64_t n) {
      return n == none ? std::string("null") : std::to_string(n);
    };
    const auto first = total_ == written_ ? none : std::min(written_, first_drop_);
    const std::string text =
        "{\"version\":2,\"total\":" + number(total_) +
        ",\"written\":" + number(written_) +
        ",\"dropped\":" + number(total_ - written_) +
        ",\"first_missing\":" + number(first) +
        ",\"first_fault\":" + number(first_fault_) +
        ",\"errno\":" + std::to_string(error_) +
        ",\"complete\":" + (first == none && !error_ ? "true" : "false") + "}\n";
    const auto final = path_ + ".json", temp = final + ".part";
    const int fd = ::open(temp.c_str(), O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC, 0600);
    if (fd < 0) return false;
    const bool ok = append(::write, fd, text.data(), text.size()) == text.size() &&
                    ::fdatasync(fd) == 0;
    return ::close(fd) == 0 && ok && ::rename(temp.c_str(), final.c_str()) == 0;
  }

  const Write write_;
  int fd_ = -1, error_ = 0;
  std::string path_;
  std::vector<Row> rows_;
  pthread_t writer_{};
  std::atomic<bool> stop_{false};
  // Producer and consumer own separate counters. Only the lifecycle thread
  // combines them, after both have stopped.
  alignas(64) std::atomic<uint64_t> head_{0};
  uint64_t total_ = 0, first_fault_ = none, first_drop_ = none;
  alignas(64) std::atomic<uint64_t> tail_{0};
  uint64_t written_ = 0;
};

}  // namespace coarm7_vr_controller
