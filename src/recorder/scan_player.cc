#include "msensor/recorder/scan_player.hh"
#include "msensor/log/log.hh"
#include <cerrno>
#include <cstdint>
#include <cstring>
#include <fcntl.h>
#include <limits>
#include <stdexcept>
#include <string>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

namespace msensor {

namespace {
/// RecordingEntry is only a oneof, so a serialized entry starts with the tag of
/// its member: (field number << 3) | 2 (length-delimited), one byte for field
/// numbers below 16. EntryCase values are the field numbers.
bool isKind(const char *data, std::size_t size,
            sensors::RecordingEntry::EntryCase kind) {
  const auto tag =
      static_cast<unsigned char>((static_cast<int>(kind) << 3) | 2);
  return size > 0 && static_cast<unsigned char>(*data) == tag;
}
} // namespace

ScanPlayer::ScanPlayer(const std::filesystem::path &file) : file_(file) {
  const int fd = open(file.c_str(), O_RDONLY | O_CLOEXEC);
  if (fd == -1) {
    if (errno == ENOENT) {
      throw std::runtime_error("File does not exist: " + file.string());
    }
    throw std::runtime_error("Failed to open recording " + file.string() +
                             ": " + std::strerror(errno));
  }

  struct stat file_stat{};
  if (fstat(fd, &file_stat) != 0) {
    const int error = errno;
    close(fd);
    throw std::runtime_error("Failed to stat recording " + file.string() +
                             ": " + std::strerror(error));
  }
  num_bytes_ = static_cast<std::size_t>(file_stat.st_size);
  end_ = num_bytes_;

  // mmap() rejects empty mappings; an empty file simply has no entries.
  if (num_bytes_ > 0) {
    void *memmap = mmap(nullptr, num_bytes_, PROT_READ, MAP_PRIVATE, fd, 0);
    if (memmap == MAP_FAILED) {
      close(fd);
      throw std::runtime_error("Failed to map file into memory.");
    }
    memory_map_ = static_cast<const char *>(memmap);
  }
  // The mapping stays valid after the descriptor is closed.
  close(fd);
}

ScanPlayer::~ScanPlayer() {
  if (memory_map_ != nullptr) {
    munmap(const_cast<char *>(memory_map_), num_bytes_);
  }
}

bool ScanPlayer::next() {
  const char *data = nullptr;
  std::size_t size = 0;
  if (entryAt(offset_, data, size) &&
      entry_.ParseFromArray(data, static_cast<int>(size))) {
    offset_ += sizeof(std::uint64_t) + size;
    return true;
  }
  if (offset_ < end_) { // bytes are left that are not a whole entry
    if (offset_ == 0) {
      throw std::runtime_error("Not a recording, or damaged from its start: " +
                               file_.string());
    }
    log::warn("{}: an entry is not whole, leaving out the last {} of {} bytes",
              file_.string(), num_bytes_ - offset_, num_bytes_);
    end_ = offset_;
    ahead_valid_ = false; // it may have looked past the new end
  }
  return false;
}

void ScanPlayer::reset() {
  offset_ = 0;
  ahead_valid_ = false;
}

bool ScanPlayer::entryAt(std::size_t offset, const char *&data,
                         std::size_t &size) const {
  std::uint64_t stored = 0;
  if (end_ - offset < sizeof(stored)) {
    return false;
  }
  std::memcpy(&stored, memory_map_ + offset, sizeof(stored));
  offset += sizeof(stored);
  if (stored == 0 || stored > end_ - offset ||
      stored > static_cast<std::uint64_t>(std::numeric_limits<int>::max())) {
    return false;
  }
  data = memory_map_ + offset;
  size = static_cast<std::size_t>(stored);
  return true;
}

bool ScanPlayer::contains(sensors::RecordingEntry::EntryCase kind) const {
  const char *data = nullptr;
  std::size_t size = 0;
  for (std::size_t offset = 0; entryAt(offset, data, size);
       offset += sizeof(std::uint64_t) + size) {
    if (isKind(data, size, kind)) {
      return true;
    }
  }
  return false;
}

std::optional<std::uint64_t> ScanPlayer::nextSensorStamp() {
  if (ahead_valid_ && offset_ <= ahead_offset_) {
    return ahead_stamp_;
  }
  ahead_valid_ = true;
  ahead_offset_ = end_;
  ahead_stamp_.reset();

  const char *data = nullptr;
  std::size_t size = 0;
  for (std::size_t offset = offset_; entryAt(offset, data, size);
       offset += sizeof(std::uint64_t) + size) {
    const bool scan = isKind(data, size, sensors::RecordingEntry::kScan);
    if (!scan && !isKind(data, size, sensors::RecordingEntry::kImu)) {
      continue;
    }
    if (ahead_entry_.ParseFromArray(data, static_cast<int>(size))) {
      ahead_offset_ = offset;
      ahead_stamp_ = scan ? ahead_entry_.scan().header().timestamp()
                          : ahead_entry_.imu().header().timestamp();
    }
    break;
  }
  return ahead_stamp_;
}

const sensors::RecordingEntry &ScanPlayer::getLastEntry() const {
  return entry_;
}

} // namespace msensor
