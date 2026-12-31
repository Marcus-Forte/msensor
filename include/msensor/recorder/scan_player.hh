#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <optional>

#include <recording.pb.h>

namespace msensor {

/**
 * @brief Sequentially replays recorded scans from disk.
 *
 * The recording is memory-mapped read-only for the lifetime of the player.
 * Each entry on disk is a native-endian `uint64_t` byte count followed by a
 * serialized `sensors::RecordingEntry` (the format ScanRecorder writes).
 * The recording ends before the first entry that is not whole, as a power cut
 * leaves one; what follows it is left out.
 * Not thread-safe; the player is not copyable.
 */
class ScanPlayer {
public:
  /// Open a recording file for playback. Throws std::runtime_error if the file
  /// cannot be opened or mapped. An empty file is a recording with no entries.
  explicit ScanPlayer(const std::filesystem::path &file);
  ~ScanPlayer();

  ScanPlayer(const ScanPlayer &) = delete;
  ScanPlayer &operator=(const ScanPlayer &) = delete;

  /// Advance to the next entry; returns false at the end of the recording, and
  /// logs a warning the first time if bytes are left there. Throws
  /// std::runtime_error if not even the first entry is whole: the file is no
  /// recording.
  bool next();
  /// Rewind to the first entry.
  void reset();
  /// True if the recording holds at least one entry of `kind`. It walks the
  /// framing and reads only the first byte of each entry (the tag of the oneof
  /// member), so it is cheap; it stops at the end of the recording, without a
  /// warning. Does not move the player.
  bool contains(sensors::RecordingEntry::EntryCase kind) const;
  /// Header timestamp of the first LiDAR or IMU entry after the current one,
  /// or nothing if none follows before the end of the recording. Does not move
  /// the player or change getLastEntry(). The result is kept until that entry
  /// is passed, so asking for every camera frame of a long run of them walks
  /// the run once.
  std::optional<std::uint64_t> nextSensorStamp();

  /// Retrieve the last decoded entry.
  const sensors::RecordingEntry &getLastEntry() const;

private:
  /// The serialized entry whose framing starts at `offset`; false at the end of
  /// the recording, or if there is no whole frame there: too few bytes, or a
  /// size of 0 (a hole of zeros) or above INT_MAX. Whether the bytes parse is
  /// seen by next().
  bool entryAt(std::size_t offset, const char *&data, std::size_t &size) const;

  std::filesystem::path file_;
  const char *memory_map_ = nullptr;
  std::size_t offset_ = 0;
  std::size_t num_bytes_ = 0; // of the file
  std::size_t end_ = 0;       // of the recording; next() may move it down
  sensors::RecordingEntry entry_;

  // Result of the last look-ahead, valid while offset_ <= ahead_offset_.
  bool ahead_valid_ = false;
  std::size_t ahead_offset_ = 0; // of the entry found, or the end
  std::optional<std::uint64_t> ahead_stamp_;
  sensors::RecordingEntry ahead_entry_; // reused: keeps its capacity
};
} // namespace msensor
