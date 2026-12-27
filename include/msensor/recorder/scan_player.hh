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

  /// Advance to the next entry; returns false on end-of-file. Throws
  /// std::runtime_error on a truncated or corrupt entry.
  bool next();
  /// Rewind to the first entry.
  void reset();
  /// True if the recording holds at least one entry of `kind`. It walks the
  /// framing and reads only the first byte of each entry (the tag of the oneof
  /// member), so it is cheap; a damaged tail ends the walk without an error
  /// (next() reports it). Does not move the player.
  bool contains(sensors::RecordingEntry::EntryCase kind) const;
  /// Header timestamp of the first LiDAR, IMU or wheel odometry entry after the
  /// current one, or nothing if none follows (or the file is damaged before it;
  /// next() reports that). Does not move the player or change getLastEntry(). The
  /// result is kept until that entry is passed, so asking for every camera
  /// frame of a long run of them walks the run once.
  std::optional<std::uint64_t> nextSensorStamp();

  /// Retrieve the last decoded entry.
  const sensors::RecordingEntry &getLastEntry() const;

private:
  /// The serialized entry whose framing starts at `offset`; false at the end
  /// of the file or if it is truncated.
  bool entryAt(std::size_t offset, const char *&data, std::size_t &size) const;

  const char *memory_map_ = nullptr;
  std::size_t offset_ = 0;
  std::size_t num_bytes_ = 0;
  sensors::RecordingEntry entry_;

  // Result of the last look-ahead, valid while offset_ <= ahead_offset_.
  bool ahead_valid_ = false;
  std::size_t ahead_offset_ = 0; // of the entry found, or the end of the file
  std::optional<std::uint64_t> ahead_stamp_;
  sensors::RecordingEntry ahead_entry_; // reused: keeps its capacity
};
} // namespace msensor
