#pragma once

#include "msensor/interface/IFile.hh"

namespace msensor {
/**
 * @brief Filesystem-backed implementation of `IFile`, on a file descriptor.
 * Errors are std::system_error.
 */
class File : public IFile {
public:
  File() = default;
  ~File() override;
  File(const File &) = delete;
  File &operator=(const File &) = delete;

  /// Open (truncate) a file for binary output.
  void open(const std::string &filename) override;
  /// what() of a failure is the system's text alone.
  void write(const char *data, size_t size) override;
  /// fdatasync(); what() of a failure is the system's text alone.
  void sync() override;
  void close() override;

private:
  int fd_ = -1;
};
} // namespace msensor
