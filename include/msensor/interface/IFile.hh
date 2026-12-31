#pragma once

#include <cstddef>
#include <string>

namespace msensor {

/**
 * @brief Adapter to a file interface.
 *
 */
class IFile {
public:
  virtual ~IFile() = default;

  /// Open the underlying file for writing. Throws std::runtime_error if it
  /// cannot.
  virtual void open(const std::string &filename) = 0;
  /// Hand a raw buffer to the OS. Throws std::runtime_error if it cannot.
  virtual void write(const char *data, size_t size) = 0;
  /// Write what the OS still keeps in memory to the disk. May run while another
  /// thread is in write(). Throws std::runtime_error if it cannot.
  virtual void sync() = 0;
  /// Close the file.
  virtual void close() = 0;
};

} // namespace msensor
