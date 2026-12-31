#include "msensor/file/file.hh"

#include <cerrno>
#include <fcntl.h>
#include <system_error>
#include <unistd.h>

namespace msensor {
File::~File() { File::close(); }

void File::open(const std::string &filename) {
  close();
  fd_ =
      ::open(filename.c_str(), O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0666);
  if (fd_ < 0) {
    throw std::system_error(errno, std::system_category(),
                            "Unable to open file for writing: " + filename);
  }
}

void File::write(const char *data, size_t size) {
  while (size > 0) {
    const ssize_t written = ::write(fd_, data, size);
    if (written < 0) {
      if (errno == EINTR) {
        continue;
      }
      throw std::system_error(errno, std::system_category());
    }
    data += written;
    size -= static_cast<size_t>(written);
  }
}

void File::sync() {
  if (::fdatasync(fd_) != 0) {
    throw std::system_error(errno, std::system_category());
  }
}

void File::close() {
  if (fd_ >= 0) {
    // The result is not looked at: what has to be on the disk was synced.
    ::close(fd_);
    fd_ = -1;
  }
}

} // namespace msensor
