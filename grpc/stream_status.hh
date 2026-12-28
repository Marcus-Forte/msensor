#pragma once

#include <string>

#include <grpcpp/support/status.h>

namespace msensor {

/// The server's answer to a stream request for a sensor it does not have.
///
/// An unreachable server gives UNAVAILABLE as well, so clients, also those in
/// other repositories and languages, tell the two apart by this text: keep it.
inline grpc::Status sensorNotAvailable(const std::string &sensor) {
  return {grpc::StatusCode::UNAVAILABLE, sensor + " not available"};
}

/// Whether a stream ended because the server does not have the sensor. A server
/// that does not even have the service answers UNIMPLEMENTED.
inline bool isSensorNotAvailable(const grpc::Status &status) {
  return status.error_code() == grpc::StatusCode::UNIMPLEMENTED ||
         (status.error_code() == grpc::StatusCode::UNAVAILABLE &&
          status.error_message().ends_with(" not available"));
}

} // namespace msensor
