#pragma once

#include <cstdint>

namespace msensor::timing {

/**
 * @brief Get current time in microseconds. Uses the monotonic (steady) clock,
 *        not wall-clock time.
 *
 * @return uint64_t time in microseconds.
 */
uint64_t getNowUs();

/**
 * @brief Get current time in nanoseconds. Uses the monotonic (steady) clock,
 *        not wall-clock time.
 *
 * @return uint64_t time in nanoseconds.
 */
uint64_t getNowNs();

/**
 * @brief Get current wall-clock time in nanoseconds since the Unix epoch.
 * Unlike the times above it can be compared with other devices that follow this
 *        host's clock (e.g. a Mid360 over PTP), but it may be adjusted, also
 *        backwards.
 *
 * @return uint64_t time in nanoseconds.
 */
uint64_t getWallClockNs();
} // namespace msensor::timing
