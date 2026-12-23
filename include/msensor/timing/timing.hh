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
} // namespace msensor::timing
