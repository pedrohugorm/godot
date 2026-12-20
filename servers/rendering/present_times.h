/**************************************************************************/
/*  present_times.h                                                       */
/**************************************************************************/
/* starfall: when each frame reached the screen, as the display driver    */
/* reports it (Metal: CAMetalDrawable presentedTime). A frame that spans  */
/* two refreshes or more is a missed refresh, whatever its CPU delta.     */
/**************************************************************************/

#pragma once

#include <atomic>
#include <cstdint>

namespace PresentTimes {

// the last presents, oldest overwritten: seconds on the host clock (mach absolute time), 0 for one the display dropped
inline constexpr uint32_t SIZE = 1024;
inline double ring[SIZE] = {};
inline std::atomic<uint64_t> written{ 0 };

// called on whatever thread the driver reports from
inline void record(double p_seconds) {
	const uint64_t i = written.load(std::memory_order_relaxed);
	ring[i % SIZE] = p_seconds;
	written.store(i + 1, std::memory_order_release);
}

} // namespace PresentTimes
