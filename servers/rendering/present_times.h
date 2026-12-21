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

// starfall (0043): the time the window spent covered (the compositor shows none of it; macOS drops its presents and
// holds its drawables back), in microseconds on the OS's tick clock. Test windows open behind the frontmost app
// (GODOT_NO_ACTIVATE), so a window put over them hides frames the game drew on time
inline std::atomic<uint64_t> covered_us{ 0 };
inline std::atomic<uint64_t> covered_from_us{ 0 }; // when it was covered, 0 while it shows

// from the platform's window notifications (main thread)
inline void cover(uint64_t p_now_us, bool p_covered) {
	const uint64_t from = covered_from_us.load(std::memory_order_relaxed);
	if (p_covered && from == 0) {
		covered_from_us.store(p_now_us ? p_now_us : 1, std::memory_order_relaxed);
	} else if (!p_covered && from != 0) {
		covered_us.fetch_add(p_now_us > from ? p_now_us - from : 0, std::memory_order_relaxed);
		covered_from_us.store(0, std::memory_order_relaxed);
	}
}

// all the time covered until now, the stretch going on included
inline uint64_t covered_until(uint64_t p_now_us) {
	const uint64_t from = covered_from_us.load(std::memory_order_relaxed);
	return covered_us.load(std::memory_order_relaxed) + (from != 0 && p_now_us > from ? p_now_us - from : 0);
}

} // namespace PresentTimes
