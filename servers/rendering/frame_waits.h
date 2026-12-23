/**************************************************************************/
/*  frame_waits.h                                                         */
/**************************************************************************/
/* starfall: what a late frame waited for. With STARFALL_FRAME_WAITS=1    */
/* the display driver notes when the main thread waited for the GPU's     */
/* fence and for a drawable, when each command buffer was committed and   */
/* when the GPU ran it, and when each frame reached the screen. A frame   */
/* shown more than one and a half refreshes of 60 Hz after the one before */
/* prints everything around it, on one clock (mach absolute time, which   */
/* Metal's GPU and present times use). Without it: a test of a bool.      */
/**************************************************************************/

#pragma once

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <mutex>

namespace FrameWaits {

enum Kind {
	FENCE, // a: from, b: to
	DRAWABLE, // a: from, b: to
	BUFFER, // a: committed, b: the GPU started, c: the GPU ended
	COPY, // the same, for the copy into the drawable
	SHOWN, // a: when it reached the screen, 0 if dropped; b: when the driver said so
	MADE, // a large resource made off the main thread, and made resident there: a: from, b: to, c: its bytes
	MADE_MAIN, // the same on the main thread, not made resident ahead: the first buffer that uses it waits for it
};

struct Event {
	Kind kind;
	double a, b, c;
};

inline constexpr uint32_t SIZE = 1024;
inline std::mutex mutex;
inline Event ring[SIZE] = {};
inline uint64_t written = 0;
inline double last_shown = 0.0;
inline double print_at = 0.0; // when the events after a late frame are in too; 0: nothing to print
inline double late_at = 0.0;

inline bool on() {
	static const bool is_on = std::getenv("STARFALL_FRAME_WAITS") != nullptr;
	return is_on;
}

// on whatever thread it happened
inline void note(Kind p_kind, double p_a, double p_b, double p_c = 0.0) {
	if (!on()) {
		return;
	}
	std::lock_guard<std::mutex> lock(mutex);
	ring[written++ % SIZE] = { p_kind, p_a, p_b, p_c };
	if (p_kind == SHOWN && p_a > 0.0) {
		if (last_shown > 0.0 && p_a - last_shown > 0.025 && print_at == 0.0) {
			late_at = p_a;
			print_at = p_b + 0.1;
		}
		last_shown = p_a;
	}
}

// once a frame, on the main thread
inline void print_late(double p_now) {
	if (!on()) {
		return;
	}
	std::lock_guard<std::mutex> lock(mutex);
	if (print_at == 0.0 || p_now < print_at) {
		return;
	}
	static const char *names[] = { "fence", "drawable", "buffer", "copy", "shown", "made off main", "made on main" };
	std::printf("[frame waits] a frame came late; ms from when it was shown (%.4f):\n", late_at);
	for (uint64_t i = written > SIZE ? written - SIZE : 0; i < written; i++) {
		const Event &e = ring[i % SIZE];
		if (e.a != 0.0 && (e.a < late_at - 0.15 || e.a > late_at + 0.05)) {
			continue;
		}
		const double a = (e.a - late_at) * 1000.0, b = (e.b - late_at) * 1000.0, c = (e.c - late_at) * 1000.0;
		if (e.kind == BUFFER || e.kind == COPY) {
			std::printf("[frame waits]   %-8s committed %8.2f, GPU %8.2f to %8.2f (%.2f)\n", names[e.kind], a, b, c, c - b);
		} else if (e.kind == MADE || e.kind == MADE_MAIN) {
			std::printf("[frame waits]   %s %8.2f to %8.2f, %.1f MB\n", names[e.kind], a, b, e.c / 1e6);
		} else if (e.kind == SHOWN) {
			if (e.a == 0.0) {
				std::printf("[frame waits]   dropped, said at %8.2f\n", b);
			} else {
				std::printf("[frame waits]   shown    %8.2f, said at %8.2f\n", a, b);
			}
		} else {
			std::printf("[frame waits]   %-8s %8.2f to %8.2f (%.2f)\n", names[e.kind], a, b, b - a);
		}
	}
	std::fflush(stdout);
	print_at = 0.0;
}

} // namespace FrameWaits
