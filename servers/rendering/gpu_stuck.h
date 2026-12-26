/**************************************************************************/
/*  gpu_stuck.h                                                           */
/**************************************************************************/
/* starfall: a wait for the GPU ends when the GPU is done, never before:  */
/* going on after a second, as 4.7.2 does, frees and writes over what the */
/* GPU is still reading, and hands it more work while it is behind. A GPU */
/* that finishes nothing for STUCK_S seconds ends the program instead     */
/* (abort, so its crash log is written): macOS ends the whole login       */
/* session once its window server has waited about 40 s for the same GPU. */
/* STARFALL_GPU_STUCK_S sets another time, to try it.                     */
/**************************************************************************/

#pragma once

#include "core/error/error_macros.h"
#include "core/string/ustring.h"
#include "core/variant/variant.h"

#include <algorithm>
#include <cstdint>
#include <cstdlib>

namespace GpuStuck {

inline constexpr double STUCK_S = 10.0;

inline double after_s() {
	static const double s = [] {
		const char *given = std::getenv("STARFALL_GPU_STUCK_S");
		const double v = given != nullptr ? std::atof(given) : 0.0;
		return v > 0.0 ? v : STUCK_S;
	}();
	return s;
}

// How long one wait is, before it is asked again whether it has been too long.
inline uint32_t slice_ms() {
	return uint32_t(std::clamp(after_s() * 1000.0, 1.0, 1000.0));
}

[[noreturn]] inline void give_up(const char *p_what, double p_waited_s) {
	ERR_PRINT(vformat("GPU STUCK: waited %.3f s for %s, and it is not done. The game ends here, before the system's screen does.", p_waited_s, p_what));
	std::abort();
}

// The GPU gave up on some work: said, where 4.7.2 says nothing.
inline void report_failed(const char *p_what, int64_t p_code, const char *p_why) {
	ERR_PRINT(vformat("GPU FAILED: %s, code %d: %s", p_what, p_code, String::utf8(p_why)));
}

} // namespace GpuStuck
