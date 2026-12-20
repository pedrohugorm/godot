/**************************************************************************/
/*  gpu_busy.h                                                            */
/**************************************************************************/
/* starfall: how long the GPU has been busy with the frames' command      */
/* buffers, from the driver's own start and end of each (Metal:           */
/* MTLCommandBuffer GPUStartTime / GPUEndTime). Overlapping buffers count */
/* once. Timestamps between passes miss work on Apple GPUs (a blit's      */
/* start is sampled while the passes before it still run), so a frame's   */
/* GPU time read from them came out at a third of the frame's.            */
/**************************************************************************/

#pragma once

#include <mutex>

namespace GpuBusy {

inline std::mutex mutex;
inline double busy = 0.0; // seconds, all told
inline double last_end = 0.0;

// called on whatever thread the driver reports a finished buffer from
inline void record(double p_start, double p_end) {
	if (!(p_end > p_start) || p_start <= 0.0) {
		return;
	}
	std::lock_guard<std::mutex> lock(mutex);
	const double from = p_start > last_end ? p_start : last_end;
	if (p_end > from) {
		busy += p_end - from;
	}
	if (p_end > last_end) {
		last_end = p_end;
	}
}

inline double total() {
	std::lock_guard<std::mutex> lock(mutex);
	return busy;
}

} // namespace GpuBusy
