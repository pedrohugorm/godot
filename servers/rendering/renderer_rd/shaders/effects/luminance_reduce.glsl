#[compute]

#version 450

#VERSION_DEFINES

#define BLOCK_SIZE 8

layout(local_size_x = BLOCK_SIZE, local_size_y = BLOCK_SIZE, local_size_z = 1) in;

shared float tmp_data[BLOCK_SIZE * BLOCK_SIZE];

#ifdef READ_TEXTURE

//use for main texture
layout(set = 0, binding = 0) uniform sampler2D source_texture;

#else

//use for intermediate textures
layout(r32f, set = 0, binding = 0) uniform restrict readonly image2D source_luminance;

#endif

layout(r32f, set = 1, binding = 0) uniform restrict writeonly image2D dest_luminance;

#ifdef WRITE_LUMINANCE
layout(set = 2, binding = 0) uniform sampler2D prev_luminance;
#endif

layout(push_constant, std430) uniform Params {
	ivec2 source_size;
	float max_luminance;
	float min_luminance;
	float exposure_adjust;
	int covers; // starfall: how many drawn pixels a source texel stands for on each axis (1, 8, 64...)
	ivec2 full_size; // starfall: the drawn pixels
}
params;

// starfall: how many drawn pixels a block of p_covers pixels a side stands for: all of them, or what is left at the right and bottom edges
float pixels_in(ivec2 p_block, int p_covers) {
	ivec2 size = clamp(params.full_size - p_block * p_covers, ivec2(0), ivec2(p_covers));
	return float(size.x) * float(size.y);
}

void main() {
	uint t = gl_LocalInvocationID.y * BLOCK_SIZE + gl_LocalInvocationID.x;
	ivec2 pos = ivec2(gl_GlobalInvocationID.xy);

	// starfall: inside on both axes (any() read past the right or bottom edge whenever the other axis was inside)
	if (all(lessThan(pos, params.source_size))) {
#ifdef READ_TEXTURE
		vec3 v = texelFetch(source_texture, pos, 0).rgb;
		tmp_data[t] = max(v.r, max(v.g, v.b));
#else
		// starfall: weighed by its pixels. As much for a last block of a few rows as for a whole one gave those rows up to a third
		// of the exposure, and another share at each size the view is drawn at.
		tmp_data[t] = imageLoad(source_luminance, pos).r * pixels_in(pos, params.covers);
#endif
	} else {
		tmp_data[t] = 0.0;
	}

	groupMemoryBarrier();
	barrier();

	uint size = (BLOCK_SIZE * BLOCK_SIZE) >> 1;

	do {
		if (t < size) {
			tmp_data[t] += tmp_data[t + size];
		}
		groupMemoryBarrier();
		barrier();

		size >>= 1;
	} while (size >= 1);

	if (t == 0) {
		pos /= ivec2(BLOCK_SIZE);
		float avg = tmp_data[0] / pixels_in(pos, params.covers * BLOCK_SIZE);
#ifdef WRITE_LUMINANCE
		float prev_lum = texelFetch(prev_luminance, ivec2(0, 0), 0).r; //1 pixel previous exposure
		avg = clamp(prev_lum + (avg - prev_lum) * params.exposure_adjust, params.min_luminance, params.max_luminance);
#endif
		imageStore(dest_luminance, pos, vec4(avg));
	}
}
