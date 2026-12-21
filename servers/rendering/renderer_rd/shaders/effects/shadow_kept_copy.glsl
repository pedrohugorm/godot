#[vertex]

#version 450

#VERSION_DEFINES

// starfall (0035): a kept shadow map copied into a cascade's atlas rectangle (servers/rendering/shadow_cache.h)

void main() {
	vec2 base_arr[4] = vec2[](vec2(0.0, 0.0), vec2(0.0, 1.0), vec2(1.0, 1.0), vec2(1.0, 0.0));
	gl_Position = vec4(base_arr[gl_VertexIndex] * 2.0 - 1.0, 0.0, 1.0);
}

#[fragment]

#version 450

#VERSION_DEFINES

layout(set = 0, binding = 0) uniform sampler2D kept;

layout(push_constant, std430) uniform Params {
	ivec2 rect_origin; // the cascade's rectangle in the atlas (pixels)
	ivec2 offset; // the window's first texel in the kept map
	ivec2 rect_size; // the cascade's rectangle (pixels): with two splits half as tall as it is wide
	int size; // the kept map's side (texels)
	float a; // the kept depth to the cascade's: a + b * kept
	float b;
	float pad[3];
}
params;

void main() {
	// the atlas texel's world texel is the window's first plus its place in the rectangle. The cascade's projection
	// is square over the window, its rectangle not always (two splits: 4096 x 2048), so an atlas texel's centre is
	// taken to the kept texel under it: (2 at + 1) size / (2 rect), its own row and column where the two agree
	ivec2 at = ivec2(gl_FragCoord.xy) - params.rect_origin;
	ivec2 kept_at = (params.offset + ((2 * at + 1) * params.size) / (2 * params.rect_size)) % params.size;
	float d = texelFetch(kept, kept_at, 0).r;
	gl_FragDepth = clamp(params.a + params.b * d, 0.0, 1.0);
}
