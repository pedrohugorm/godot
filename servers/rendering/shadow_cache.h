/**************************************************************************/
/*  shadow_cache.h                                                        */
/**************************************************************************/
/* starfall (0035): a directional light's cascades drawn over kept maps.  */
/* What never moves (instances set shadow_cached) is drawn into a kept    */
/* depth map of each cascade once, a toroidal window anchored to world    */
/* texels in the light's axes, and only where the game says (strips the   */
/* window moved into, rectangles something static changed in). Each frame */
/* the kept map is copied into the cascade's atlas rectangle, its depth   */
/* remapped to the cascade's range, and the other casters are drawn over  */
/* it. The game decides the windows, the rectangles and when a map is     */
/* whole (Render/ShadowCache); the engine draws what it is told.          */
/**************************************************************************/

#pragma once

#include "core/math/basis.h"
#include "core/math/plane.h"
#include "core/math/projection.h"
#include "core/math/transform_3d.h"
#include "core/templates/local_vector.h"

namespace ShadowCache {

// the most rectangles a cascade draws into its kept maps in a frame: five groups (the game's ShadowCache.Group), each
// split in at most four where its map wraps
static constexpr int MAX_RECTS = 20;

// a rectangle of world texels to draw into a kept map: [u0, u1) x [v0, v1) in the map's light axes, texel units. The
// game splits one where the map wraps: each lies whole within the map's texture, from (wrap(u0), wrap(v0)).
struct Rect {
	int map = 0;
	int64_t u0 = 0, v0 = 0, u1 = 0, v1 = 0;
	int cluster_view = 0;
};

// a kept map: the light axes it was drawn in and its depth range along the light (z_top the side toward the light, the
// range down from it)
struct Map {
	Basis basis;
	double z_top = 0.0;
	double range = 1.0;
};

struct Cascade {
	bool on = false;
	// the light axes the cascade is drawn in, when the game gives its own (a basis stepped behind the turning light:
	// its shadows move a texel at a time, not with every frame's turn); kept maps or not
	bool has_basis = false;
	Basis basis;
	double texel = 1.0; // metres
	int64_t u0 = 0, v0 = 0; // the cascade's window, its first texel in the light's axes
	double z_top = 0.0; // the cascade's own depth range: from z_top along the light's z, down range
	double range = 1.0;
	int copy_from = -1; // the kept map copied into the cascade before its other casters, -1 none
	Map maps[2];
	LocalVector<Rect> rects;
};

struct Light {
	int cascade_count = 0;
	Cascade cascades[4];
};

// the light-space box of a rectangle of a kept map: its four sides and the far side away from the light (casters past
// the receivers do not cast on them), open toward the light
inline Vector<Plane> rect_planes(const Map &p_map, double p_texel, const Rect &p_rect) {
	const Vector3 x = p_map.basis.get_column(Vector3::AXIS_X).normalized();
	const Vector3 y = p_map.basis.get_column(Vector3::AXIS_Y).normalized();
	const Vector3 z = p_map.basis.get_column(Vector3::AXIS_Z).normalized();
	Vector<Plane> planes;
	planes.resize(6);
	planes.write[0] = Plane(x, p_rect.u1 * p_texel);
	planes.write[1] = Plane(-x, -(p_rect.u0 * p_texel));
	planes.write[2] = Plane(y, p_rect.v1 * p_texel);
	planes.write[3] = Plane(-y, -(p_rect.v0 * p_texel));
	planes.write[4] = Plane(z, p_map.z_top + 1e6);
	planes.write[5] = Plane(-z, -(p_map.z_top - p_map.range));
	return planes;
}

// a world texel's place in a kept map of p_size texels a side
inline int64_t wrap(int64_t p_t, int64_t p_size) {
	const int64_t m = p_t % p_size;
	return m < 0 ? m + p_size : m;
}

// the camera that draws a rectangle of a kept map (0046): the whole map's, over the block of p_size x p_size world
// texels the rectangle lies in (rectangles never cross where the map wraps), at the map's top, looking down the light.
// Drawn with the map as its viewport and the rectangle as its scissor, a texel's depth and coverage are the same
// whichever rectangle redraws it, as Nanite rasterizes every page of a virtual shadow map with the map's one
// projection, moved to its physical page by whole texels (NaniteRasterizer.usf, Raster.vTranslation). A camera of the
// rectangle's own rounded a texel's coverage differently with each partition: a map redrawn in pieces was not the
// map drawn whole (1 px, building_rooms_miss_nothing).
inline void rect_camera(const Map &p_map, double p_texel, const Rect &p_rect, int64_t p_size, Projection &r_projection, Transform3D &r_transform) {
	const Vector3 x = p_map.basis.get_column(Vector3::AXIS_X).normalized();
	const Vector3 y = p_map.basis.get_column(Vector3::AXIS_Y).normalized();
	const Vector3 z = p_map.basis.get_column(Vector3::AXIS_Z).normalized();
	const double half = p_size * p_texel * 0.5;
	const int64_t bu = p_rect.u0 - wrap(p_rect.u0, p_size), bv = p_rect.v0 - wrap(p_rect.v0, p_size);
	r_projection.set_orthogonal(-half, half, -half, half, 0, p_map.range);
	r_transform.basis = Basis(x, y, z);
	r_transform.origin = x * ((bu + p_size * 0.5) * p_texel) + y * ((bv + p_size * 0.5) * p_texel) + z * p_map.z_top;
}

} // namespace ShadowCache
