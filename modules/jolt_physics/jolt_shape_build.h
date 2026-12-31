/**************************************************************************/
/*  jolt_shape_build.h                                                    */
/**************************************************************************/

#pragma once

// Starfall: a shape's collision built on the thread that makes it, for scripts. A script's shape data goes through
// PhysicsServer3DWrapMT, which runs a call from another thread on the main thread, so Jolt built a city's road and
// building meshes there (an 18 ms frame for one road tile kind, #233). The game makes the shape on a worker and calls
// this there: the data goes to the Jolt server itself and the shape is built at once, and the main thread only attaches
// a finished shape. Called by name (it is not in the C# glue): ClassDB.ClassCallStatic("JoltShapeBuild", "build", ...).

#include "core/object/object.h"
#include "core/object/ref_counted.h"
#include "core/templates/local_vector.h"
#include "core/templates/rid.h"
#include "core/variant/typed_array.h"
#include "core/variant/variant.h"

#include <Jolt/Jolt.h>

#include <Jolt/Physics/Collision/Shape/Shape.h>

class JoltShape3D;

// Starfall: all the shapes of a body of many, put together once on the thread that makes it and shared by every body
// that has them (all ships of one design): each shape as the body holds it, and the compounds of the fixed ones and of
// the outer hull. A body made 25 ms of them for 8,000 shapes on the main thread as it entered the world. The
// compounds name a shape by its id, which is only ever looked up in the body itself, so bodies share the ids as well.
// (No GDCLASS: a class of its own would need a wrapper in the C# API, which a script never calls anything on.)
class JoltShapeSet : public RefCounted {
public:
	static constexpr const char *MARK = "jolt_shape_set"; // its meta, by which put_on knows one

	struct Entry {
		RID rid;
		JPH::ShapeRefC jolt_ref;
		uint32_t id = 0;
		bool disabled = false;
		bool moving = false;
	};

	LocalVector<Entry> entries;
	JPH::ShapeRefC fixed_compound;
	JPH::ShapeRefC outer_compound;
	int outer_from = -1;
};

class JoltShapeBuild : public Object {
	GDCLASS(JoltShapeBuild, Object);

protected:
	static void _bind_methods();

public:
	// Sets the data of a shape no body uses yet, and no other thread touches, and builds it on the calling thread
	// (any shape type). Returns false, doing nothing, if the server is not Jolt or the shape is in use.
	static bool build(RID p_shape, const Variant &p_data);

	// A set of these shapes, on any thread; none of them may be changed meanwhile. 'moving': those that will move on
	// the body (kept out of the compounds). 'disabled': those switched off to begin with. 'outer_from': where the outer
	// hull's start (-1: none). Null if the server is not Jolt or a shape can't be built.
	static Ref<RefCounted> make_set(const TypedArray<RID> &p_shapes, const PackedInt32Array &p_moving, const PackedInt32Array &p_disabled, int p_outer_from);

	// Main thread: a set's shapes on a body that has none yet and is in no space. False, doing nothing, otherwise.
	static bool put_on(RID p_body, const Ref<RefCounted> &p_set);
};
