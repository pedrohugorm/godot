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
#include "core/templates/rid.h"
#include "core/variant/variant.h"

class JoltShapeBuild : public Object {
	GDCLASS(JoltShapeBuild, Object);

protected:
	static void _bind_methods();

public:
	// Sets the data of a shape no body uses yet, and no other thread touches, and builds it on the calling thread
	// (any shape type). Returns false, doing nothing, if the server is not Jolt or the shape is in use.
	static bool build(RID p_shape, const Variant &p_data);
};
