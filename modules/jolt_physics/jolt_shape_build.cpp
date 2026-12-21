/**************************************************************************/
/*  jolt_shape_build.cpp                                                  */
/**************************************************************************/

#include "jolt_shape_build.h"

#include "jolt_physics_server_3d.h"
#include "shapes/jolt_shape_3d.h"

#include "core/object/class_db.h"

void JoltShapeBuild::_bind_methods() {
	ClassDB::bind_static_method("JoltShapeBuild", D_METHOD("build", "shape", "data"), &JoltShapeBuild::build);
}

bool JoltShapeBuild::build(RID p_shape, const Variant &p_data) {
	JoltPhysicsServer3D *server = JoltPhysicsServer3D::get_singleton();
	if (server == nullptr) {
		return false;
	}
	JoltShape3D *shape = server->get_shape(p_shape);
	if (shape == nullptr || shape->is_used()) {
		return false;
	}
	// a concave shape builds in set_data (0017); the others are built here, under the shape's own lock
	shape->set_data(p_data);
	shape->try_build();
	return true;
}
