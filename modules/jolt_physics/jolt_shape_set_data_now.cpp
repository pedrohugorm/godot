/**************************************************************************/
/*  jolt_shape_set_data_now.cpp                                           */
/**************************************************************************/

#include "jolt_shape_set_data_now.h"

#include "jolt_physics_server_3d.h"

bool jolt_shape_set_data_now(RID p_shape, const Variant &p_data) {
	JoltPhysicsServer3D *server = JoltPhysicsServer3D::get_singleton();
	if (server == nullptr) {
		return false;
	}
	server->shape_set_data(p_shape, p_data);
	return true;
}
