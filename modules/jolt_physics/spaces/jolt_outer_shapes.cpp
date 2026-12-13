/**************************************************************************/
/*  jolt_outer_shapes.cpp                                                 */
/**************************************************************************/

#include "jolt_outer_shapes.h"

#include "../jolt_physics_server_3d.h"
#include "../objects/jolt_object_3d.h"
#include "../objects/jolt_shaped_object_3d.h"

#include "core/object/class_db.h"

#include <Jolt/Physics/Body/Body.h>

// Whether a body can go inside another: its box, turned the best way, is at most this much of the other's on every side
// (the rest is the other's walls).
static constexpr float ROOM_INSIDE = 0.8f;

static bool _fits_inside(const JPH::Body &p_small, const JPH::Body &p_big) {
	JPH::Vec3 small_half = p_small.GetShape()->GetLocalBounds().GetExtent();
	JPH::Vec3 big_half = p_big.GetShape()->GetLocalBounds().GetExtent();
	float small[3] = { small_half.GetX(), small_half.GetY(), small_half.GetZ() };
	float big[3] = { big_half.GetX(), big_half.GetY(), big_half.GetZ() };
	for (float *sides : { small, big }) {
		if (sides[0] > sides[1]) {
			SWAP(sides[0], sides[1]);
		}
		if (sides[1] > sides[2]) {
			SWAP(sides[1], sides[2]);
		}
		if (sides[0] > sides[1]) {
			SWAP(sides[0], sides[1]);
		}
	}
	return small[0] <= big[0] * ROOM_INSIDE && small[1] <= big[1] * ROOM_INSIDE && small[2] <= big[2] * ROOM_INSIDE;
}

bool JoltOuterSimShapeFilter::_uses_outer(const JPH::Body &p_body, const JPH::Body &p_other) {
	const JoltObject3D *other = reinterpret_cast<const JoltObject3D *>(p_other.GetUserData());
	if (other != nullptr) {
		const JoltShapedObject3D *shaped = other->as_shaped();
		if (shaped != nullptr && shaped->goes_inside()) {
			return false;
		}
	}
	if (!p_other.IsDynamic()) {
		return true;
	}
	return !_fits_inside(p_other, p_body);
}

bool JoltOuterSimShapeFilter::ShouldCollide(const JPH::Body &p_body1, const JPH::Shape *p_shape1, const JPH::SubShapeID &p_id1, const JPH::Body &p_body2, const JPH::Shape *p_shape2, const JPH::SubShapeID &p_id2) const {
	if (p_shape1->GetType() == JPH::EShapeType::Compound) {
		const JPH::uint64 tag = p_shape1->GetUserData();
		if ((tag == JoltShapeTag::DETAIL || tag == JoltShapeTag::OUTER) && (tag == JoltShapeTag::OUTER) != _uses_outer(p_body1, p_body2)) {
			return false;
		}
	}
	if (p_shape2->GetType() == JPH::EShapeType::Compound) {
		const JPH::uint64 tag = p_shape2->GetUserData();
		if ((tag == JoltShapeTag::DETAIL || tag == JoltShapeTag::OUTER) && (tag == JoltShapeTag::OUTER) != _uses_outer(p_body2, p_body1)) {
			return false;
		}
	}
	return true;
}

void JoltOuterShapes::_bind_methods() {
	ClassDB::bind_static_method("JoltOuterShapes", D_METHOD("set_outer_from", "body", "index"), &JoltOuterShapes::set_outer_from);
	ClassDB::bind_static_method("JoltOuterShapes", D_METHOD("set_goes_inside", "body", "inside"), &JoltOuterShapes::set_goes_inside);
}

void JoltOuterShapes::set_outer_from(const RID &p_body, int p_index) {
	JoltPhysicsServer3D *server = JoltPhysicsServer3D::get_singleton();
	ERR_FAIL_NULL(server);
	server->body_set_outer_from(p_body, p_index);
}

void JoltOuterShapes::set_goes_inside(const RID &p_body, bool p_inside) {
	JoltPhysicsServer3D *server = JoltPhysicsServer3D::get_singleton();
	ERR_FAIL_NULL(server);
	server->body_set_goes_inside(p_body, p_inside);
}
