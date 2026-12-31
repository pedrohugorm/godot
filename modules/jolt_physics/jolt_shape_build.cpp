/**************************************************************************/
/*  jolt_shape_build.cpp                                                  */
/**************************************************************************/

#include "jolt_shape_build.h"

#include "jolt_physics_server_3d.h"
#include "objects/jolt_body_3d.h"
#include "shapes/jolt_shape_3d.h"
#include "shapes/jolt_shape_instance_3d.h"
#include "spaces/jolt_outer_shapes.h"

#include "core/object/class_db.h"

#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Collision/Shape/MutableCompoundShape.h>
#include <Jolt/Physics/Collision/Shape/StaticCompoundShape.h>

namespace {

// As JoltShapedObject3D::_build_tagged_compound and the fixed part of _try_build_split_compound_shape build theirs, for
// shapes that all stand at the body's origin.
JPH::ShapeRefC compound_of(const LocalVector<JPH::ShapeRefC> &p_shapes, bool p_tagged, uint64_t p_tag) {
	if (p_shapes.is_empty()) {
		return nullptr;
	}
	JPH::StaticCompoundShapeSettings static_settings;
	JPH::MutableCompoundShapeSettings mutable_settings;
	const bool is_static = p_shapes.size() > 1;
	JPH::CompoundShapeSettings *settings = is_static ? static_cast<JPH::CompoundShapeSettings *>(&static_settings) : static_cast<JPH::CompoundShapeSettings *>(&mutable_settings);
	settings->mSubShapes.reserve((size_t)p_shapes.size());
	for (const JPH::ShapeRefC &shape : p_shapes) {
		settings->AddShape(JPH::Vec3::sZero(), JPH::Quat::sIdentity(), shape);
	}
	JPH::TempAllocatorMalloc allocator; // (a space's own is the main thread's)
	const JPH::ShapeSettings::ShapeResult result = is_static ? static_settings.Create(allocator) : mutable_settings.Create();
	ERR_FAIL_COND_V_MSG(result.HasError(), nullptr, "Failed to create the compound of a shape set.");
	if (p_tagged) {
		result.Get()->SetUserData(p_tag);
	}
	return result.Get();
}

} // namespace

void JoltShapeBuild::_bind_methods() {
	ClassDB::bind_static_method("JoltShapeBuild", D_METHOD("build", "shape", "data"), &JoltShapeBuild::build);
	ClassDB::bind_static_method("JoltShapeBuild", D_METHOD("make_set", "shapes", "moving", "disabled", "outer_from"), &JoltShapeBuild::make_set);
	ClassDB::bind_static_method("JoltShapeBuild", D_METHOD("put_on", "body", "set"), &JoltShapeBuild::put_on);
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

Ref<RefCounted> JoltShapeBuild::make_set(const TypedArray<RID> &p_shapes, const PackedInt32Array &p_moving, const PackedInt32Array &p_disabled, int p_outer_from) {
	JoltPhysicsServer3D *server = JoltPhysicsServer3D::get_singleton();
	if (server == nullptr) {
		return Ref<RefCounted>();
	}
	Ref<JoltShapeSet> set;
	set.instantiate();
	set->set_meta(JoltShapeSet::MARK, true);
	set->outer_from = p_outer_from;
	const int count = p_shapes.size();
	set->entries.resize(count);
	for (const int i : p_moving) {
		ERR_FAIL_INDEX_V(i, count, Ref<RefCounted>());
		set->entries[i].moving = true;
	}
	for (const int i : p_disabled) {
		ERR_FAIL_INDEX_V(i, count, Ref<RefCounted>());
		set->entries[i].disabled = true;
	}

	LocalVector<JPH::ShapeRefC> fixed;
	LocalVector<JPH::ShapeRefC> outer;
	int moving_count = 0;
	for (int i = 0; i < count; ++i) {
		JoltShapeSet::Entry &entry = set->entries[i];
		entry.rid = p_shapes[i];
		JoltShape3D *shape = server->get_shape(entry.rid);
		ERR_FAIL_NULL_V(shape, Ref<RefCounted>());
		const JPH::ShapeRefC built = shape->try_build();
		if (built == nullptr) {
			return Ref<RefCounted>();
		}
		entry.id = JoltShapeInstance3D::take_id();
		entry.jolt_ref = JoltShape3D::with_user_data(built, (uint64_t)entry.id);
		if (entry.disabled) {
			continue;
		}
		if (entry.moving) {
			moving_count += 1;
		} else {
			(p_outer_from >= 0 && i >= p_outer_from ? outer : fixed).push_back(entry.jolt_ref);
		}
	}

	if (p_outer_from >= 0 && p_outer_from < count) {
		set->fixed_compound = compound_of(fixed, true, JoltShapeTag::DETAIL);
		set->outer_compound = compound_of(outer, true, JoltShapeTag::OUTER);
	} else if (fixed.size() > 1) {
		set->fixed_compound = compound_of(fixed, false, 0);
	}
	return set;
}

bool JoltShapeBuild::put_on(RID p_body, const Ref<RefCounted> &p_set) {
	JoltPhysicsServer3D *server = JoltPhysicsServer3D::get_singleton();
	if (server == nullptr || p_set.is_null() || !p_set->has_meta(JoltShapeSet::MARK)) {
		return false;
	}
	JoltBody3D *body = server->get_body(p_body);
	return body != nullptr && body->take_set(server, *static_cast<const JoltShapeSet *>(p_set.ptr()));
}
