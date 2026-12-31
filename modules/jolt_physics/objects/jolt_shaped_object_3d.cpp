/**************************************************************************/
/*  jolt_shaped_object_3d.cpp                                             */
/**************************************************************************/
/*                         This file is part of:                          */
/*                             GODOT ENGINE                               */
/*                        https://godotengine.org                         */
/**************************************************************************/
/* Copyright (c) 2014-present Godot Engine contributors (see AUTHORS.md). */
/* Copyright (c) 2007-2014 Juan Linietsky, Ariel Manzur.                  */
/*                                                                        */
/* Permission is hereby granted, free of charge, to any person obtaining  */
/* a copy of this software and associated documentation files (the        */
/* "Software"), to deal in the Software without restriction, including    */
/* without limitation the rights to use, copy, modify, merge, publish,    */
/* distribute, sublicense, and/or sell copies of the Software, and to     */
/* permit persons to whom the Software is furnished to do so, subject to  */
/* the following conditions:                                              */
/*                                                                        */
/* The above copyright notice and this permission notice shall be         */
/* included in all copies or substantial portions of the Software.        */
/*                                                                        */
/* THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND,        */
/* EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF     */
/* MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. */
/* IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY   */
/* CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT,   */
/* TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE      */
/* SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.                 */
/**************************************************************************/

#include "jolt_shaped_object_3d.h"

#include "../jolt_physics_server_3d.h"
#include "../jolt_shape_build.h"
#include "../misc/jolt_math_funcs.h"
#include "../misc/jolt_type_conversions.h"
#include "../shapes/jolt_shape_3d.h"
#include "../spaces/jolt_outer_shapes.h"
#include "../spaces/jolt_space_3d.h"

#include "core/config/project_settings.h"

#include <Jolt/Physics/Collision/Shape/EmptyShape.h>
#include <Jolt/Physics/Collision/Shape/MutableCompoundShape.h>
#include <Jolt/Physics/Collision/Shape/StaticCompoundShape.h>

bool JoltShapedObject3D::_is_big() const {
	// This number is completely arbitrary, and mostly just needs to capture `WorldBoundaryShape3D`, which needs to be kept out of the normal broadphase layers.
	return get_aabb().get_longest_axis_size() >= 1000.0f;
}

JPH::ShapeRefC JoltShapedObject3D::_try_build_shape(bool p_optimize_compound) {
	int built_shapes = 0;

	for (JoltShapeInstance3D &shape : shapes) {
		if (shape.is_enabled() && shape.try_build()) {
			built_shapes += 1;
		}
	}

	if (unlikely(built_shapes == 0)) {
		return nullptr;
	}

	JPH::ShapeRefC result = nullptr;
	if (built_shapes == 1) {
		result = _try_build_single_shape();
	} else if (outer_from >= 0 && outer_from < (int)shapes.size()) {
		result = _try_build_outer_compound_shape();
	} else {
		result = _try_build_split_compound_shape(p_optimize_compound);
		if (result == nullptr) {
			result = _try_build_compound_shape(p_optimize_compound);
		}
	}
	if (unlikely(result == nullptr)) {
		return nullptr;
	}

	if (has_custom_center_of_mass()) {
		result = JoltShape3D::with_center_of_mass(result, get_center_of_mass_custom());
	}

	if (scale != Vector3(1, 1, 1)) {
		Vector3 actual_scale = scale;
		JOLT_ENSURE_SCALE_VALID(result, actual_scale, vformat("Failed to correctly scale body '%s'.", to_string()));
		result = JoltShape3D::with_scale(result, actual_scale);
	}

	if (is_area()) {
		result = JoltShape3D::with_double_sided(result, true);
	}

	return result;
}

JPH::ShapeRefC JoltShapedObject3D::_try_build_single_shape() {
	for (int shape_index = 0; shape_index < (int)shapes.size(); ++shape_index) {
		const JoltShapeInstance3D &sub_shape = shapes[shape_index];

		if (!sub_shape.is_enabled() || !sub_shape.is_built()) {
			continue;
		}

		JPH::ShapeRefC jolt_sub_shape = sub_shape.get_jolt_ref();

		Vector3 sub_shape_scale = sub_shape.get_scale();
		const Transform3D sub_shape_transform = sub_shape.get_transform_unscaled();

		if (sub_shape_scale != Vector3(1, 1, 1)) {
			JOLT_ENSURE_SCALE_VALID(jolt_sub_shape, sub_shape_scale, vformat("Failed to correctly scale shape at index %d in body '%s'.", shape_index, to_string()));
			jolt_sub_shape = JoltShape3D::with_scale(jolt_sub_shape, sub_shape_scale);
		}

		if (sub_shape_transform != Transform3D()) {
			jolt_sub_shape = JoltShape3D::with_basis_origin(jolt_sub_shape, sub_shape_transform.basis, sub_shape_transform.origin);
		}

		return jolt_sub_shape;
	}

	return nullptr;
}

JPH::ShapeRefC JoltShapedObject3D::_try_build_compound_shape(bool p_optimize) {
	JPH::StaticCompoundShapeSettings static_compound_shape_settings;
	JPH::MutableCompoundShapeSettings mutable_compound_shape_settings;
	JPH::CompoundShapeSettings *compound_shape_settings = p_optimize ? static_cast<JPH::CompoundShapeSettings *>(&static_compound_shape_settings) : static_cast<JPH::CompoundShapeSettings *>(&mutable_compound_shape_settings);

	compound_shape_settings->mSubShapes.reserve((size_t)shapes.size());

	for (int shape_index = 0; shape_index < (int)shapes.size(); ++shape_index) {
		const JoltShapeInstance3D &sub_shape = shapes[shape_index];

		if (!sub_shape.is_enabled() || !sub_shape.is_built()) {
			continue;
		}

		JPH::ShapeRefC jolt_sub_shape = sub_shape.get_jolt_ref();

		Vector3 sub_shape_scale = sub_shape.get_scale();
		const Transform3D sub_shape_transform = sub_shape.get_transform_unscaled();

		if (sub_shape_scale != Vector3(1, 1, 1)) {
			JOLT_ENSURE_SCALE_VALID(jolt_sub_shape, sub_shape_scale, vformat("Failed to correctly scale shape at index %d for body '%s'.", shape_index, to_string()));
			jolt_sub_shape = JoltShape3D::with_scale(jolt_sub_shape, sub_shape_scale);
		}

		compound_shape_settings->AddShape(to_jolt(sub_shape_transform.origin), to_jolt(sub_shape_transform.basis), jolt_sub_shape);
	}

	const JPH::ShapeSettings::ShapeResult shape_result = p_optimize ? static_compound_shape_settings.Create(space->get_temp_allocator()) : mutable_compound_shape_settings.Create();
	ERR_FAIL_COND_V_MSG(shape_result.HasError(), nullptr, vformat("Failed to create compound shape for body '%s'. It returned the following error: '%s'.", to_string(), to_godot(shape_result.GetError())));

	return shape_result.Get();
}

// starfall: a body with moving shapes (transforms set while it is in a space) and fixed ones is a compound of the fixed
// ones' compound, built once and kept while only moving shapes change, and the moving shapes themselves. Each leaf keeps
// its instance id as user data, which Jolt reads through the nested compound, so hits report the same shape index.
// Returns null when the body has no moving shape (or fewer than two fixed ones), or the split is turned off
// (physics/jolt_physics_3d/simulation/keep_fixed_shapes), and the caller builds the stock flat compound.
JPH::ShapeRefC JoltShapedObject3D::_try_build_split_compound_shape(bool p_optimize) {
	if (!(bool)ProjectSettings::get_singleton()->get_setting("physics/jolt_physics_3d/simulation/keep_fixed_shapes", true)) {
		fixed_compound = nullptr;
		return nullptr;
	}

	int moving_count = 0;
	int fixed_count = 0;
	for (const JoltShapeInstance3D &sub_shape : shapes) {
		if (!sub_shape.is_enabled() || !sub_shape.is_built()) {
			continue;
		}
		if (sub_shape.is_moving()) {
			moving_count += 1;
		} else {
			fixed_count += 1;
		}
	}

	if (moving_count == 0 || fixed_count < 2) {
		fixed_compound = nullptr;
		return nullptr;
	}

	auto add_sub_shape = [this](JPH::CompoundShapeSettings &p_settings, int p_shape_index) {
		const JoltShapeInstance3D &sub_shape = shapes[p_shape_index];
		JPH::ShapeRefC jolt_sub_shape = sub_shape.get_jolt_ref();
		Vector3 sub_shape_scale = sub_shape.get_scale();
		const Transform3D sub_shape_transform = sub_shape.get_transform_unscaled();
		if (sub_shape_scale != Vector3(1, 1, 1)) {
			JOLT_ENSURE_SCALE_VALID(jolt_sub_shape, sub_shape_scale, vformat("Failed to correctly scale shape at index %d for body '%s'.", p_shape_index, to_string()));
			jolt_sub_shape = JoltShape3D::with_scale(jolt_sub_shape, sub_shape_scale);
		}
		p_settings.AddShape(to_jolt(sub_shape_transform.origin), to_jolt(sub_shape_transform.basis), jolt_sub_shape);
	};

	if (fixed_dirty || fixed_compound == nullptr) {
		JPH::StaticCompoundShapeSettings fixed_settings;
		fixed_settings.mSubShapes.reserve((size_t)fixed_count);
		for (int shape_index = 0; shape_index < (int)shapes.size(); ++shape_index) {
			const JoltShapeInstance3D &sub_shape = shapes[shape_index];
			if (sub_shape.is_enabled() && sub_shape.is_built() && !sub_shape.is_moving()) {
				add_sub_shape(fixed_settings, shape_index);
			}
		}
		const JPH::ShapeSettings::ShapeResult fixed_result = fixed_settings.Create(space->get_temp_allocator());
		ERR_FAIL_COND_V_MSG(fixed_result.HasError(), nullptr, vformat("Failed to create the fixed compound shape for body '%s'. It returned the following error: '%s'.", to_string(), to_godot(fixed_result.GetError())));
		fixed_compound = fixed_result.Get();
		fixed_dirty = false;
	}

	JPH::StaticCompoundShapeSettings static_compound_shape_settings;
	JPH::MutableCompoundShapeSettings mutable_compound_shape_settings;
	JPH::CompoundShapeSettings *compound_shape_settings = p_optimize ? static_cast<JPH::CompoundShapeSettings *>(&static_compound_shape_settings) : static_cast<JPH::CompoundShapeSettings *>(&mutable_compound_shape_settings);
	compound_shape_settings->mSubShapes.reserve((size_t)moving_count + 1);
	compound_shape_settings->AddShape(JPH::Vec3::sZero(), JPH::Quat::sIdentity(), fixed_compound);
	for (int shape_index = 0; shape_index < (int)shapes.size(); ++shape_index) {
		const JoltShapeInstance3D &sub_shape = shapes[shape_index];
		if (sub_shape.is_enabled() && sub_shape.is_built() && sub_shape.is_moving()) {
			add_sub_shape(*compound_shape_settings, shape_index);
		}
	}

	const JPH::ShapeSettings::ShapeResult shape_result = p_optimize ? static_compound_shape_settings.Create(space->get_temp_allocator()) : mutable_compound_shape_settings.Create();
	ERR_FAIL_COND_V_MSG(shape_result.HasError(), nullptr, vformat("Failed to create compound shape for body '%s'. It returned the following error: '%s'.", to_string(), to_godot(shape_result.GetError())));

	return shape_result.Get();
}

// starfall: the shapes at these indices as one compound with this tag as its user data (spaces/jolt_outer_shapes.h). One
// shape alone is made mutable, because Jolt's static compound of one is that shape itself and would lose the tag.
JPH::ShapeRefC JoltShapedObject3D::_build_tagged_compound(const LocalVector<int> &p_indices, uint64_t p_tag) {
	if (p_indices.is_empty()) {
		return nullptr;
	}

	JPH::StaticCompoundShapeSettings static_settings;
	JPH::MutableCompoundShapeSettings mutable_settings;
	const bool is_static = p_indices.size() > 1;
	JPH::CompoundShapeSettings *settings = is_static ? static_cast<JPH::CompoundShapeSettings *>(&static_settings) : static_cast<JPH::CompoundShapeSettings *>(&mutable_settings);
	settings->mSubShapes.reserve((size_t)p_indices.size());

	for (const int shape_index : p_indices) {
		const JoltShapeInstance3D &sub_shape = shapes[shape_index];
		JPH::ShapeRefC jolt_sub_shape = sub_shape.get_jolt_ref();
		Vector3 sub_shape_scale = sub_shape.get_scale();
		const Transform3D sub_shape_transform = sub_shape.get_transform_unscaled();
		if (sub_shape_scale != Vector3(1, 1, 1)) {
			JOLT_ENSURE_SCALE_VALID(jolt_sub_shape, sub_shape_scale, vformat("Failed to correctly scale shape at index %d for body '%s'.", shape_index, to_string()));
			jolt_sub_shape = JoltShape3D::with_scale(jolt_sub_shape, sub_shape_scale);
		}
		settings->AddShape(to_jolt(sub_shape_transform.origin), to_jolt(sub_shape_transform.basis), jolt_sub_shape);
	}

	const JPH::ShapeSettings::ShapeResult result = is_static ? static_settings.Create(space->get_temp_allocator()) : mutable_settings.Create();
	ERR_FAIL_COND_V_MSG(result.HasError(), nullptr, vformat("Failed to create a compound shape for body '%s'. It returned the following error: '%s'.", to_string(), to_godot(result.GetError())));

	result.Get()->SetUserData(p_tag);
	return result.Get();
}

// starfall: a body with an outer hull is up to four tagged compounds: its fixed detail and its fixed outer hull, both
// kept while only moving shapes change, and the moving shapes (a ramp, a landing leg) of each.
JPH::ShapeRefC JoltShapedObject3D::_try_build_outer_compound_shape() {
	LocalVector<int> fixed;
	LocalVector<int> moving;
	LocalVector<int> outer;
	LocalVector<int> outer_moving;
	for (int shape_index = 0; shape_index < (int)shapes.size(); ++shape_index) {
		const JoltShapeInstance3D &sub_shape = shapes[shape_index];
		if (!sub_shape.is_enabled() || !sub_shape.is_built()) {
			continue;
		}
		if (shape_index >= outer_from) {
			(sub_shape.is_moving() ? outer_moving : outer).push_back(shape_index);
		} else if (sub_shape.is_moving()) {
			moving.push_back(shape_index);
		} else {
			fixed.push_back(shape_index);
		}
	}

	if (fixed_dirty || fixed_compound == nullptr) {
		fixed_compound = _build_tagged_compound(fixed, JoltShapeTag::DETAIL);
		outer_compound = _build_tagged_compound(outer, JoltShapeTag::OUTER);
		fixed_dirty = false;
	}
	const JPH::ShapeRefC moving_compound = _build_tagged_compound(moving, JoltShapeTag::DETAIL);
	const JPH::ShapeRefC outer_moving_compound = _build_tagged_compound(outer_moving, JoltShapeTag::OUTER);

	JPH::MutableCompoundShapeSettings settings;
	for (const JPH::ShapeRefC &part : { fixed_compound, outer_compound, moving_compound, outer_moving_compound }) {
		if (part != nullptr) {
			settings.AddShape(JPH::Vec3::sZero(), JPH::Quat::sIdentity(), part);
		}
	}

	const JPH::ShapeSettings::ShapeResult result = settings.Create();
	ERR_FAIL_COND_V_MSG(result.HasError(), nullptr, vformat("Failed to create compound shape for body '%s'. It returned the following error: '%s'.", to_string(), to_godot(result.GetError())));

	return result.Get();
}

void JoltShapedObject3D::set_outer_from(int p_index) {
	if (outer_from == p_index) {
		return;
	}

	outer_from = p_index;
	outer_compound = nullptr;
	fixed_compound = nullptr;

	_shapes_changed();
}

void JoltShapedObject3D::_enqueue_shapes_changed() {
	if (space != nullptr) {
		space->enqueue_shapes_changed(&shapes_changed_element);
	}
}

void JoltShapedObject3D::_dequeue_shapes_changed() {
	if (space != nullptr) {
		space->dequeue_shapes_changed(&shapes_changed_element);
	}
}

void JoltShapedObject3D::_enqueue_needs_optimization() {
	if (space != nullptr) {
		space->enqueue_needs_optimization(&needs_optimization_element);
	}
}

void JoltShapedObject3D::_dequeue_needs_optimization() {
	if (space != nullptr) {
		space->dequeue_needs_optimization(&needs_optimization_element);
	}
}

void JoltShapedObject3D::_shapes_changed() {
	if (!keep_fixed) {
		fixed_dirty = true;
	}
	commit_shapes(false);
}

void JoltShapedObject3D::_shapes_committed() {
	_update_object_layer();
}

void JoltShapedObject3D::_space_changing() {
	JoltObject3D::_space_changing();

	_dequeue_shapes_changed();
	_dequeue_needs_optimization();

	previous_jolt_shape = nullptr;

	if (in_space()) {
		jolt_settings = new JPH::BodyCreationSettings(jolt_body->GetBodyCreationSettings());
	}
}

JoltShapedObject3D::JoltShapedObject3D(ObjectType p_object_type) :
		JoltObject3D(p_object_type),
		shapes_changed_element(this),
		needs_optimization_element(this) {
	jolt_settings->mAllowSleeping = true;
	jolt_settings->mFriction = 1.0f;
	jolt_settings->mRestitution = 0.0f;
	jolt_settings->mLinearDamping = 0.0f;
	jolt_settings->mAngularDamping = 0.0f;
}

JoltShapedObject3D::~JoltShapedObject3D() {
	if (jolt_settings != nullptr) {
		delete jolt_settings;
		jolt_settings = nullptr;
	}
}

Transform3D JoltShapedObject3D::get_transform_unscaled() const {
	if (!in_space()) {
		return Transform3D(to_godot(jolt_settings->mRotation), to_godot(jolt_settings->mPosition));
	} else {
		return Transform3D(to_godot(jolt_body->GetRotation()), to_godot(jolt_body->GetPosition()));
	}
}

Transform3D JoltShapedObject3D::get_transform_scaled() const {
	return get_transform_unscaled().scaled_local(scale);
}

Basis JoltShapedObject3D::get_basis() const {
	if (!in_space()) {
		return to_godot(jolt_settings->mRotation);
	} else {
		return to_godot(jolt_body->GetRotation());
	}
}

Vector3 JoltShapedObject3D::get_position() const {
	if (!in_space()) {
		return to_godot(jolt_settings->mPosition);
	} else {
		return to_godot(jolt_body->GetPosition());
	}
}

Vector3 JoltShapedObject3D::get_center_of_mass() const {
	ERR_FAIL_COND_V_MSG(!in_space(), Vector3(), vformat("Failed to retrieve center-of-mass of '%s'. Doing so without a physics space is not supported when using Jolt Physics. If this relates to a node, try adding the node to a scene tree first.", to_string()));
	return to_godot(jolt_body->GetCenterOfMassPosition());
}

Vector3 JoltShapedObject3D::get_center_of_mass_relative() const {
	return get_center_of_mass() - get_position();
}

Vector3 JoltShapedObject3D::get_center_of_mass_local() const {
	ERR_FAIL_NULL_V_MSG(space, Vector3(), vformat("Failed to retrieve local center-of-mass of '%s'. Doing so without a physics space is not supported when using Jolt Physics. If this relates to a node, try adding the node to a scene tree first.", to_string()));

	return get_transform_scaled().xform_inv(get_center_of_mass());
}

Vector3 JoltShapedObject3D::get_linear_velocity() const {
	if (!in_space()) {
		return to_godot(jolt_settings->mLinearVelocity);
	} else {
		return to_godot(jolt_body->GetLinearVelocity());
	}
}

Vector3 JoltShapedObject3D::get_angular_velocity() const {
	if (!in_space()) {
		return to_godot(jolt_settings->mAngularVelocity);
	} else {
		return to_godot(jolt_body->GetAngularVelocity());
	}
}

AABB JoltShapedObject3D::get_aabb() const {
	AABB result;

	for (const JoltShapeInstance3D &shape : shapes) {
		if (shape.is_disabled()) {
			continue;
		}

		if (result == AABB()) {
			result = shape.get_aabb();
		} else {
			result.merge_with(shape.get_aabb());
		}
	}

	return get_transform_scaled().xform(result);
}

JPH::ShapeRefC JoltShapedObject3D::build_shapes(bool p_optimize_compound) {
	JPH::ShapeRefC new_shape = _try_build_shape(p_optimize_compound);

	if (new_shape == nullptr) {
		if (has_custom_center_of_mass()) {
			new_shape = new JPH::EmptyShape(to_jolt(get_center_of_mass_custom()));
		} else {
			new_shape = new JPH::EmptyShape();
		}
	}

	return new_shape;
}

void JoltShapedObject3D::commit_shapes(bool p_optimize_compound) {
	if (!in_space()) {
		_shapes_committed();
		return;
	}

	JPH::ShapeRefC new_shape = build_shapes(p_optimize_compound);
	if (new_shape == jolt_shape) {
		return;
	}

	if (previous_jolt_shape == nullptr) {
		previous_jolt_shape = jolt_shape;
	}

	jolt_shape = new_shape;

	space->get_body_iface().SetShape(jolt_body->GetID(), jolt_shape, false, JPH::EActivation::DontActivate);

	_enqueue_shapes_changed();

	if (!p_optimize_compound && jolt_shape->GetType() == JPH::EShapeType::Compound) {
		_enqueue_needs_optimization();
	} else {
		_dequeue_needs_optimization();
	}

	_shapes_committed();
}

bool JoltShapedObject3D::take_set(const JoltPhysicsServer3D *p_server, const JoltShapeSet &p_set) {
	if (in_space() || !shapes.is_empty()) {
		return false;
	}
	shapes.reserve(p_set.entries.size());
	for (const JoltShapeSet::Entry &entry : p_set.entries) {
		JoltShape3D *shape = p_server->get_shape(entry.rid);
		if (shape == nullptr) {
			shapes.clear();
			return false;
		}
		shapes.push_back(JoltShapeInstance3D(this, shape, entry.jolt_ref, entry.id, entry.disabled, entry.moving));
	}
	outer_from = p_set.outer_from;
	fixed_compound = p_set.fixed_compound;
	outer_compound = p_set.outer_compound;
	keep_fixed = true;
	_shapes_changed();
	keep_fixed = false;
	fixed_dirty = false;
	return true;
}

void JoltShapedObject3D::add_shape(JoltShape3D *p_shape, Transform3D p_transform, bool p_disabled) {
	JOLT_ENSURE_SCALE_NOT_ZERO(p_transform, vformat("An invalid transform was passed when adding shape at index %d to physics body '%s'.", shapes.size(), to_string()));

	Vector3 shape_scale;
	JoltMath::decompose(p_transform, shape_scale);

	shapes.push_back(JoltShapeInstance3D(this, p_shape, p_transform, shape_scale, p_disabled));

	_shapes_changed();
}

void JoltShapedObject3D::remove_shape(const JoltShape3D *p_shape) {
	for (int i = shapes.size() - 1; i >= 0; i--) {
		if (shapes[i].get_shape() == p_shape) {
			shapes.remove_at(i);
		}
	}

	_shapes_changed();
}

void JoltShapedObject3D::remove_shape(int p_index) {
	ERR_FAIL_INDEX(p_index, (int)shapes.size());
	shapes.remove_at(p_index);

	_shapes_changed();
}

JoltShape3D *JoltShapedObject3D::get_shape(int p_index) const {
	ERR_FAIL_INDEX_V(p_index, (int)shapes.size(), nullptr);
	return shapes[p_index].get_shape();
}

void JoltShapedObject3D::set_shape(int p_index, JoltShape3D *p_shape) {
	ERR_FAIL_INDEX(p_index, (int)shapes.size());
	shapes[p_index] = JoltShapeInstance3D(this, p_shape);

	_shapes_changed();
}

void JoltShapedObject3D::clear_shapes() {
	shapes.clear();

	_shapes_changed();
}

void JoltShapedObject3D::clear_previous_shape() {
	previous_jolt_shape = nullptr;
}

int JoltShapedObject3D::find_shape_index(uint32_t p_shape_instance_id) const {
	for (int i = 0; i < (int)shapes.size(); ++i) {
		if (shapes[i].get_id() == p_shape_instance_id) {
			return i;
		}
	}

	return -1;
}

int JoltShapedObject3D::find_shape_index(const JPH::SubShapeID &p_sub_shape_id) const {
	ERR_FAIL_NULL_V(jolt_shape, -1);
	return find_shape_index((uint32_t)jolt_shape->GetSubShapeUserData(p_sub_shape_id));
}

JoltShape3D *JoltShapedObject3D::find_shape(uint32_t p_shape_instance_id) const {
	const int shape_index = find_shape_index(p_shape_instance_id);
	return shape_index != -1 ? shapes[shape_index].get_shape() : nullptr;
}

JoltShape3D *JoltShapedObject3D::find_shape(const JPH::SubShapeID &p_sub_shape_id) const {
	const int shape_index = find_shape_index(p_sub_shape_id);
	return shape_index != -1 ? shapes[shape_index].get_shape() : nullptr;
}

Transform3D JoltShapedObject3D::get_shape_transform_unscaled(int p_index) const {
	ERR_FAIL_INDEX_V(p_index, (int)shapes.size(), Transform3D());
	return shapes[p_index].get_transform_unscaled();
}

Transform3D JoltShapedObject3D::get_shape_transform_scaled(int p_index) const {
	ERR_FAIL_INDEX_V(p_index, (int)shapes.size(), Transform3D());
	return shapes[p_index].get_transform_scaled();
}

void JoltShapedObject3D::set_shape_transform(int p_index, Transform3D p_transform) {
	ERR_FAIL_INDEX(p_index, (int)shapes.size());
	JOLT_ENSURE_SCALE_NOT_ZERO(p_transform, "Failed to correctly set transform for shape at index %d in body '%s'.");

	Vector3 new_scale;
	JoltMath::decompose(p_transform, new_scale);

	JoltShapeInstance3D &shape = shapes[p_index];

	if (shape.get_transform_unscaled() == p_transform && shape.get_scale() == new_scale) {
		return;
	}

	shape.set_transform(p_transform);
	shape.set_scale(new_scale);

	// starfall: a shape moved while its body is in a space is a moving one from then on. Moving one that already was
	// keeps the fixed shapes' compound (see _try_build_split_compound_shape), and is committed once before the next
	// step with every other moved that tick, by the pass that optimizes compounds, instead of once a shape.
	const bool was_moving = shape.is_moving();
	if (in_space()) {
		shape.set_moving();
	}
	if (was_moving && in_space() && fixed_compound != nullptr && (bool)ProjectSettings::get_singleton()->get_setting("physics/jolt_physics_3d/simulation/keep_fixed_shapes", true)) {
		_enqueue_needs_optimization();
		return;
	}
	keep_fixed = was_moving;
	_shapes_changed();
	keep_fixed = false;
}

Vector3 JoltShapedObject3D::get_shape_scale(int p_index) const {
	ERR_FAIL_INDEX_V(p_index, (int)shapes.size(), Vector3());
	return shapes[p_index].get_scale();
}

bool JoltShapedObject3D::is_shape_disabled(int p_index) const {
	ERR_FAIL_INDEX_V(p_index, (int)shapes.size(), false);
	return shapes[p_index].is_disabled();
}

void JoltShapedObject3D::set_shape_disabled(int p_index, bool p_disabled) {
	ERR_FAIL_INDEX(p_index, (int)shapes.size());

	JoltShapeInstance3D &shape = shapes[p_index];

	if (shape.is_disabled() == p_disabled) {
		return;
	}

	if (p_disabled) {
		shape.disable();
	} else {
		shape.enable();
	}

	// starfall: a moving shape is in no kept compound
	keep_fixed = shape.is_moving();
	_shapes_changed();
	keep_fixed = false;
}
