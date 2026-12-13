/**************************************************************************/
/*  jolt_outer_shapes.h                                                   */
/**************************************************************************/

#pragma once

// starfall: a body with two collisions. Its first shapes are its detail (what people, rays and bodies that fit inside meet), the
// rest its outer hull (what it meets the world with). Each kind is one nested compound, tagged by its own user data
// (a leaf's is its instance id, which Jolt reads through the compounds), so a filter skips thousands of shapes in one
// test. Queries and character motion meet the detail. In the simulation JoltOuterSimShapeFilter picks, per pair.

#include "core/object/object.h"
#include "core/templates/rid.h"

#include <Jolt/Jolt.h>

#include <Jolt/Physics/Collision/Shape/Shape.h>
#include <Jolt/Physics/Collision/ShapeFilter.h>
#include <Jolt/Physics/Collision/SimShapeFilter.h>

struct JoltShapeTag {
	static constexpr JPH::uint64 DETAIL = JPH::uint64(1) << 40;
	static constexpr JPH::uint64 OUTER = JPH::uint64(1) << 41;

	static bool has(const JPH::Shape *p_shape, JPH::uint64 p_tag) {
		return p_shape->GetType() == JPH::EShapeType::Compound && p_shape->GetUserData() == p_tag;
	}
};

// Queries (rays, points, shapes): never an outer hull.
class JoltDetailShapeFilter final : public JPH::ShapeFilter {
public:
	virtual bool ShouldCollide(const JPH::Shape *p_shape, const JPH::SubShapeID &p_id) const override {
		return !JoltShapeTag::has(p_shape, JoltShapeTag::OUTER);
	}

	virtual bool ShouldCollide(const JPH::Shape *p_shape1, const JPH::SubShapeID &p_id1, const JPH::Shape *p_shape2, const JPH::SubShapeID &p_id2) const override {
		return !JoltShapeTag::has(p_shape2, JoltShapeTag::OUTER);
	}
};

// The simulation: a body meets another with its outer hull, unless the other can be inside it: a body marked as one that
// goes inside (a person), or a dynamic body small enough to fit in (a vehicle in a ship, a ship in a hangar). Then with
// its detail.
class JoltOuterSimShapeFilter final : public JPH::SimShapeFilter {
	static bool _uses_outer(const JPH::Body &p_body, const JPH::Body &p_other);

public:
	virtual bool ShouldCollide(const JPH::Body &p_body1, const JPH::Shape *p_shape1, const JPH::SubShapeID &p_id1, const JPH::Body &p_body2, const JPH::Shape *p_shape2, const JPH::SubShapeID &p_id2) const override;
};

// What the game calls, by name (it is not in the C# glue): ClassDB.ClassCallStatic("JoltOuterShapes", ...).
class JoltOuterShapes : public Object {
	GDCLASS(JoltOuterShapes, Object);

protected:
	static void _bind_methods();

public:
	// The body's shapes from this index on are its outer hull (-1: none, the stock single collision).
	static void set_outer_from(const RID &p_body, int p_index);
	// The body goes inside others (a person): they meet it with their detail, whatever its size.
	static void set_goes_inside(const RID &p_body, bool p_inside);
};
