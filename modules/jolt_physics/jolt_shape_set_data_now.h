/**************************************************************************/
/*  jolt_shape_set_data_now.h                                             */
/**************************************************************************/

#pragma once

#include "core/templates/rid.h"
#include "core/variant/variant.h"

// Starfall: sets a shape's data on the Jolt server itself, on the calling thread, instead of through
// PhysicsServer3DWrapMT (which queues calls from other threads and runs them on the main thread). A concave polygon
// shape that no body uses yet is then built on the calling thread. Only for a shape no other thread is using.
// Returns false (doing nothing) if the physics server is not Jolt.
bool jolt_shape_set_data_now(RID p_shape, const Variant &p_data);
