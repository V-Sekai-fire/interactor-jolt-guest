// SPDX-FileCopyrightText: 2026 K. S. Ernest (iFire) Lee
// SPDX-License-Identifier: MIT
#include "jolt_world.h"

#include <Jolt/Jolt.h>

#include <Jolt/Core/Factory.h>
#include <Jolt/Core/JobSystemSingleThreaded.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/ContactListener.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/RegisterTypes.h>

// A build without these would step differently per platform, and a replica or another architecture would
// diverge from the owner.
#if !defined(JPH_CROSS_PLATFORM_DETERMINISTIC)
#error "Jolt must be built with CROSS_PLATFORM_DETERMINISTIC=ON"
#endif
#if !defined(JPH_DOUBLE_PRECISION)
#error "Jolt must be built with DOUBLE_PRECISION=ON (absolute world coordinates)"
#endif
#if defined(JPH_FLOATING_POINT_EXCEPTIONS_ENABLED)
#error "Jolt's floating-point exceptions change the FPU state; build with FLOATING_POINT_EXCEPTIONS_ENABLED=OFF"
#endif

#include <algorithm>
#include <cmath>
#include <cstring>
#include <vector>

extern "C" {
#include "netphys_hand_track.h"
#include "netphys_rotation_codes.h"
}

namespace jolt_world {
namespace {

using namespace JPH;

constexpr double CUBE_HALF_EXTENT = 0.1;
constexpr float CUBE_CONVEX_RADIUS = 0.01f;
constexpr float CUBE_DENSITY = 500.0f;
constexpr float CUBE_FRICTION = 1.0f; // MuJoCo's default sliding friction
constexpr double ISLAND_MARGIN = 0.06; // the MuJoCo guest's WAKE_MARGIN
constexpr double HOLD_MAX_SPEED = 6.0;
constexpr double HOLD_MAX_ANGULAR_SPEED = 12.0;
constexpr double WORLD_LIMIT = 50.0;

namespace Layers {
constexpr ObjectLayer STATIC = 0;
constexpr ObjectLayer MOVING = 1;
constexpr ObjectLayer COUNT = 2;
} // namespace Layers

class BroadPhaseLayers final : public BroadPhaseLayerInterface {
public:
	uint GetNumBroadPhaseLayers() const override { return 2; }
	BroadPhaseLayer GetBroadPhaseLayer(ObjectLayer p_layer) const override { return BroadPhaseLayer((uint8)p_layer); }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
	const char* GetBroadPhaseLayerName(BroadPhaseLayer p_layer) const override {
		return p_layer == BroadPhaseLayer(0) ? "STATIC" : "MOVING";
	}
#endif
};

class ObjectVsBroadPhase final : public ObjectVsBroadPhaseLayerFilter {
public:
	bool ShouldCollide(ObjectLayer p_layer, BroadPhaseLayer p_broad) const override {
		return p_layer == Layers::MOVING || p_broad == BroadPhaseLayer(Layers::MOVING);
	}
};

class ObjectPairs final : public ObjectLayerPairFilter {
public:
	bool ShouldCollide(ObjectLayer p_first, ObjectLayer p_second) const override {
		return p_first == Layers::MOVING || p_second == Layers::MOVING;
	}
};

class ContactCounter final : public ContactListener {
public:
	uint64_t contacts = 0;
	void OnContactAdded(const Body&, const Body&, const ContactManifold&, ContactSettings&) override { contacts++; }
	void OnContactPersisted(const Body&, const Body&, const ContactManifold&, ContactSettings&) override { contacts++; }
};

struct Cube {
	BodyID body;
	bool held = false; // under hand tracking this tick
	bool tracked = false; // held by a hand track across ticks
	bool forced = false; // addressed by an op this tick
	int island = 0;
	RVec3 hand_position;
	double hand_rotation[4] = { 1.0, 0.0, 0.0, 0.0 }; // {w, x, y, z}, double so small errors survive
	NetphysHandTrack hand_track{};
};

struct World {
	TempAllocatorImpl* temporary = nullptr;
	JobSystemSingleThreaded* jobs = nullptr;
	BroadPhaseLayers broad_phase_layers;
	ObjectVsBroadPhase object_vs_broad_phase;
	ObjectPairs object_pairs;
	ContactCounter contact_counter;
	PhysicsSystem* physics = nullptr;
	std::vector<Cube> cubes;
	std::vector<int> union_find;
	std::vector<int> sweep_order;
	uint64_t contacts_last_step = 0;
};

World g_world;

uint32_t read_u32(const uint8_t* p_bytes) {
	uint32_t value;
	std::memcpy(&value, p_bytes, 4);
	return value;
}
double read_f64(const uint8_t* p_bytes) {
	double value;
	std::memcpy(&value, p_bytes, 8);
	return value;
}
void write_u32(uint8_t* r_bytes, uint32_t p_value) { std::memcpy(r_bytes, &p_value, 4); }
void write_u64(uint8_t* r_bytes, uint64_t p_value) { std::memcpy(r_bytes, &p_value, 8); }
void write_f64(uint8_t* r_bytes, double p_value) { std::memcpy(r_bytes, &p_value, 8); }

template <typename T>
uint64_t bits_of(T p_value) {
	uint64_t bits = 0;
	std::memcpy(&bits, &p_value, sizeof(T));
	return bits;
}
void mix(uint64_t& r_hash, uint64_t p_word) {
	r_hash ^= p_word;
	r_hash *= 0x100000001b3ULL;
	r_hash ^= r_hash >> 29;
}

bool finite(double p_value) { return p_value == p_value && p_value < 1e300 && p_value > -1e300; }
double clamp(double p_value, double p_limit) { return std::max(-p_limit, std::min(p_limit, p_value)); }

// Start positions in the Godot frame (Y up). The first four layouts are the MuJoCo guest's, with its Z-up
// (x, y, z) mapped to (x, z, -y).
RVec3 start_position(int p_index, int p_count, int p_layout) {
	// The AVBD frontier layouts, already in the Godot frame (interactor-avbd-guest Engine.lean harnessPosition).
	if (p_layout == LAYOUT_CPK) {
		// Engine.lean cpkPosition: player p's cube k, side pitch 0.222, levels 0.22 apart.
		const int players = (p_count + 19) / 20;
		int side = 1;
		while (side * side < players) side++;
		const int player = p_index / 20, k = p_index % 20;
		const double px = (player % side) - (side - 1) * 0.5, pz = (player / side) - (side - 1) * 0.5;
		return RVec3(px * 2.0 + ((k % 2) - 0.5) * 0.222, 0.12 + (k / 4) * 0.22, pz * 2.0 + (((k / 2) % 2) - 0.5) * 0.222);
	}
	if (p_layout == LAYOUT_TOWER) {
		return RVec3(0.0, 0.12 + p_index * 0.22, 0.0);
	}
	if (p_layout == LAYOUT_CHAIR_PERSON) {
		// (x, level, z) in half-cube steps, z towards the back; the same order as Engine.lean CHAIR_PERSON.
		static int cells[55][3];
		static bool built = false;
		if (!built) {
			int n = 0;
			auto put = [&](int x, int level, int z) { cells[n][0] = x; cells[n][1] = level; cells[n][2] = z; n++; };
			for (int level = 0; level < 3; level++)
				for (int x : {-1, 1})
					for (int z : {-1, 1}) put(x, level, z);
			for (int level = 0; level < 6; level++)
				for (int x : {-1, 1}) put(x, level, 3);
			for (int level = 0; level < 4; level++)
				for (int x : {-3, 3}) put(x, level, 1);
			for (int x : {-1, 1})
				for (int z : {-1, 1}) put(x, 3, z);
			for (int level = 0; level < 4; level++)
				for (int x : {-1, 1}) put(x, level, -3);
			for (int level = 4; level < 7; level++)
				for (int x : {-1, 1}) put(x, level, 1);
			for (int level = 4; level < 6; level++)
				for (int x : {-3, 3}) put(x, level, 1);
			put(0, 7, 1);
			built = true;
		}
		const int *c = cells[p_index % 55];
		return RVec3(c[0] * 0.5 * 0.21, 0.12 + c[1] * 0.22, c[2] * 0.5 * 0.21);
	}
	if (p_layout == LAYOUT_BLOCK) {
		int side = 1;
		while ((side + 1) * (side + 1) * (side + 1) <= p_count) {
			side++;
		}
		const int ix = p_index % side, iz = (p_index / side) % side, iy = p_index / (side * side);
		return RVec3((ix - (side - 1) * 0.5) * 0.201, 0.12 + iy * 0.22, (iz - (side - 1) * 0.5) * 0.201);
	}
	double x, y, z;
	switch (p_layout) {
		case LAYOUT_SPARSE: {
			const int columns = 16;
			x = (p_index % columns - columns / 2) * 0.5;
			y = (p_index / columns - 4) * 0.5;
			z = 0.1;
			break;
		}
		case LAYOUT_ROW:
			x = (p_index - (p_count - 1) * 0.5) * 0.4;
			y = 0.0;
			z = 0.1;
			break;
		case LAYOUT_PILE: {
			if (p_index == p_count - 1) {
				x = -3.0;
				y = 0.0;
				z = 0.11;
				break;
			}
			const int columns = 12;
			const int rows = (p_count + columns - 1) / columns;
			x = (p_index % columns - columns / 2) * 0.24;
			y = ((p_index / columns) % columns - rows / 2) * 0.24;
			z = 0.11 + (p_index / (columns * columns)) * 0.22;
			break;
		}
		case LAYOUT_WIDE_PILE: {
			const int columns = 32;
			const int level = p_index / (columns * columns);
			const double offset = (level % 2) * 0.1; // each level sits half a cube over, so it settles into contact
			x = (p_index % columns - columns / 2) * 0.21 + offset;
			y = ((p_index / columns) % columns - columns / 2) * 0.21 + offset;
			z = 0.11 + level * 0.21;
			break;
		}
		default: {
			const int columns = 4;
			x = (p_index % columns - 2) * 0.35 + 0.175;
			y = (p_index / columns - 2) * 0.35 + 0.175;
			z = 0.25;
			break;
		}
	}
	return RVec3(x, z, -y);
}

void destroy_physics() {
	delete g_world.physics;
	g_world.physics = nullptr;
	g_world.cubes.clear();
}

int find(int p_index) {
	std::vector<int>& parent = g_world.union_find;
	while (parent[p_index] != p_index) {
		parent[p_index] = parent[parent[p_index]];
		p_index = parent[p_index];
	}
	return p_index;
}

void unite(int p_first, int p_second) {
	const int first = find(p_first), second = find(p_second);
	if (first < second) {
		g_world.union_find[second] = first;
	} else if (second < first) {
		g_world.union_find[first] = second;
	}
}

// Island representatives over margin-inflated AABBs, the same partition as the MuJoCo guest's O(n^2) pass,
// found by a sort and sweep along x so it stays cheap at thousands of cubes.
void label_islands() {
	const BodyInterface& bodies = g_world.physics->GetBodyInterfaceNoLock();
	const int count = (int)g_world.cubes.size();
	const double reach = 2.0 * (CUBE_HALF_EXTENT + ISLAND_MARGIN);
	std::vector<RVec3> positions(count);
	for (int index = 0; index < count; index++) {
		positions[index] = bodies.GetCenterOfMassPosition(g_world.cubes[index].body);
		g_world.union_find[index] = index;
		g_world.sweep_order[index] = index;
	}
	std::sort(g_world.sweep_order.begin(), g_world.sweep_order.end(), [&](int p_first, int p_second) {
		const double first = positions[p_first].GetX(), second = positions[p_second].GetX();
		return first < second || (first == second && p_first < p_second);
	});
	for (int at = 0; at < count; at++) {
		const int first = g_world.sweep_order[at];
		for (int next = at + 1; next < count; next++) {
			const int second = g_world.sweep_order[next];
			if (positions[second].GetX() - positions[first].GetX() >= reach) {
				break;
			}
			if (std::abs(positions[second].GetY() - positions[first].GetY()) < reach &&
			    std::abs(positions[second].GetZ() - positions[first].GetZ()) < reach) {
				unite(first, second);
			}
		}
	}
	for (int index = 0; index < count; index++) {
		g_world.cubes[index].island = find(index);
	}
}

void set_hand_target(Cube& r_cube, const double p_position[3], const double p_rotation[4]) {
	if (!finite(p_position[0]) || !finite(p_position[1]) || !finite(p_position[2])) {
		return;
	}
	double w = p_rotation[0], x = p_rotation[1], y = p_rotation[2], z = p_rotation[3];
	const double length_squared = w * w + x * x + y * y + z * z;
	if (!finite(length_squared) || length_squared < 1e-12) {
		w = 1.0;
		x = y = z = 0.0;
	} else {
		const double inverse = 1.0 / std::sqrt(length_squared);
		w *= inverse;
		x *= inverse;
		y *= inverse;
		z *= inverse;
	}
	r_cube.held = true;
	r_cube.hand_position = RVec3(std::max(-WORLD_LIMIT, std::min(WORLD_LIMIT, p_position[0])),
	                             std::max(-WORLD_LIMIT, std::min(WORLD_LIMIT, p_position[1])),
	                             std::max(-WORLD_LIMIT, std::min(WORLD_LIMIT, p_position[2])));
	r_cube.hand_rotation[0] = w;
	r_cube.hand_rotation[1] = x;
	r_cube.hand_rotation[2] = y;
	r_cube.hand_rotation[3] = z;
}

// The hand this tick, dead-reckoned in whole micrometres; only the target handed to Jolt is floating point.
void hold_on_track(Cube& r_cube) {
	NetphysMotionSample hand;
	netphys_hand_track_predict(&r_cube.hand_track, &hand);
	double position[3], rotation[4];
	for (int axis = 0; axis < 3; axis++) {
		position[axis] = (double)hand.positionMicrometres[axis] / 1e6;
	}
	netphys_rotation_codes_to_quaternion(hand.rotationCodes, rotation);
	set_hand_target(r_cube, position, rotation);
}

// Velocity-limited tracking toward the hand, so a held cube pushed into another resolves through contacts.
void drive_held(Cube& r_cube) {
	BodyInterface& bodies = g_world.physics->GetBodyInterfaceNoLock();
	const RVec3 position = bodies.GetCenterOfMassPosition(r_cube.body);
	double linear[3];
	double speed_squared = 0.0;
	for (int axis = 0; axis < 3; axis++) {
		linear[axis] = (r_cube.hand_position[axis] - position[axis]) / TICK_SECONDS;
		speed_squared += linear[axis] * linear[axis];
	}
	const double speed = std::sqrt(speed_squared);
	const double linear_scale = speed > HOLD_MAX_SPEED ? HOLD_MAX_SPEED / speed : 1.0;
	// The turn from the body to the hand in world axes, as 2 atan2(|v|, w) in double: acos(w) in float
	// loses most of a small angle.
	const Quat body_rotation = bodies.GetRotation(r_cube.body);
	const double* target = r_cube.hand_rotation;
	const double bw = body_rotation.GetW(), bx = -(double)body_rotation.GetX(), by = -(double)body_rotation.GetY(),
	             bz = -(double)body_rotation.GetZ();
	double ew = target[0] * bw - target[1] * bx - target[2] * by - target[3] * bz;
	double ex = target[0] * bx + target[1] * bw + target[2] * bz - target[3] * by;
	double ey = target[0] * by - target[1] * bz + target[2] * bw + target[3] * bx;
	double ez = target[0] * bz + target[1] * by - target[2] * bx + target[3] * bw;
	if (ew < 0.0) {
		ew = -ew;
		ex = -ex;
		ey = -ey;
		ez = -ez;
	}
	const double sine = std::sqrt(ex * ex + ey * ey + ez * ez);
	const double rate = sine > 1e-300 ? 2.0 * std::atan2(sine, ew) / (sine * TICK_SECONDS) : 2.0 / TICK_SECONDS;
	Vec3 angular((float)(ex * rate), (float)(ey * rate), (float)(ez * rate));
	const float angular_speed = angular.Length();
	if (!(angular_speed == angular_speed)) {
		angular = Vec3::sZero();
	} else if (angular_speed > HOLD_MAX_ANGULAR_SPEED) {
		angular *= (float)HOLD_MAX_ANGULAR_SPEED / angular_speed;
	}
	Vec3 velocity((float)(linear[0] * linear_scale), (float)(linear[1] * linear_scale), (float)(linear[2] * linear_scale));
	if (!(speed == speed)) {
		velocity = Vec3::sZero();
	}
	bodies.SetLinearAndAngularVelocity(r_cube.body, velocity, angular);
}

void apply_hold_sample(Cube& r_cube, const uint8_t* p_payload) {
	NetphysMotionSample sample;
	switch (netphys_hold_sample_read(p_payload, &sample)) {
		case NETPHYS_HOLD_SAMPLE_GRAB:
			netphys_hand_track_grab(&r_cube.hand_track, &sample);
			r_cube.tracked = true;
			break;
		case NETPHYS_HOLD_SAMPLE_PUSH:
			if (!r_cube.tracked) {
				netphys_hand_track_grab(&r_cube.hand_track, &sample);
				r_cube.tracked = true;
			}
			netphys_hand_track_correct(&r_cube.hand_track, &sample);
			break;
		default:
			break;
	}
}

} // namespace

void initialize(size_t p_temporary_bytes) {
	RegisterDefaultAllocator();
	Factory::sInstance = new Factory();
	RegisterTypes();
	g_world.temporary = new TempAllocatorImpl(p_temporary_bytes);
	g_world.jobs = new JobSystemSingleThreaded(cMaxPhysicsJobs);
}

void reset(int p_cube_count, int p_layout, bool p_allow_sleeping) {
	destroy_physics();
	const int count = std::max(1, std::min(CUBE_MAX, p_cube_count));
	g_world.physics = new PhysicsSystem();
	const uint pair_capacity = (uint)std::max(1024, count * 16); // Update reserves temporary buffers of this size
	g_world.physics->Init((uint)count + 1, 0, pair_capacity, pair_capacity, g_world.broad_phase_layers,
	                      g_world.object_vs_broad_phase, g_world.object_pairs);
	g_world.physics->SetGravity(Vec3(0.0f, -9.81f, 0.0f));
	g_world.physics->SetContactListener(&g_world.contact_counter);
	BodyInterface& bodies = g_world.physics->GetBodyInterfaceNoLock();

	BodyCreationSettings floor(new BoxShape(Vec3(20.0f, 0.1f, 20.0f)), RVec3(0.0, -0.1, 0.0), Quat::sIdentity(),
	                           EMotionType::Static, Layers::STATIC);
	floor.mFriction = CUBE_FRICTION;
	bodies.CreateAndAddBody(floor, EActivation::DontActivate);

	BoxShapeSettings cube_shape(Vec3::sReplicate((float)CUBE_HALF_EXTENT), CUBE_CONVEX_RADIUS);
	cube_shape.SetDensity(CUBE_DENSITY);
	const RefConst<Shape> shape = cube_shape.Create().Get();
	g_world.cubes.resize((size_t)count);
	g_world.union_find.resize((size_t)count);
	g_world.sweep_order.resize((size_t)count);
	for (int index = 0; index < count; index++) {
		BodyCreationSettings settings(shape, start_position(index, count, p_layout), Quat::sIdentity(),
		                              EMotionType::Dynamic, Layers::MOVING);
		settings.mFriction = CUBE_FRICTION;
		settings.mAllowSleeping = p_allow_sleeping;
		settings.mLinearDamping = 0.0f; // the MuJoCo world has no damping
		settings.mAngularDamping = 0.0f;
		g_world.cubes[index].body = bodies.CreateAndAddBody(settings, EActivation::Activate);
	}
	g_world.physics->OptimizeBroadPhase();
	g_world.contacts_last_step = 0;
	label_islands();
}

int tick(const uint8_t* p_input, size_t p_input_length) {
	BodyInterface& bodies = g_world.physics->GetBodyInterfaceNoLock();
	for (Cube& cube : g_world.cubes) {
		cube.held = false;
		cube.forced = false;
		if (cube.tracked) {
			netphys_hand_track_tick(&cube.hand_track);
		}
	}
	size_t op_count = 0;
	if (p_input_length >= IN_HEADER && read_u32(p_input) == IN_MAGIC) {
		op_count = std::min<size_t>(read_u32(p_input + 4), (p_input_length - IN_HEADER) / OP_BYTES);
	}
	for (size_t at = 0; at < op_count; at++) {
		const uint8_t* op = p_input + IN_HEADER + at * OP_BYTES;
		const uint32_t opcode = read_u32(op), gid = read_u32(op + 4);
		double parameter[7];
		for (int index = 0; index < 7; index++) {
			parameter[index] = read_f64(op + 8 + index * 8);
		}
		if (opcode == OP_RESET) {
			const int count = (int)parameter[0] > 0 ? (int)parameter[0] : cube_count();
			reset(count, (int)parameter[1], parameter[2] != 1.0);
			return cube_count();
		}
		if (gid < 1 || gid > g_world.cubes.size()) {
			continue;
		}
		Cube& cube = g_world.cubes[gid - 1];
		cube.forced = true;
		bodies.ActivateBody(cube.body);
		switch (opcode) {
			case OP_HOLD:
				cube.tracked = false;
				set_hand_target(cube, parameter, parameter + 3);
				break;
			case OP_HOLD_SAMPLE:
				apply_hold_sample(cube, op + 8);
				break;
			case OP_THROW: {
				cube.tracked = false;
				bool usable = true;
				for (int index = 0; index < 6; index++) {
					usable = usable && finite(parameter[index]);
				}
				if (!usable) {
					break;
				}
				bodies.SetLinearAndAngularVelocity(
				    cube.body,
				    Vec3((float)clamp(parameter[0], 100.0), (float)clamp(parameter[1], 100.0), (float)clamp(parameter[2], 100.0)),
				    Vec3((float)clamp(parameter[3], 200.0), (float)clamp(parameter[4], 200.0), (float)clamp(parameter[5], 200.0)));
				break;
			}
			default:
				break;
		}
	}
	for (Cube& cube : g_world.cubes) {
		if (cube.tracked) {
			hold_on_track(cube);
		}
		if (cube.held) {
			bodies.ActivateBody(cube.body);
			drive_held(cube);
		}
	}
	g_world.contact_counter.contacts = 0;
	g_world.physics->Update((float)TICK_SECONDS, 1, g_world.temporary, g_world.jobs);
	g_world.contacts_last_step = g_world.contact_counter.contacts;
	label_islands();
	int awake = 0;
	for (const Cube& cube : g_world.cubes) {
		awake += bodies.IsActive(cube.body) ? 1 : 0;
	}
	return awake;
}

int cube_count() { return (int)g_world.cubes.size(); }

void set_cube(int p_index, const double* p_state) {
	BodyInterface& bodies = g_world.physics->GetBodyInterfaceNoLock();
	const BodyID body = g_world.cubes[(size_t)p_index].body;
	const Quat rotation = Quat((float)p_state[4], (float)p_state[5], (float)p_state[6], (float)p_state[3]).Normalized();
	bodies.SetPositionAndRotation(body, RVec3(p_state[0], p_state[1], p_state[2]), rotation, EActivation::Activate);
	bodies.SetLinearAndAngularVelocity(body, Vec3((float)p_state[7], (float)p_state[8], (float)p_state[9]),
	                                   Vec3((float)p_state[10], (float)p_state[11], (float)p_state[12]));
}

size_t output_bytes() { return OUT_HEADER + g_world.cubes.size() * POSE_BYTES; }

uint64_t digest() {
	const BodyInterface& bodies = g_world.physics->GetBodyInterfaceNoLock();
	uint64_t hash = 0x9e3779b97f4a7c15ULL;
	for (const Cube& cube : g_world.cubes) {
		const RVec3 position = bodies.GetCenterOfMassPosition(cube.body);
		const Quat rotation = bodies.GetRotation(cube.body);
		Vec3 linear, angular;
		bodies.GetLinearAndAngularVelocity(cube.body, linear, angular);
		for (int axis = 0; axis < 3; axis++) {
			mix(hash, bits_of(position[axis]));
			mix(hash, bits_of(linear[axis]));
			mix(hash, bits_of(angular[axis]));
		}
		mix(hash, bits_of(rotation.GetX()));
		mix(hash, bits_of(rotation.GetY()));
		mix(hash, bits_of(rotation.GetZ()));
		mix(hash, bits_of(rotation.GetW()));
	}
	return hash;
}

void emit(uint8_t* r_output, uint32_t p_tick) {
	const BodyInterface& bodies = g_world.physics->GetBodyInterfaceNoLock();
	uint32_t awake = 0;
	for (const Cube& cube : g_world.cubes) {
		awake += bodies.IsActive(cube.body) ? 1 : 0;
	}
	write_u32(r_output + 0, OUT_MAGIC);
	write_u32(r_output + 4, p_tick);
	write_u32(r_output + 8, (uint32_t)g_world.cubes.size());
	write_u32(r_output + 12, awake);
	write_u64(r_output + 16, digest());
	write_u64(r_output + 24, g_world.contacts_last_step);
	for (size_t index = 0; index < g_world.cubes.size(); index++) {
		const Cube& cube = g_world.cubes[index];
		uint8_t* pose = r_output + OUT_HEADER + index * POSE_BYTES;
		const RVec3 position = bodies.GetCenterOfMassPosition(cube.body);
		const Quat rotation = bodies.GetRotation(cube.body);
		write_f64(pose + 0, position.GetX());
		write_f64(pose + 8, position.GetY());
		write_f64(pose + 16, position.GetZ());
		// Jolt keeps rotations in float, so the norm is off by about 1e-8; normalise in double so a reader's
		// acos of a dot product does not turn that into hundredths of a degree.
		const double w = rotation.GetW(), x = rotation.GetX(), y = rotation.GetY(), z = rotation.GetZ();
		const double inverse_norm = 1.0 / std::sqrt(w * w + x * x + y * y + z * z);
		write_f64(pose + 24, w * inverse_norm);
		write_f64(pose + 32, x * inverse_norm);
		write_f64(pose + 40, y * inverse_norm);
		write_f64(pose + 48, z * inverse_norm);
		write_u32(pose + 56, (uint32_t)index + 1);
		const uint32_t flags = (bodies.IsActive(cube.body) ? 0u : 1u) | (cube.forced ? 2u : 0u) | ((uint32_t)cube.island << 8);
		write_u32(pose + 60, flags);
	}
}

} // namespace jolt_world
