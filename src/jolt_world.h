// SPDX-FileCopyrightText: 2026 K. S. Ernest (iFire) Lee
// SPDX-License-Identifier: MIT
//
// A cube world on Jolt Physics that speaks the same tick ABI as the fork's MuJoCo world guest
// (fdbserver/workloads/guests/mjc_world_guest.c), so netphysd can load either ELF.
#pragma once

#include <cstddef>
#include <cstdint>

namespace jolt_world {

constexpr uint32_t OUT_MAGIC = 0x314F504Eu; // 'NPO1'
constexpr uint32_t IN_MAGIC = 0x3149504Eu; // 'NPI1'
// Output: u32 magic, u32 tick, u32 cube count, u32 awake count, u64 digest, u64 contact count, then one
// 64-byte pose per cube: f64 position[3], f64 quaternion {w, x, y, z}, u32 gid, u32 flags.
// flags: bit 0 asleep, bit 1 addressed by an op this tick, bits 8+ the island representative.
constexpr size_t OUT_HEADER = 32;
constexpr size_t POSE_BYTES = 64;
// Input: u32 magic, u32 op count, then 64-byte ops: u32 opcode, u32 gid, f64 parameter[7].
constexpr size_t IN_HEADER = 8;
constexpr size_t OP_BYTES = 64;

constexpr uint32_t OP_HOLD = 0;
constexpr uint32_t OP_THROW = 1;
constexpr uint32_t OP_RESET = 2; // parameter[0] cube count, [1] layout, [2] 1 = no sleeping
constexpr uint32_t OP_NOP = 3;
constexpr uint32_t OP_HOLD_SAMPLE = 4; // netphys_hand_track.h NETPHYS_WORLD_OP_HOLD_SAMPLE

constexpr int CUBE_MAX = 16384;
constexpr double TICK_SECONDS = 0.015625; // 64 Hz

enum Layout : int {
	LAYOUT_INTERACTIVE = 0,
	LAYOUT_PILE = 1,
	LAYOUT_ROW = 2,
	LAYOUT_SPARSE = 3,
	LAYOUT_WIDE_PILE = 4, // the benchmark pile: 32 columns wide, levels stacked with an offset
	LAYOUT_TOWER = 5, // interactor-avbd-guest's frontier tower: one column, 2 cm gaps
	LAYOUT_BLOCK = 6, // interactor-avbd-guest's frontier block: a side^3 cube of cubes, 2 cm vertical gaps
	LAYOUT_CHAIR_PERSON = 7, // interactor-avbd-guest's person seated on a chair, 55 cubes (Engine.lean CHAIR_PERSON)
	LAYOUT_CPK = 8, // interactor-avbd-guest's scaled-down CPK world: players of 20 cubes (2 x 2 x 5) on a 2 m grid
};

void initialize(size_t p_temporary_bytes);
void reset(int p_cube_count, int p_layout, bool p_allow_sleeping);
// Applies the ops in an input buffer, steps once, and returns the awake count.
int tick(const uint8_t* p_input, size_t p_input_length);
size_t output_bytes();
void emit(uint8_t* r_output, uint32_t p_tick);
uint64_t digest();
// Cube i's state: position 3, rotation w x y z, linear velocity 3, angular velocity 3, world frame.
void set_cube(int p_index, const double* p_state);
int cube_count();

} // namespace jolt_world
