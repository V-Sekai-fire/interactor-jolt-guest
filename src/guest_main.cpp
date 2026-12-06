// SPDX-FileCopyrightText: 2026 K. S. Ernest (iFire) Lee
// SPDX-License-Identifier: MIT
//
// The resident RV64 guest: each loop it hands the host its poses through the NETPHYS_TICK hypercall,
// takes back the committed ops, and steps once. A hypercall result below zero is the host's shutdown.
#include "jolt_world.h"

#include <cstdint>
#include <vector>

#if !defined(__riscv)
#error "guest_main.cpp is the riscv64 guest; build bench_main.cpp for the host"
#endif

namespace {

constexpr uint64_t NETPHYS_TICK = 1000;
constexpr size_t INPUT_CAPACITY = jolt_world::IN_HEADER + 256 * jolt_world::OP_BYTES;

int64_t netphys_tick(const void* p_output, uint64_t p_output_length, void* r_input, uint64_t p_input_capacity) {
	register uint64_t number asm("a7") = NETPHYS_TICK;
	register uint64_t argument0 asm("a0") = (uint64_t)p_output;
	register uint64_t argument1 asm("a1") = p_output_length;
	register uint64_t argument2 asm("a2") = (uint64_t)r_input;
	register uint64_t argument3 asm("a3") = p_input_capacity;
	asm volatile("ecall" : "+r"(argument0) : "r"(number), "r"(argument1), "r"(argument2), "r"(argument3) : "memory");
	return (int64_t)argument0;
}

} // namespace

int main() {
	jolt_world::initialize(32u << 20);
	jolt_world::reset(16, jolt_world::LAYOUT_INTERACTIVE, true);
	std::vector<uint8_t> output;
	std::vector<uint8_t> input(INPUT_CAPACITY);
	for (uint32_t tick = 0;; tick++) {
		output.resize(jolt_world::output_bytes());
		jolt_world::emit(output.data(), tick);
		const int64_t input_length = netphys_tick(output.data(), output.size(), input.data(), input.size());
		if (input_length < 0) {
			break;
		}
		jolt_world::tick(input.data(), (size_t)input_length);
	}
	return 0;
}
