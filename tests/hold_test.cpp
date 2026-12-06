// SPDX-FileCopyrightText: 2026 K. S. Ernest (iFire) Lee
// SPDX-License-Identifier: MIT
//
// A cube held by a HOLD op every tick must reach the hand one tick later: its position within 2 um of the
// hand less g dt^2, and its rotation within 0.01 degree.
#include "jolt_world.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

namespace {

void put_u32(std::vector<uint8_t>& r_bytes, size_t p_at, uint32_t p_value) { std::memcpy(&r_bytes[p_at], &p_value, 4); }
void put_f64(std::vector<uint8_t>& r_bytes, size_t p_at, double p_value) { std::memcpy(&r_bytes[p_at], &p_value, 8); }
double get_f64(const std::vector<uint8_t>& p_bytes, size_t p_at) {
	double value;
	std::memcpy(&value, &p_bytes[p_at], 8);
	return value;
}

} // namespace

int main() {
	jolt_world::initialize(16u << 20);
	jolt_world::reset(1, jolt_world::LAYOUT_ROW, true);
	std::vector<uint8_t> output;
	double worst_micrometres = 0.0, worst_degrees = 0.0;
	double hand[7] = { 0, 0, 0, 1, 0, 0, 0 };
	for (int tick = 0; tick < 120; tick++) {
		const double time = tick * jolt_world::TICK_SECONDS;
		const double angle = 2.0 * time; // two radians a second about a tilted axis
		const double axis[3] = { 0.6, 0.8, 0.0 };
		hand[0] = 0.3 * std::sin(time);
		hand[1] = 1.0 + 0.2 * time;
		hand[2] = 0.0;
		hand[3] = std::cos(angle / 2);
		for (int index = 0; index < 3; index++) {
			hand[4 + index] = axis[index] * std::sin(angle / 2);
		}
		std::vector<uint8_t> input(jolt_world::IN_HEADER + jolt_world::OP_BYTES, 0);
		put_u32(input, 0, jolt_world::IN_MAGIC);
		put_u32(input, 4, 1);
		put_u32(input, 8, jolt_world::OP_HOLD);
		put_u32(input, 12, 1);
		for (int index = 0; index < 7; index++) {
			put_f64(input, 16 + index * 8, hand[index]);
		}
		jolt_world::tick(input.data(), input.size());
		output.resize(jolt_world::output_bytes());
		jolt_world::emit(output.data(), (uint32_t)tick);
		if (tick < 30) {
			continue; // the cube first has to catch up with the hand
		}
		const size_t pose = jolt_world::OUT_HEADER;
		const double gravity_drop = 9.81 * jolt_world::TICK_SECONDS * jolt_world::TICK_SECONDS;
		const double dx = get_f64(output, pose) - hand[0], dy = get_f64(output, pose + 8) - (hand[1] - gravity_drop),
		             dz = get_f64(output, pose + 16) - hand[2];
		worst_micrometres = std::fmax(worst_micrometres, 1e6 * std::sqrt(dx * dx + dy * dy + dz * dz));
		// The angle of hand^-1 * cube, as 2 atan2(|v|, |w|) so float noise in the norm does not read as a turn.
		double cube[4];
		for (int index = 0; index < 4; index++) {
			cube[index] = get_f64(output, pose + 24 + index * 8);
		}
		const double* target = hand + 3;
		const double ew = target[0] * cube[0] + target[1] * cube[1] + target[2] * cube[2] + target[3] * cube[3];
		const double ex = target[0] * cube[1] - target[1] * cube[0] - target[2] * cube[3] + target[3] * cube[2];
		const double ey = target[0] * cube[2] + target[1] * cube[3] - target[2] * cube[0] - target[3] * cube[1];
		const double ez = target[0] * cube[3] - target[1] * cube[2] + target[2] * cube[1] - target[3] * cube[0];
		const double turn = 2.0 * std::atan2(std::sqrt(ex * ex + ey * ey + ez * ez), std::fabs(ew));
		worst_degrees = std::fmax(worst_degrees, turn * 180.0 / M_PI);
	}
	const bool held = worst_micrometres <= 2.0 && worst_degrees <= 0.01;
	std::printf("hold: worst %.2f um and %.5f degrees off the hand a tick later -> %s\n", worst_micrometres, worst_degrees,
	            held ? "held" : "LOST");
	return held ? 0 : 1;
}
