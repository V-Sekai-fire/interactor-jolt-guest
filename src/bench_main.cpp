// SPDX-FileCopyrightText: 2026 K. S. Ernest (iFire) Lee
// SPDX-License-Identifier: MIT
//
// Native single-thread benchmark of the same world: jolt_bench <cubes> <layout> <ticks> [sleep 0|1].
// Prints one JSON line with the step time per tick and the final digest. Run it twice for determinism.
#include "jolt_world.h"

#include <algorithm>
#include <chrono>
#include <cinttypes>
#include <cstdio>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <vector>

int main(int p_argc, char** p_argv) {
	if (p_argc < 4) {
		std::fprintf(stderr, "usage: jolt_bench <cubes> <layout> <ticks> [sleep 0|1]\n");
		return 2;
	}
	const int cubes = std::atoi(p_argv[1]);
	const int layout = std::atoi(p_argv[2]);
	const int ticks = std::atoi(p_argv[3]);
	const bool sleeping = p_argc > 4 && std::atoi(p_argv[4]) != 0;
	jolt_world::initialize(256u << 20);
	jolt_world::reset(cubes, layout, sleeping);
	// Settled pose after the drop (tick 60) against the end: the frontier harness's worst vertical drift.
	std::vector<double> settled;
	double worst_drift = 0.0;
	// Pose i as px py pz qw qx qy qz, read from the output frame.
	auto poses = [&]() {
		std::vector<uint8_t> frame(jolt_world::output_bytes());
		jolt_world::emit(frame.data(), 0);
		std::vector<double> out((size_t)jolt_world::cube_count() * 7);
		for (int i = 0; i < jolt_world::cube_count(); i++)
			std::memcpy(&out[(size_t)i * 7], frame.data() + jolt_world::OUT_HEADER + (size_t)i * jolt_world::POSE_BYTES, 56);
		return out;
	};
	auto heights = [&](std::vector<double>& r_out) {
		const std::vector<double> all = poses();
		r_out.assign((size_t)jolt_world::cube_count(), 0.0);
		for (size_t i = 0; i < r_out.size(); i++) r_out[i] = all[i * 7 + 1];
	};
	// JOLT_DUMP=<file>: start and end pose of every cube, "i px py pz qw qx qy qz" per line, for the MuJoCo oracle.
	const char* dump = std::getenv("JOLT_DUMP");
	const std::vector<double> start_poses = poses();
	std::vector<double> milliseconds;
	milliseconds.reserve((size_t)ticks);
	int awake = 0;
	for (int tick = 0; tick < ticks; tick++) {
		const auto start = std::chrono::steady_clock::now();
		awake = jolt_world::tick(nullptr, 0);
		const auto end = std::chrono::steady_clock::now();
		milliseconds.push_back(std::chrono::duration<double, std::milli>(end - start).count());
		if (tick == 59) heights(settled);
	}
	if (dump != nullptr) {
		FILE* file = std::fopen(dump, "w");
		const std::vector<double> end_poses = poses();
		for (const std::vector<double>* set : {&start_poses, &end_poses}) {
			if (set == &end_poses) std::fprintf(file, "end\n");
			for (int i = 0; i < jolt_world::cube_count(); i++) {
				const double* p = &(*set)[(size_t)i * 7];
				std::fprintf(file, "%d %.9f %.9f %.9f %.9f %.9f %.9f %.9f\n", i, p[0], p[1], p[2], p[3], p[4], p[5], p[6]);
			}
		}
		std::fclose(file);
	}
	if (!settled.empty()) {
		std::vector<double> last;
		heights(last);
		for (size_t i = 0; i < last.size(); i++) worst_drift = std::max(worst_drift, std::fabs(last[i] - settled[i]));
	}
	std::vector<double> sorted = milliseconds;
	std::sort(sorted.begin(), sorted.end());
	double total = 0.0;
	for (double value : milliseconds) {
		total += value;
	}
	const auto at = [&](double p_fraction) { return sorted[std::min(sorted.size() - 1, (size_t)(p_fraction * (double)sorted.size()))]; };
	std::printf("{\"cubes\":%d,\"layout\":%d,\"ticks\":%d,\"sleeping\":%d,\"awake_end\":%d,"
	            "\"ms_mean\":%.3f,\"ms_p50\":%.3f,\"ms_p99\":%.3f,\"ms_max\":%.3f,\"worst_drift\":%.6f,\"digest\":\"%016" PRIx64 "\"}\n",
	            jolt_world::cube_count(), layout, ticks, sleeping ? 1 : 0, awake, total / (double)ticks, at(0.5), at(0.99),
	            sorted.back(), worst_drift, jolt_world::digest());
	return 0;
}
