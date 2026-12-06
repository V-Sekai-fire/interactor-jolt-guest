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
#include <cstdlib>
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
	std::vector<double> milliseconds;
	milliseconds.reserve((size_t)ticks);
	int awake = 0;
	for (int tick = 0; tick < ticks; tick++) {
		const auto start = std::chrono::steady_clock::now();
		awake = jolt_world::tick(nullptr, 0);
		const auto end = std::chrono::steady_clock::now();
		milliseconds.push_back(std::chrono::duration<double, std::milli>(end - start).count());
	}
	std::vector<double> sorted = milliseconds;
	std::sort(sorted.begin(), sorted.end());
	double total = 0.0;
	for (double value : milliseconds) {
		total += value;
	}
	const auto at = [&](double p_fraction) { return sorted[std::min(sorted.size() - 1, (size_t)(p_fraction * (double)sorted.size()))]; };
	std::printf("{\"cubes\":%d,\"layout\":%d,\"ticks\":%d,\"sleeping\":%d,\"awake_end\":%d,"
	            "\"ms_mean\":%.3f,\"ms_p50\":%.3f,\"ms_p99\":%.3f,\"ms_max\":%.3f,\"digest\":\"%016" PRIx64 "\"}\n",
	            jolt_world::cube_count(), layout, ticks, sleeping ? 1 : 0, awake, total / (double)ticks, at(0.5), at(0.99),
	            sorted.back(), jolt_world::digest());
	return 0;
}
