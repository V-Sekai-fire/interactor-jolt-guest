# interactor-jolt-guest

A cube world on [Jolt Physics](https://github.com/jrouwe/JoltPhysics) v5.7.0, built as a static rv64gc guest ELF. It speaks the same tick ABI as the MuJoCo world guest in [datasource-foundationdb](https://github.com/V-Sekai-fire/datasource-foundationdb) (`fdbserver/workloads/guests/mjc_world_guest.c`), so netphysd and `resident_proof` can load either one.

## What it is for

It lets netphysd step its cube world with Jolt, and it is the engine that `interactor-avbd-guest` is measured against.

## Build and run

```sh
tools/build.sh --out build
```

This writes the ELF with a list of the commits it was built against and the licences of what is linked into it. It runs `nix build .#guest` and writes down the pinned inputs.

```sh
nix build .#guest   # result/share/jolt_world_guest.elf (static RISC-V, double-float ABI)
nix build .#bench   # the same world, native: jolt_bench and hold_test
nix flake check     # the guest is static rv64; two benchmark runs end on one digest
```

The flake pins Jolt v5.7.0 and the fork commit that holds the hand-track headers (`netphys_hand_track.h`, `netphys_rotation_codes.h`, `netphys_motion_sample.h`). Only one copy of those headers exists. The guest uses nixpkgs' riscv64 cross toolchain with static glibc.

## Determinism

Jolt is built with `CROSS_PLATFORM_DETERMINISTIC=ON` and `DOUBLE_PRECISION=ON`, with one thread (`JobSystemSingleThreaded`) and `-ffp-contract=off`. `src/jolt_world.cpp` refuses to compile without the first two. Positions are double, and Jolt keeps rotations and velocities in float.

## The world

- Y-up, the Godot frame, so poses go on the wire with no change of basis.
- Cubes: 0.2 m boxes, density 500, friction 1, no damping. The floor is 40 m × 40 m.
- Ops: hold (velocity-limited tracking toward the hand), hold sample (the fork's hand track), throw, reset, nop.
- `RESET` parameters: [0] cube count (at most 16384), [1] layout, [2] = 1 turns sleeping off.
- Layouts: 0 interactive grid, 1 pile, 2 row, 3 sparse, and 4 the benchmark pile (32 columns, levels offset by half a cube).
- Pose flags: bit 0 asleep, bit 1 addressed by an op this tick, bits 8 and up the island representative. The island is the same margin-inflated AABB partition as the MuJoCo guest's, found by a sort and sweep along x.

## Checks against the fork's `resident_proof`

At fork commit `fb3afa4944` these scenarios pass: determinism (bit-identical double run), toss, grab, spin, holdsample, heldframes, throw, release, holdlease and broadcast. Collision moves the second cube with no interpenetration.

## Speed (all cubes awake, desk Ryzen 7 3800X, one pinned core, 2026-12-06)

| Cubes (layout) | FlowRV instructions per tick | FlowRV ms per tick | Native ms per tick |
|---|---|---|---|
| 16 (0) | 206,254 | 2.38 | 0.016 |
| 16 (1) | 201,797 | 2.28 | 0.016 |
| 64 (4) | 2,095,901 | 22.6 | 0.16 |
| 256 (4) | 9,864,235 | 107 | 0.86 |
| 1000 (4) | 40,937,079 | 444 | 4.3 |

The interactor-avbd-guest frontier layouts, 5 (a tower) and 6 (a block), measured with that repository's probe on
2026-12-06 (FlowRV instructions per tick, all awake): 16 (0) 215,203; 8 (5) 194,284; 27 (6) 2,138,359; 64 (6)
6,312,781; 125 (6) 14,541,536; 216 (6) 27,534,956.

For comparison, the MuJoCo guest's 16-cube world takes about 1.15M instructions per settling tick, and 14.7 ms per tick in contact. FlowRV runs about 11 ns per guest instruction, about 100–145× slower than native, so the interpreter is the limit, not the engine.

## Status

The `ci` workflow builds the guest and runs `nix flake check`, and releases the ELF from `main`.

## Licence

MIT, as is Jolt Physics.
