# SPDX-FileCopyrightText: 2026 K. S. Ernest (iFire) Lee
# SPDX-License-Identifier: MIT
{
  description = "A Jolt Physics cube-world guest ELF (rv64gc) with the MuJoCo world guest's tick ABI, plus a native benchmark";

  inputs = {
    nixpkgs.url = "github:NixOS/nixpkgs/nixos-unstable";
    jolt = {
      url = "github:jrouwe/JoltPhysics/v5.7.0";
      flake = false;
    };
    # The hand-track headers are the fork's; one copy of them exists, and this pins it.
    netphys = {
      url = "github:V-Sekai-fire/datasource-foundationdb/129a92733e9fd3ac9c9f9bd7734e0bcbfcf9cd4c";
      flake = false;
    };
  };

  outputs = { self, nixpkgs, jolt, netphys }:
    let
      system = "x86_64-linux";
      pkgs = nixpkgs.legacyPackages.${system};
      netphysHeaders = pkgs.runCommand "netphys-headers" { } ''
        mkdir -p $out
        cp ${netphys}/fdbserver/netphys/netphys_hand_track.h \
           ${netphys}/fdbserver/netphys/netphys_rotation_codes.h \
           ${netphys}/fdbserver/netphys/netphys_motion_sample.h $out/
      '';
      build = stdenv: extra: stdenv.mkDerivation ({
        pname = "interactor-jolt-guest";
        version = "0.1.0";
        src = self;
        nativeBuildInputs = [ pkgs.cmake pkgs.ninja ];
        cmakeBuildType = "Distribution";
        cmakeFlags = [ "-DJOLT_SOURCE=${jolt}" "-DNETPHYS_HEADERS=${netphysHeaders}" ];
      } // extra);
      cross = pkgs.pkgsCross.riscv64;
    in {
      packages.${system} = rec {
        guest = build cross.stdenv {
          pname = "jolt-world-guest";
          buildInputs = [ cross.glibc.static ];
          postInstall = ''
            sha256sum $out/share/jolt_world_guest.elf | cut -d' ' -f1 > $out/share/jolt_world_guest.elf.sha256
          '';
        };
        bench = build pkgs.stdenv {
          pname = "jolt-bench";
          meta.mainProgram = "jolt_bench";
        };
        default = guest;
      };

      checks.${system} = {
        # Two runs of the same world must end on the same digest.
        bench-deterministic = pkgs.runCommand "jolt-bench-deterministic" { } ''
          first=$(${self.packages.${system}.bench}/bin/jolt_bench 1000 4 120 0)
          second=$(${self.packages.${system}.bench}/bin/jolt_bench 1000 4 120 0)
          echo "$first"
          [ "$(echo "$first" | sed 's/.*"digest"//')" = "$(echo "$second" | sed 's/.*"digest"//')" ]
          touch $out
        '';
        guest-is-rv64 = pkgs.runCommand "jolt-guest-is-rv64" { nativeBuildInputs = [ pkgs.binutils ]; } ''
          readelf -h ${self.packages.${system}.guest}/share/jolt_world_guest.elf | tee header
          grep -q 'RISC-V' header
          grep -q 'EXEC' header
          readelf -d ${self.packages.${system}.guest}/share/jolt_world_guest.elf 2>&1 | grep -q 'no dynamic section'
          touch $out
        '';
      };
    };
}
