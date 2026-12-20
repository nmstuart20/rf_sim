# Installing iqsim

This page covers installing the packaged simulator on RHEL 9, building packages, and building from source on a machine with no network access. To get started after installing, see [quickstart.md](quickstart.md).

## What a release contains

`cargo xtask package` writes these files to `target/package/`:

| File | Contents |
| --- | --- |
| `iqsim-<version>-<target>.tar.gz` | The install tree below. It is relocatable: unpack it anywhere. |
| `iqsim-<version>-1.el9.<arch>.rpm` | The same tree installed under `/usr`. Built only on Linux with `rpmbuild`. |
| `SHA256SUMS` | Checksums of both. |

The install tree:

```text
bin/sim                                 the simulator: one static-libzmq binary, CPU backend
share/iqsim/library/                    starter library (platform templates, antennas, presets, receiver profiles, scenario templates)
share/iqsim/examples/                   example scenarios, including gnuradio.toml for the quickstart
share/iqsim/schema/                     scenario.schema.json (editor autocompletion), control.schema.json (operator protocol)
share/iqsim/gnuradio/iqsim_rx.py        GNU Radio receiver for the strict bridge and the raw preview
share/iqsim/quickstart/quickstart-check.sh   the quickstart as a script
share/doc/iqsim/                        README, install, quickstart, transport and contracts docs, BUILD-INFO.txt
share/licenses/iqsim/                   THIRD-PARTY.md and every bundled crate's license files (libzmq: LGPL-3.0 with static-linking exception)
```

`sim` finds the starter library at `<bin>/../share/iqsim/library`, so `sim new --template …` works from the RPM and from an unpacked tarball alike. `BUILD-INFO.txt` records the target, compiler, git commit, `Cargo.lock` hash and the binary's SHA-256.

The default build needs no CUDA toolkit or driver. The CUDA backend sits behind the `cuda` cargo feature, which is off by default. Packaging rejects links to CUDA or NVIDIA libraries in every binary. Only sim-uhd may link UHD. A release built with `--cuda` carries a second binary, `sim-cuda`, in the same package; see [GPU rendering with sim-cuda](#gpu-rendering-with-sim-cuda).

## Runtime prerequisites

| Need | RHEL 9 package | Notes |
| --- | --- | --- |
| glibc 2.34 or later | `glibc` (base OS) | The binary is built on RHEL 9, so it needs RHEL 9 or newer. |
| C++ runtime | `libstdc++`, `libgcc` (base OS) | The vendored libzmq is C++ and statically linked. No libzmq package is used, even if one is installed. |
| `bash`, `coreutils`, `sed`, `grep` | base OS | Only for `quickstart-check.sh`. |
| GNU Radio 3.10 with gr-zeromq, `python3-zmq` | EPEL or site build | Optional, for the GNU Radio steps. `gnuradio.zeromq` imports pyzmq when it loads. |

A packaged `sim` links only `libc`, `libm`, `libgcc_s`, `libstdc++` and the dynamic loader, which `cargo xtask package` checks with `readelf -d`. libzmq is built without libsodium, so ZMQ CURVE encryption is not available. Keep strict and control endpoints on trusted networks or IPC.

## GPU rendering with sim-cuda

A package built with `cargo xtask package --cuda` holds both binaries: `bin/sim`, the default CPU-only build, and `bin/sim-cuda`, the same simulator with the CUDA render backend. The output is bit-identical on every backend (contracts §23), so the choice affects only speed. The install tree also gains `share/iqsim/cuda/iqsim.fatbin`.

| | Build machine | Target machine |
| --- | --- | --- |
| CUDA toolkit (`nvcc` 13.x, tested 13.4.92) | **required** (compiles the kernels) | not needed |
| NVIDIA driver | not needed | optional: supporting CUDA 13.0 or later (R580+). Without it, `sim-cuda` uses the CPU. |
| GPU | not needed | optional: compute capability 7.5 (e.g. T1000, RTX 20xx, GTX 16xx), 8.6 to 8.9 (RTX 30xx/40xx, A-series workstation), or 9.0+ (JIT-compiled from PTX). A 7.0, 7.2 or 8.0 device (V100, A100) has no image and falls back. |

`sim-cuda` loads `libcuda.so` when it starts. It links no CUDA library, so the one RPM installs and runs on machines with and without a GPU:

```sh
sudo rpm -i iqsim-0.1.0-1.el9.x86_64.rpm         # installs /usr/bin/sim and /usr/bin/sim-cuda
sim --version                                   # sim 0.1.0
sim-cuda --version                              # sim 0.1.0 (features: cuda)
sim-cuda backend                                # toolkit, fatbin hash, GPUs found, default backend
sim-cuda run --offline scenario.toml --out out   # auto: GPU 0 if usable, else the CPU, with a message:
#   sim: CUDA unavailable (no NVIDIA CUDA driver (libcuda.so) was found); using the CPU backend
sim-cuda run --offline scenario.toml --out out --backend cuda:1   # this GPU or fail (exit 1)
sim-cuda run --offline scenario.toml --out out --backend cpu      # never touch the driver
```

`run` and `replay` take `--backend auto|cpu|cuda|cuda:N`. With plain `sim`, `auto` and `cpu` are the CPU, and `cuda` fails. The manifest's `backend` section records the backend used: the device, or the reason for a fallback. `sim` and `sim-cuda` are different builds. A `sim-cuda` manifest records `features: ["cuda"]` and the fatbin's SHA-256, and replays only with `sim-cuda` from the same package, on any backend. A `sim` run replays only with `sim`. `share/iqsim/cuda/iqsim.fatbin` is a copy of the embedded kernels, kept for audit. `BUILD-INFO.txt` lists the toolkit, the architectures, the nvcc flags and the driver requirement.

## Install

Check the files first, then install the RPM. Neither step needs the network.

```sh
sha256sum -c SHA256SUMS
sudo rpm -i iqsim-0.1.0-1.el9.x86_64.rpm      # or: sudo dnf install --disablerepo='*' ./iqsim-0.1.0-1.el9.x86_64.rpm
rpm -V iqsim                                  # no output means every installed file is intact
sim --version
```

The RPM's automatic dependencies are the shared libraries above, all in the base OS. Remove it with `sudo rpm -e iqsim`.

From the tarball (no root needed):

```sh
tar -xzf iqsim-0.1.0-x86_64-unknown-linux-gnu.tar.gz -C /opt
export PATH=/opt/iqsim-0.1.0-x86_64-unknown-linux-gnu/bin:$PATH
sim new --list                                # shows /opt/…/share/iqsim/library/scenarios/terminal_area.toml
```

To check an installation end to end, run `bash /usr/share/iqsim/quickstart/quickstart-check.sh` (or `bash <tree>/share/iqsim/quickstart/quickstart-check.sh`). It runs every step of the quickstart in a temporary directory and prints `quickstart: ok`. It needs loopback TCP ports 5555, 5600 and 5601; set `IQSIM_QS_PORTS="<strict> <push> <preview>"` to move them.

## Replaying a run on an air-gapped machine

A run's manifest names its inputs by absolute path. `sim bundle` copies the run together with exactly the inputs it permits into one directory that can travel:

```sh
sim bundle out/first/run/manifest.json --out first-bundle   # checks every file against the manifest first
tar -czf first-bundle.tar.gz first-bundle                   # carry it across
# on the air-gapped machine:
tar -xzf first-bundle.tar.gz
sim replay --bundle first-bundle
```

The bundle holds:

- `bundle.json`, an index of every file with its length and SHA-256;
- `run/manifest.json` and, for a controlled run, `run/events.jsonl`;
- `files/`, with the scenario and every recorded input (IQ recordings, pattern grids, airframe files, the geoid grid), laid out relative to the deepest directory that held them all;
- `library/`, with every library item, as a library root.

`sim replay --bundle` verifies the index and the manifest's own records. It reads every input from the bundle and library items only from `library/`. It then re-renders the run and compares every output, truth and export hash. Nothing outside the bundle is read.

Two requirements:

- **The same build.** Replay refuses a manifest made by a different build (version, compiler, target, profile, `Cargo.lock` and source fingerprint; contracts §6). Install the same RPM on both machines. `BUILD-INFO.txt` and the manifest's `build` record show which one that is.
- **Plain relative input paths.** `sim bundle` refuses a run that would not resolve inside the bundle: an input named by an absolute path (it would be read from the replay machine's own files), reached through a symbolic link, or through a directory the bundle does not hold. It finds this when the bundle is made, not on the air-gapped machine. Reference inputs by plain paths relative to the scenario.

Without a bundle, `sim replay <manifest> --library-bundle <run>/run/library` still replays in place with library items taken only from the run's own copy (prompt 17).

## Building packages

On a connected RHEL 9 build machine with the pinned toolchain (`rust-toolchain.toml`) and the native prerequisites below:

```sh
sudo dnf install gcc gcc-c++ binutils rpm-build gzip
cargo fetch --locked            # once: the package step builds with --offline
cargo xtask package             # release build, staged tree check, tarball, RPM, SHA256SUMS
cargo xtask package --no-rpm    # tarball only (also the default on non-Linux hosts)
```

The package step builds `sim` with `cargo build --release --locked --offline`, so the crates must already be in the cargo cache (`cargo fetch --locked`) or vendored (below). It then stages the tree and runs the staged binary to check that:

- `--version` shows no extra features;
- templates are found beside the binary;
- every shipped example lints;
- only the libraries allowed above are linked.

`cargo xtask package --cuda` builds `sim` as above and then `sim-cuda` (`--features cuda`), and puts both into the same tree, tarball and `iqsim` RPM in `target/package/`. It needs `nvcc` (set `NVCC` or `CUDA_HOME` if it is not in `/usr/local/cuda/bin` or on `PATH`), but no GPU or driver. Besides the checks above, it checks that:

- `sim --version` still shows no features, and `sim-cuda --version` shows `(features: cuda)`;
- `sim-cuda` links only the allowed libraries;
- the shipped fatbin is the one embedded in `sim-cuda`;
- with every GPU hidden (`CUDA_VISIBLE_DEVICES=`), `sim-cuda` falls back to the CPU, says so and records the fallback in its manifest.

Only then does it write the archives. The tarball is deterministic: entries are sorted, owned by root:root, and dated to `SOURCE_DATE_EPOCH` or the last commit. The RPM repackages the checked tree as built: it does no strip and no debuginfo split, so the binary hash in `BUILD-INFO.txt` stays true.

### Native build prerequisites

| Prerequisite | RHEL 9 package | Used by |
| --- | --- | --- |
| Rust 1.99.1 (`rust-toolchain.toml`), profile minimal, with rustfmt and clippy | rustup or the standalone installer | everything |
| C compiler | `gcc` | `zeromq-src` (feature probes), `cc` |
| C++ compiler (C++11) | `gcc-c++` | `zeromq-src` compiles libzmq 4.3.4 from its bundled source |
| `ar` | `binutils` | static libzmq archive; `readelf` for the package check |
| `rpmbuild`, `gzip` | `rpm-build`, `gzip` | `cargo xtask package` |

The default build needs no cmake, autotools, pkg-config or libsodium, and no build script downloads anything. `package --cuda` also needs the CUDA 13.x toolkit's `nvcc` (`cuda-nvcc-13-x` from NVIDIA's RHEL 9 repository, or the runfile installer), at build time only. The vendored crates already include cudarc and libloading. HIL (prompt 24) adds the UHD runtime and device images.

## Building from source without network access

### 1. On a connected machine

```sh
git clone <iqsim repository> iqsim && cd iqsim
cargo xtask vendor                              # cargo vendor --locked --versioned-dirs vendor
rustup toolchain install 1.99.1 --profile minimal -c rustfmt,clippy   # if not already installed
tar -czf iqsim-src.tar.gz --exclude=./target -C .. iqsim
```

Carry the source archive, which includes `vendor/`, across. Carry a Rust toolchain too. Use either the standalone installer `rust-1.99.1-<target>.tar.xz` with its `install.sh`, or a copy of `~/.rustup` and `~/.cargo/bin` from a machine with the same target. Bring the `gcc`, `gcc-c++`, `binutils` and `rpm-build` RPMs from the site mirror if the build host lacks them.

### 2. On the air-gapped machine

Point cargo at the vendored crates for every command, including the ones `cargo xtask package` runs itself:

```sh
cat .cargo/vendored.toml >> .cargo/config.toml
```

(`cargo --config .cargo/vendored.toml build --release --locked --offline -p iqsim-cli` builds `sim` alone without that change, but `cargo xtask package` does not pass a `--config` on to the cargo commands it runs.) Then check that the build really needs no network, and package:

```sh
packaging/verify-offline-build.sh      # empty CARGO_HOME, vendored sources, --locked --offline, network disabled
cargo xtask package
```

`verify-offline-build.sh` first takes networking away and checks it: TCP probes to three public addresses must fail inside the same sandbox, and a shell that cannot probe at all fails the script. Then it builds with an empty `CARGO_HOME`, so no cached crate can stand in for a vendored one, and with unreachable proxies. Finally it runs the binary.

The sandbox depends on the host:

- On Linux it uses `unshare -rn`, a new user and network namespace.
- On macOS it uses `sandbox-exec` with a deny-network profile.
- Inside a container started with `--network=none`, pass `--isolation external`. Removing the network is then the caller's job; the probes are only a sanity check that catches an obviously open network, not proof of isolation.

### Internal registry instead of `vendor/`

Sites with a crates.io mirror can skip `vendor/`. Edit the URL in `.cargo/internal-registry.toml` to the mirror's sparse index, then use it like `vendored.toml`. `Cargo.lock` pins every crate by checksum and `--locked` refuses changes, so the mirror must serve exactly the crates.io contents. Mirror credentials belong in `$CARGO_HOME/credentials.toml`, never in the repository.

## Container test

If podman is available, `cargo xtask container-test` exercises the whole air-gapped path on a RHEL 9-compatible image (default `registry.access.redhat.com/ubi9/ubi`; `--base IMAGE` to change it):

1. It builds a builder image with the native prerequisites and the pinned toolchain. This is the only networked step, done once per toolchain.
2. In the builder, with `--network=none` and the source mounted read-only, it runs `verify-offline-build.sh --isolation external`, then `cargo xtask package` from `vendor/`.
3. In a fresh base container, also with `--network=none`, it installs the RPM with `rpm -i` and verifies it with `rpm -V`. It runs `quickstart-check.sh` there, and checks that the unpacked tarball finds its own starter library.

`cargo xtask container-test --cuda` checks the `sim-cuda` fallback instead. It runs `cargo xtask package --cuda` on the host, since `nvcc` is a build-time tool and is not in the builder image. It then installs that RPM in a fresh base container that has no NVIDIA driver and no network, and checks that:

- `sim` is the default build;
- `sim-cuda backend` reports no driver;
- `sim-cuda run` falls back and records the fallback;
- the run replays with `sim-cuda`, and `sim` refuses it;
- `--backend cuda` fails;
- the quickstart passes with `SIM=sim-cuda`.

It runs `cargo xtask vendor` first if `vendor/` is missing or lacks a crate in `Cargo.lock`, and builds for the podman machine's architecture. On a small podman machine, pass `--jobs 2` to limit build memory. When podman is not usable, the command prints a message and exits successfully.

## UHD 4.6 offline kit

The optional `--uhd` package flag adds `sim-uhd` to the same RPM and tarball. It can be combined with `--cuda`. The three binaries have separate build identities. Use the same binary for replay. The RPM deliberately excludes libuhd from automatic requirements so CPU and CUDA users can install it without a radio stack.

On the connected RHEL 9 staging machine collect signed EPEL `uhd-4.6.0.0-4.el9` and `uhd-devel` of the same release, dependency RPMs, `pkgconf-pkg-config`, `clang-libs` (libclang for bindgen) and the usual build prerequisites. Only the runtime RPM and its dependencies are needed on a playback host. Include the vendored crates for the locked workspace. Use the EPEL downloader from that release on the connected machine to prepare a separate image kit.

```sh
mkdir -p images
/usr/bin/uhd_images_downloader -i "$PWD/images" -t 'b2xx_common_fw_default|b2xx_b205mini_fpga_default|x4xx_x410_fpga_default'
(cd images && find . -type f -print0 | sort -z | xargs -0 sha256sum) > images.sha256
```

Transfer the inventory, files and trusted checksums together. On the disconnected builder verify them and select the RPM headers and runtime explicitly if another UHD is installed in /usr/local.

```sh
(cd images && sha256sum -c ../images.sha256)
export PKG_CONFIG_PATH=/usr/lib64/pkgconfig LD_LIBRARY_PATH=/usr/lib64
export UHD_IMAGES_DIR="$PWD/images"
pkg-config --exact-version=4.6.0.0 uhd
cargo xtask package --uhd --cuda
```

The package check requires the exact UHD version, soname `libuhd.so.4.6.0`, and a successful discovery command. No connected radio is required. With `UHD_IMAGES_DIR` set it checks inventory revisions and nonempty firmware and FPGA files for both radios. The pins from the EPEL downloader are B2xx firmware 7f7d016, B205mini FPGA 92c09f7 and X410 FPGA e547a6b (CG_400 bitstream and overlay). With the variable unset the image check is skipped. The separate checksum step verifies actual file bytes.

On the target verify the transferred kit again, install the local runtime RPMs and point `UHD_IMAGES_DIR` to the verified directory. Check the RPM's `/usr/lib/udev/rules.d/10-usrp-uhd.rules` and reconnect USB devices after rule activation. For X410 check the device-side filesystem, MPM and loaded FPGA against [the UHD 4.6 X4xx manual](https://files.ettus.com/manual_archive/v4.6.0.0/html/page_usrp_x4xx.html). Staging the kit does not update a radio. Check `ldd /usr/bin/sim-uhd` and `sim-uhd hil probe --json` before following [the conducted test procedure](hil.md).
