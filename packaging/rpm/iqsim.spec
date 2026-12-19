# Binary RPM for RHEL 9 (prompt 19, docs/install.md). Built by `cargo xtask package`
# from the staged, already checked tarball; nothing is compiled here. The macros
# iqsim_version, iqsim_stage (the tarball's top directory) and iqsim_tarball are
# defined by the xtask on the rpmbuild command line.
#
# The binary is shipped exactly as built and hashed in BUILD-INFO.txt: no strip, no
# debuginfo split, no build-id links, no other post-install processing, because run
# manifests identify the build and replay must find the same one.

%global debug_package %{nil}
%global __os_install_post %{nil}
%global _build_id_links none

Name:           iqsim
Version:        %{iqsim_version}
Release:        1%{?dist}
Summary:        Real-time deterministic RF scenario IQ simulator
# The simulator itself is unlicensed (internal); bundled third-party code is listed in
# /usr/share/licenses/iqsim/THIRD-PARTY.md (libzmq: LGPL-3.0 with the ZeroMQ static
# linking exception; Rust crates: MIT, Apache-2.0 and similar permissive licenses).
License:        Proprietary and LGPLv3 with exceptions and MIT and ASL 2.0
Source0:        %{iqsim_tarball}
ExclusiveArch:  x86_64 aarch64

%description
iqsim turns RF scenarios into IQ samples at simulated receivers, deterministically:
the same build, scenario, seed, event log and input assets always produce
bit-identical output, identified by a run manifest. Output goes to SigMF files,
strict acknowledged framed ZMQ streams, VITA-49 over UDP and a best-effort raw ZMQ
preview. The package holds the `sim` command, the starter library, example scenarios,
the scenario and control JSON Schemas, a GNU Radio receiver script and the documentation.
No CUDA toolkit or driver is needed.

%prep
%setup -q -n %{iqsim_stage}

%build
# Prebuilt: `cargo xtask package` (release, --locked, vendored crates).

%install
mkdir -p %{buildroot}%{_prefix}
cp -a bin share %{buildroot}%{_prefix}/

%files
%{_bindir}/sim
%{_datadir}/iqsim
%doc %{_docdir}/iqsim
%license %{_datadir}/licenses/iqsim

%changelog
* Sat Dec 19 2026 iqsim maintainers - 0.1.0-1
- First package (prompt 19).
