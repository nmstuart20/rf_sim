//! Lint advisories and the output budget (prompt 18; contracts §8, §21).

#![forbid(unsafe_code)]

use iqsim_scenario::budget::{self, DeviceTraffic, PartitionTraffic, ResourceStatus, TransferKind};
use iqsim_scenario::{Diagnostic, Scenario, Severity, advise, lint, parse};

const HEAD: &str = r#"schema_version = 1
epoch = 2026-01-01T00:00:00Z
seed = 7
run_mode = "realtime"
[metadata]
name = "t"
[[platforms]]
name = "a"
position = { lat = 0, lon = 0, alt = "1000 m ellipsoid" }
mounts = [{ name = "m", antenna = "isotropic" }]
[[platforms]]
name = "s"
position = { lat = 0.1, lon = 0, alt = "0 m ellipsoid" }
mounts = [{ name = "mast", antenna = "isotropic" }]
[[emitters]]
name = "cw"
platform = "a"
mount = "m"
frequency = "1090 MHz"
power = "30 dBm"
behavior = "always_on"
waveform = "cw"
[[receivers]]
name = "rx"
platform = "s"
mount = "mast"
"#;

fn scenario(body: &str) -> (String, Scenario) {
    let source = format!("{HEAD}{body}");
    let errors: Vec<Diagnostic> = lint(&source);
    assert!(errors.is_empty(), "{errors:?}");
    let s = parse(&source).unwrap();
    (source, s)
}

/// (severity, line, message) of every advisory.
fn advisories(body: &str, realtime: bool) -> Vec<(Severity, usize, String)> {
    let (source, s) = scenario(body);
    advise(&s, source.len(), realtime)
        .into_iter()
        .map(|d| {
            assert!(d.help.is_some(), "every advisory says how to fix it: {d:?}");
            (d.severity, d.location(&source).unwrap().0, d.message)
        })
        .collect()
}

fn channel(name: &str, f: &str, rate: &str, bw: &str, sinks: &str) -> String {
    format!(
        "[[receivers.channels]]\nname = \"{name}\"\ncenter_frequency = \"{f}\"\nsample_rate = \"{rate}\"\nbandwidth = \"{bw}\"\nsinks = [{sinks}]\n"
    )
}

fn vita(name: &str, port: u16, resource: &str) -> String {
    format!(
        "[[sinks]]\nname = \"{name}\"\nkind = \"vita49\"\nendpoint = \"udp://192.0.2.1:{port}\"\nmtu = 1500\nresources = [\"{resource}\"]\n"
    )
}

const GBE: &str = "[[resources]]\nname = \"gbe\"\nkind = \"nic\"\ncapacity = \"1 Gb/s\"\n";

/// Plan "Output/resource budget": two 20 MS/s sc16 streams sharing 1 GbE need at
/// least 1.28 Gb/s and fail, though each fits alone.
#[test]
fn two_20_msps_sc16_streams_on_one_gbe_fail_though_each_fits_alone() {
    let one = format!(
        "{}{}{GBE}",
        channel("c0", "1090 MHz", "20 MS/s", "16 MHz", "\"v0\""),
        vita("v0", 4991, "gbe")
    );
    let (_, s) = scenario(&one);
    let b = budget::budget(&s, true);
    let r = &b.resources[0];
    assert!(
        r.needed_bps() > 640e6 && r.needed_bps() < 900e6,
        "{}",
        r.needed_bps()
    );
    assert!(matches!(r.status, ResourceStatus::Ok(_)));
    assert!(!b.overloaded());

    let two = format!(
        "{}{}{}{}{GBE}",
        channel("c0", "1090 MHz", "20 MS/s", "16 MHz", "\"v0\""),
        channel("c1", "1030 MHz", "20 MS/s", "16 MHz", "\"v1\""),
        vita("v0", 4991, "gbe"),
        vita("v1", 4992, "gbe")
    );
    let (source, s) = scenario(&two);
    let b = budget::budget(&s, true);
    let r = &b.resources[0];
    // Payload alone: 2 × 20e6 × 4 B × 8 b = 1.28 Gb/s; packet headers add to it.
    assert_eq!(b.sinks.iter().map(|k| k.payload_bps).sum::<f64>(), 1.28e9);
    assert!(r.needed_bps() >= 1.28e9);
    assert!(matches!(r.status, ResourceStatus::Over(x) if x > 1.0));
    assert!(b.overloaded());
    let d = budget::diagnostics(&b, &s);
    assert_eq!(d.len(), 1);
    assert!(d[0].is_error());
    assert!(d[0].message.contains("over its real-time budget"));
    assert!(d[0].message.contains("v0") && d[0].message.contains("v1"));
    // The error points at the resource's name.
    let (line, _) = d[0].location(&source).unwrap();
    assert_eq!(source.lines().nth(line - 1).unwrap(), "name = \"gbe\"");

    // Offline, the same overload is a warning that names the pacing it implies.
    let b = budget::budget(&s, false);
    let d = budget::diagnostics(&b, &s);
    assert_eq!(d[0].severity, Severity::Warning);
    let help = d[0].help.as_deref().unwrap();
    assert!(help.contains("× real time"), "{help}");
    assert!(help.contains("cannot slow the sender down"), "{help}");
}

#[test]
fn headroom_sets_the_usable_rate_and_nic_directions_are_separate() {
    let body = format!(
        "{}{}[[resources]]\nname = \"gbe\"\nkind = \"nic\"\ncapacity = \"1 Gb/s\"\nheadroom = 0.5\n",
        channel("c0", "1090 MHz", "20 MS/s", "16 MHz", "\"v0\""),
        vita("v0", 4991, "gbe")
    );
    let (_, s) = scenario(&body);
    let b = budget::budget(&s, true);
    assert_eq!(b.resources[0].usable_bps, Some(0.5e9));
    assert!(b.overloaded(), "0.67 Gb/s against 0.5 Gb/s usable");

    // A framed stream's acknowledgements flow inbound: a NIC is checked per
    // direction, a disk on the sum.
    let body = format!(
        "{}[[sinks]]\nname = \"f\"\nkind = \"zmq_framed\"\nendpoint = \"tcp://192.0.2.1:5555\"\nconsumers = [\"c\"]\nresources = [\"gbe\"]\n{GBE}",
        channel("c0", "1090 MHz", "10 MS/s", "8 MHz", "\"f\"")
    );
    let (_, s) = scenario(&body);
    let b = budget::budget(&s, true);
    let r = &b.resources[0];
    assert!(r.duplex);
    assert!(r.in_bps > 0.0 && r.in_bps < r.out_bps);
    assert_eq!(r.needed_bps(), r.out_bps);
}

#[test]
fn fan_out_copies_multiply_framed_traffic() {
    let sink = |consumers: &str| {
        format!(
            "{}[[sinks]]\nname = \"f\"\nkind = \"zmq_framed\"\nendpoint = \"tcp://192.0.2.1:5555\"\nconsumers = [{consumers}]\nresources = [\"gbe\"]\n{GBE}",
            channel("c0", "1090 MHz", "10 MS/s", "8 MHz", "\"f\"")
        )
    };
    let (_, one) = scenario(&sink("\"a\""));
    let (_, three) = scenario(&sink("\"a\", \"b\", \"c\""));
    let one = budget::budget(&one, true);
    let three = budget::budget(&three, true);
    assert_eq!(three.sinks[0].copies, 3);
    let ratio = three.sinks[0].out_bps / one.sinks[0].out_bps;
    assert!((ratio - 3.0).abs() < 1e-9, "{ratio}");
    assert!(!one.overloaded());
    assert!(three.overloaded());
}

#[test]
fn unknown_capacity_and_unmapped_sinks_are_unverified_with_a_measurement_step() {
    let body = format!(
        "{}[[sinks]]\nname = \"r0\"\nkind = \"sigmf\"\nresources = [\"disk\"]\n[[sinks]]\nname = \"r1\"\nkind = \"sigmf\"\n[[resources]]\nname = \"disk\"\nkind = \"disk\"\n",
        channel("c0", "1090 MHz", "10 MS/s", "8 MHz", "\"r0\", \"r1\"")
    );
    let (_, s) = scenario(&body);
    let b = budget::budget(&s, true);
    assert!(matches!(b.resources[0].status, ResourceStatus::Unverified));
    assert!(!b.overloaded());
    let d = budget::diagnostics(&b, &s);
    assert_eq!(d.len(), 2);
    assert!(d.iter().all(|d| d.severity == Severity::Warning));
    assert!(
        d.iter()
            .any(|d| d.message.contains("unverified") && d.message.contains("r1"))
    );
    assert!(d.iter().any(|d| d.help.as_deref().unwrap().contains("fio")));
}

/// Prompt 21 adds two-i64-per-complex-sample partition transfers on PCIe; the
/// budget sums them with the sinks' traffic already.
#[test]
fn partition_transfers_load_pcie_links() {
    let body = format!(
        "{}[[sinks]]\nname = \"r0\"\nkind = \"sigmf\"\n[[resources]]\nname = \"pcie0\"\nkind = \"pcie\"\ncapacity = \"16 GB/s\"\n",
        channel("c0", "1090 MHz", "100 MS/s", "80 MHz", "\"r0\"")
    );
    let (_, s) = scenario(&body);
    let partitions = |n| {
        vec![PartitionTraffic {
            resource: "pcie0".to_owned(),
            stream: "rx.c0".to_owned(),
            rate: (100_000_000, 1),
            partitions: n,
        }]
    };
    let b = budget::budget_with(
        &s,
        true,
        partitions(4).into_iter().map(Into::into).collect(),
    );
    let r = &b.resources[0];
    // 4 partitions × 100 MS/s × 16 B × 8 b = 51.2 Gb/s, under 0.9 × 128 Gb/s.
    assert_eq!(r.out_bps + r.in_bps, 51.2e9);
    assert!(!b.overloaded());
    let b = budget::budget_with(
        &s,
        true,
        partitions(10).into_iter().map(Into::into).collect(),
    );
    assert!(b.overloaded(), "128 Gb/s against 115.2 Gb/s usable");
}

#[test]
fn a_10_w_transponder_is_implausible_and_a_250_w_one_is_not() {
    let xpdr = |power: &str| {
        format!(
            "{}[[emitters]]\nname = \"x\"\nplatform = \"a\"\nmount = \"m\"\nfrequency = \"1090 MHz\"\npower = \"{power}\"\nbehavior = \"mode_ac_transponder\"\nwaveform = \"mode_ac_reply\"\n[emitters.mode_ac_transponder]\nsquawk = \"1200\"\n",
            channel("c0", "1090 MHz", "10 MS/s", "8 MHz", "")
        )
    };
    let low = advisories(&xpdr("10 W"), false);
    assert!(
        low.iter().any(|(sev, _, m)| *sev == Severity::Warning
            && m.contains("transponder power of 40.0 dBm is implausible")),
        "{low:?}"
    );
    let ok = advisories(&xpdr("250 W"), false);
    assert!(
        !ok.iter().any(|(_, _, m)| m.contains("implausible")),
        "{ok:?}"
    );
}

#[test]
fn unattached_antennas_unmounted_emitters_and_overlapping_channels_warn() {
    let body = format!(
        "[[antennas]]\nname = \"spare\"\nkind = \"half_wave_dipole\"\n[[emitters]]\nname = \"loose\"\nplatform = \"a\"\nfrequency = \"1090 MHz\"\npower = \"0 dBm\"\nbehavior = \"always_on\"\nwaveform = \"cw\"\n{}{}",
        channel("c0", "1090 MHz", "10 MS/s", "8 MHz", ""),
        channel("c1", "1093 MHz", "10 MS/s", "8 MHz", "")
    );
    let found = advisories(&body, false);
    let has = |s: &str| found.iter().any(|(_, _, m)| m.contains(s));
    assert!(has("antenna \"spare\" is not attached"), "{found:?}");
    assert!(has("emitter \"loose\" sets no `mount`"), "{found:?}");
    assert!(has("overlaps channel \"c0\""), "{found:?}");
    assert!(found.iter().all(|(sev, _, _)| *sev == Severity::Warning));
    // Sorted by position in the file.
    assert!(found.windows(2).all(|w| w[0].1 <= w[1].1), "{found:?}");
}

#[test]
fn every_plausibility_range_is_ordered_and_cited() {
    for p in iqsim_scenario::PLAUSIBILITY {
        assert!(p.min < p.max, "{}", p.what);
        assert!(!p.basis.is_empty(), "{}", p.what);
    }
}

#[test]
fn headroom_outside_its_range_is_a_lint_error() {
    let source = format!(
        "{HEAD}{}[[resources]]\nname = \"n\"\nkind = \"nic\"\ncapacity = \"1 Gb/s\"\nheadroom = 0.95\n",
        channel("c0", "1090 MHz", "10 MS/s", "8 MHz", "")
    );
    let errors = lint(&source);
    assert!(
        errors.iter().any(|d| d
            .message
            .contains("headroom must be a fraction from 0 to 0.9")),
        "{errors:?}"
    );
}

// Regressions from the prompt 18 review.

/// The VITA-49 packetizer splits at context boundaries: two 20 MS/s sc16 streams
/// with 5 µs contexts send one 100-sample packet per interval (plus a context
/// packet), 1.9584 Gb/s in all, over the 1.8 Gb/s usable of a 2 Gb/s NIC.
#[test]
fn vita_context_boundaries_split_packets() {
    let sink = |name: &str, port: u16| {
        format!(
            "[[sinks]]\nname = \"{name}\"\nkind = \"vita49\"\nendpoint = \"udp://192.0.2.1:{port}\"\ncontext_interval = \"5 us\"\nresources = [\"nic\"]\n"
        )
    };
    let body = format!(
        "{}{}{}{}[[resources]]\nname = \"nic\"\nkind = \"nic\"\ncapacity = \"2 Gb/s\"\n",
        channel("c0", "1090 MHz", "20 MS/s", "16 MHz", "\"v0\""),
        channel("c1", "1030 MHz", "20 MS/s", "16 MHz", "\"v1\""),
        sink("v0", 4991),
        sink("v1", 4992)
    );
    let (_, s) = scenario(&body);
    let b = budget::budget(&s, true);
    // Per stream and second: 200 000 data packets of 400 B + 86 B of headers and
    // 200 000 context packets of 60 + 66 B.
    let per_stream = 200_000.0 * (400.0 + 86.0 + 60.0 + 66.0) * 8.0;
    assert!(
        (b.resources[0].out_bps - 2.0 * per_stream).abs() < 1.0,
        "{}",
        b.resources[0].out_bps
    );
    assert!(b.overloaded());
}

/// A small DATA message takes a TCP segment of its own: 100 kS/s sc16 in 1 ms
/// blocks is 483-byte messages, 4.584 Mb/s on the wire, over 4.5 Mb/s usable.
#[test]
fn small_framed_messages_take_whole_segments() {
    let body = format!(
        "{}[[sinks]]\nname = \"f\"\nkind = \"zmq_framed\"\nendpoint = \"tcp://192.0.2.1:5555\"\nconsumers = [\"c\"]\nwindow_blocks = 1\nresources = [\"nic\"]\n[[resources]]\nname = \"nic\"\nkind = \"nic\"\ncapacity = \"5 Mb/s\"\n",
        channel("c0", "1090 MHz", "100 kS/s", "80 kHz", "\"f\"")
    );
    let (_, s) = scenario(&body);
    let b = budget::budget(&s, true);
    // 400 B payload + 9 + 72 + 2 = 483 B, one segment of 90 B more, per block.
    assert_eq!(b.sinks[0].out_bps, (483.0 + 90.0) * 1000.0 * 8.0);
    assert!(b.overloaded());
}

/// Decimated output counts alternate (364, 363 at 727 kS/s, factor 2), so VITA
/// packets average 1.5 per block, not 2: two such streams fit 28.4 Mb/s.
#[test]
fn decimated_streams_count_packets_per_actual_block() {
    let ch = |name: &str, f: &str, sink: &str| {
        format!(
            "[[receivers.channels]]\nname = \"{name}\"\ncenter_frequency = \"{f}\"\nsample_rate = \"727 kS/s\"\nbandwidth = \"500 kHz\"\ndecimation = {{ factor = 2 }}\nsinks = [\"{sink}\"]\n"
        )
    };
    let body = format!(
        "{}{}{}{}[[resources]]\nname = \"gbe\"\nkind = \"nic\"\ncapacity = \"28.4 Mb/s\"\n",
        ch("c0", "1090 MHz", "v0"),
        ch("c1", "1030 MHz", "v1"),
        vita("v0", 4991, "gbe"),
        vita("v1", 4992, "gbe")
    );
    let (_, s) = scenario(&body);
    let b = budget::budget(&s, true);
    // Per stream and second: 363 500 samples × 4 B, 1500 packets × 86 B, and one
    // context packet of 126 B.
    let per_stream = (363_500.0 * 4.0 + 1500.0 * 86.0 + 126.0) * 8.0;
    assert!((b.resources[0].out_bps - 2.0 * per_stream).abs() < 1.0);
    assert!(!b.overloaded(), "{:?}", b.resources[0].status);
}

/// Needing exactly the usable rate fits (800 MB/s with headroom 0.9 is 640 Mb/s).
#[test]
fn exactly_the_usable_rate_fits() {
    let body = format!(
        "{}[[sinks]]\nname = \"r\"\nkind = \"sigmf\"\nresources = [\"d\"]\n[[resources]]\nname = \"d\"\nkind = \"disk\"\ncapacity = \"800 MB/s\"\nheadroom = 0.9\n",
        channel("c0", "1090 MHz", "20 MS/s", "16 MHz", "\"r\"")
    );
    let (_, s) = scenario(&body);
    let b = budget::budget(&s, true);
    assert!(matches!(b.resources[0].status, ResourceStatus::Ok(_)));
}

/// A disk carries both directions on one sum; a PCIe root carries host-to-device
/// sink traffic and device-to-host partition sums in opposite directions.
#[test]
fn disks_sum_directions_and_pcie_separates_partitions_from_sinks() {
    let framed = |resource: &str| {
        format!(
            "{}[[sinks]]\nname = \"f\"\nkind = \"zmq_framed\"\nendpoint = \"tcp://192.0.2.1:5555\"\nconsumers = [\"c\"]\nresources = [\"{resource}\"]\n",
            channel("c0", "1090 MHz", "100 MS/s", "80 MHz", "\"f\"")
        )
    };
    let (_, s) = scenario(&format!(
        "{}[[resources]]\nname = \"d\"\nkind = \"disk\"\ncapacity = \"10 GB/s\"\n",
        framed("d")
    ));
    let r = &budget::budget(&s, true).resources[0];
    assert!(!r.duplex && r.in_bps > 0.0);
    assert_eq!(r.needed_bps(), r.out_bps + r.in_bps);

    let (_, s) = scenario(&format!(
        "{}[[resources]]\nname = \"p\"\nkind = \"pcie\"\ncapacity = \"2 GB/s\"\n",
        framed("p")
    ));
    let part = PartitionTraffic {
        resource: "p".to_owned(),
        stream: "rx.c0".to_owned(),
        rate: (100_000_000, 1),
        partitions: 1,
    };
    let b = budget::budget_with(&s, true, vec![part.clone().into()]);
    let r = &b.resources[0];
    // 12.8 Gb/s of sums inbound, about 3.3 Gb/s of sink traffic outbound: the
    // larger direction is checked, not the sum (14.4 Gb/s usable).
    assert_eq!(r.in_bps - b.sinks[0].in_bps, 12.8e9);
    assert_eq!(r.needed_bps(), r.in_bps);
    assert!(!b.overloaded(), "{:?}", r.status);

    // A partition over an undeclared resource is reported, not dropped.
    let b = budget::budget_with(
        &s,
        true,
        vec![
            PartitionTraffic {
                resource: "nowhere".to_owned(),
                ..part
            }
            .into(),
        ],
    );
    let d = budget::diagnostics(&b, &s);
    assert!(
        d.iter()
            .any(|d| d.message.contains("\"nowhere\"") && d.message.contains("unverified")),
        "{d:?}"
    );
}

/// Two GPU links behind one root (prompt 21, contracts §24.4): PCIe is full duplex,
/// so the 25.6 Gb/s of sums returning fits each 4 GB/s link but not the 3 GB/s root
/// (21.6 Gb/s usable). Each link fits, the
/// root carries both and the NIC behind it, and is the resource that overloads.
#[test]
fn a_shared_root_carries_every_link_and_sink_behind_it() {
    let body = format!(
        "{}{}[[resources]]\nname = \"root\"\nkind = \"pcie\"\ncapacity = \"3 GB/s\"\n\
         [[resources]]\nname = \"g0\"\nkind = \"pcie\"\ncapacity = \"4 GB/s\"\nvia = \"root\"\n\
         [[resources]]\nname = \"g1\"\nkind = \"pcie\"\ncapacity = \"4 GB/s\"\nvia = \"root\"\n\
         [[resources]]\nname = \"gbe\"\nkind = \"nic\"\ncapacity = \"10 Gb/s\"\nvia = \"root\"\n\
         [[devices]]\nname = \"cuda:0\"\nresources = [\"g0\"]\n\
         [[devices]]\nname = \"cuda:1\"\nresources = [\"g1\"]\npath_rate = 2.5e9\n",
        channel("c0", "1090 MHz", "100 MS/s", "80 MHz", "\"v\""),
        vita("v", 4991, "gbe")
    );
    let (_, s) = scenario(&body);
    assert_eq!(s.devices.len(), 2);
    assert_eq!(
        s.devices[1].path_rate.as_ref().map(|r| *r.get_ref()),
        Some(2.5e9)
    );
    assert_eq!(budget::crossed(&s, &["g0"]), ["g0", "root"]);
    assert_eq!(budget::crossed(&s, &["g0", "g1"]), ["g0", "root", "g1"]);
    // Raw sums of one 100 MS/s partition per GPU: 1.6 GB/s = 12.8 Gb/s each.
    let sums = |device: &str, resource: &str| DeviceTraffic {
        resources: vec![resource.into()],
        device: device.into(),
        stream: "rx.c0".into(),
        kind: TransferKind::Partition,
        out_bps: 0.0,
        in_bps: 12.8e9,
    };
    let one = budget::budget_with(&s, true, vec![sums("cuda:0", "g0")]);
    assert!(!one.overloaded(), "{:?}", one.resources);
    let two = budget::budget_with(&s, true, vec![sums("cuda:0", "g0"), sums("cuda:1", "g1")]);
    let load = |b: &budget::Budget, name: &str| {
        b.resources.iter().find(|r| r.name == name).unwrap().clone()
    };
    let mut multi = sums("cuda:0", "g0");
    multi
        .resources
        .extend(["root", "g1", "g0"].map(String::from));
    let overlap = budget::budget_with(&s, true, vec![multi]);
    for name in ["g0", "g1", "root"] {
        assert_eq!(load(&overlap, name).in_bps, 12.8e9);
    }
    // The NIC's 400 MB/s of VITA-49 also crosses the root.
    let root = load(&two, "root");
    assert!(root.out_bps > 3.2e9, "{root:?}");
    assert!((root.in_bps - 25.6e9).abs() < 1.0, "{root:?}");
    assert!(matches!(root.status, ResourceStatus::Over(_)), "{root:?}");
    assert!(!matches!(load(&two, "g0").status, ResourceStatus::Over(_)));
    assert!(two.overloaded());
    // Real time refuses it: the diagnostic is an error naming the root.
    let d = budget::diagnostics(&two, &s);
    assert!(
        d.iter()
            .any(|d| d.is_error() && d.message.contains("\"root\"")),
        "{d:?}"
    );
    // Offline only warns.
    let offline = budget::budget_with(&s, false, vec![sums("cuda:0", "g0"), sums("cuda:1", "g1")]);
    assert!(
        budget::diagnostics(&offline, &s)
            .iter()
            .all(|d| !d.is_error())
    );
}

#[test]
fn malformed_devices_and_via_chains_are_lint_errors() {
    let base = format!(
        "{}[[sinks]]\nname = \"r\"\nkind = \"sigmf\"\n\
         [[resources]]\nname = \"p\"\nkind = \"pcie\"\ncapacity = \"16 GB/s\"\n\
         [[resources]]\nname = \"n\"\nkind = \"nic\"\ncapacity = \"1 Gb/s\"\n",
        channel("c0", "1090 MHz", "10 MS/s", "8 MHz", "\"r\"")
    );
    let ok = format!(
        "{base}[[devices]]\nname = \"cpu\"\n[[devices]]\nname = \"cuda:3\"\nresources = [\"p\"]\n"
    );
    assert!(lint(&format!("{HEAD}{ok}")).is_empty());
    for (extra, expect) in [
        ("[[devices]]\nname = \"gpu0\"\n", "`cpu` or `cuda:N`"),
        ("[[devices]]\nname = \"cuda:x\"\n", "`cpu` or `cuda:N`"),
        ("[[devices]]\nname = \"cuda:00\"\n", "`cpu` or `cuda:N`"),
        (
            "[[devices]]\nname = \"cuda:0\"\n[[devices]]\nname = \"cuda:0\"\n",
            "declared twice",
        ),
        (
            "[[devices]]\nname = \"cpu\"\nresources = [\"p\"]\n",
            "names no resources",
        ),
        (
            "[[devices]]\nname = \"cuda:0\"\nresources = [\"n\"]\n",
            "not a PCIe link",
        ),
        (
            "[[devices]]\nname = \"cuda:0\"\nresources = [\"q\"]\n",
            "\"q\"",
        ),
        (
            "[[devices]]\nname = \"cuda:0\"\npath_rate = 0.0\n",
            "path_rate must be a positive",
        ),
        (
            "[[resources]]\nname = \"a\"\nkind = \"pcie\"\nvia = \"b\"\n[[resources]]\nname = \"b\"\nkind = \"pcie\"\nvia = \"a\"\n",
            "leads back to itself",
        ),
        (
            "[[resources]]\nname = \"a\"\nkind = \"pcie\"\nvia = \"zz\"\n",
            "\"zz\"",
        ),
    ] {
        let errors = lint(&format!("{HEAD}{base}{extra}"));
        assert!(
            errors
                .iter()
                .any(|d| d.is_error() && d.message.contains(expect)),
            "{extra}: {errors:?}"
        );
        assert!(errors.iter().all(|d| d.help.is_some()), "{errors:?}");
    }
}
