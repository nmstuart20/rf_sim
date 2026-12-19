//! Heterogeneous multi-device rendering on real GPUs (contracts §24.6), run by
//! `cargo xtask gpu-test`: a GPU plus the CPU backend, two CUDA streams of one GPU, and
//! every GPU present, with emitter partitions reduced exactly on the host and one
//! finalization on the host or a designated GPU, must match an unsplit CPU run bit
//! for bit (raw sums and final output, both taps, consecutive blocks, noise, LO, IQ
//! imbalance, decimation, AGC and ADC clipping). Skips without a GPU.

#![cfg(feature = "cuda")]

#[path = "../../iqsim-render/tests/support/hetero.rs"]
mod hetero;

use std::sync::Arc;

use iqsim_render::CpuBackend;
use iqsim_render::device::{Assignment, CpuDevice, Finalizer, Part, RenderDevice};
use iqsim_render_cuda::{CudaBackend, probe};

fn part(device: usize, weight: u32) -> Part {
    Part { device, weight }
}

#[test]
fn gpu_cpu_and_two_streams_match_an_unsplit_run() {
    let found = match probe() {
        Ok(d) if !d.is_empty() => d,
        Ok(_) => return eprintln!("skipping multi-device GPU test: no CUDA device present"),
        Err(e) => return eprintln!("skipping multi-device GPU test: {e}"),
    };
    let gpu0 = CudaBackend::new(found[0].ordinal).unwrap();
    assert!(gpu0.streams() >= 2, "a GPU needs two streams for this test");
    let sums = gpu0
        .on_stream(0)
        .upload_sums(&[1 << 28, -(1 << 28)])
        .unwrap();
    let format = iqsim_receiver::OutputFormat::Ci16;
    let expected = iqsim_receiver::Samples::Ci16(vec![8, -8]);
    assert_eq!(
        RenderDevice::finalize_port(&gpu0.on_stream(1), &sums, 1, format).unwrap(),
        expected
    );
    if let Some(other) = found.get(1) {
        let foreign = CudaBackend::new(other.ordinal).unwrap();
        assert!(matches!(
            foreign.finalize_port(&sums, 1, format),
            Err(iqsim_render_cuda::CudaError::Argument(_))
        ));
        assert_eq!(
            RenderDevice::finalize_port(&foreign, &sums, 1, format).unwrap(),
            expected
        );
    }
    // 0: stream 0 of GPU 0, 1: stream 1 of GPU 0, 2: the CPU, 3..: other GPUs.
    let mut devices: Vec<Arc<dyn RenderDevice>> = vec![
        Arc::new(gpu0.on_stream(0)),
        Arc::new(gpu0.on_stream(1)),
        Arc::new(CpuDevice::new(CpuBackend::new(2).with_chunk_len(256))),
    ];
    for d in &found[1..] {
        devices.push(Arc::new(CudaBackend::new(d.ordinal).unwrap()));
    }
    for d in &devices {
        eprintln!("multi-device test on {}", d.desc().name);
    }
    let all: Vec<Part> = (0..devices.len()).map(|d| part(d, 1 + d as u32)).collect();
    let mut assignments = vec![
        // Complete channel owned and finalized by the GPU (only output leaves it).
        Assignment::owner(0),
        // Complete GPU channel finalized on the host.
        Assignment::host_finalized(1),
        // Two streams of one GPU, reduced on the host, finalized on the host.
        Assignment {
            parts: vec![part(0, 1), part(1, 1)],
            finalizer: Finalizer::Host,
        },
        // Two streams, finalized on the second stream after the host reduction.
        Assignment {
            parts: vec![part(0, 2), part(1, 1)],
            finalizer: Finalizer::Device(1),
        },
        // GPU plus CPU, finalized on the GPU.
        Assignment {
            parts: vec![part(0, 3), part(2, 1)],
            finalizer: Finalizer::Device(0),
        },
        // GPU plus CPU, finalized on the host.
        Assignment {
            parts: vec![part(2, 1), part(0, 1)],
            finalizer: Finalizer::Host,
        },
        // A CPU channel finalized on the GPU (sums uploaded).
        Assignment {
            parts: vec![part(2, 1)],
            finalizer: Finalizer::Device(0),
        },
        // Every device at once.
        Assignment {
            parts: all.clone(),
            finalizer: Finalizer::Host,
        },
    ];
    if devices.len() > 3 {
        // A second GPU finalizes sums rendered on the first.
        assignments.push(Assignment {
            parts: all,
            finalizer: Finalizer::Device(3),
        });
    }
    let cov = hetero::check_equivalence(&devices, &assignments, 4, 0x2121);
    assert!(cov.clips > 0, "the ADC clip path was not exercised");
    assert!(cov.split_assignments >= 5 && cov.device_finalized >= 4);
    eprintln!("{cov:?}");
}
