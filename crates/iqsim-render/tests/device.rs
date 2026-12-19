#![forbid(unsafe_code)]

//! Multi-device partitioning on CPU devices (contracts §24.6): emitter partitions over
//! several CPU entries, reduced exactly and finalized once on the host or a
//! designated device, match an unsplit run bit for bit. The same harness runs on GPUs
//! in `iqsim-render-cuda/tests/multi.rs`.

mod support {
    pub mod hetero;
}

use std::sync::Arc;

use iqsim_render::device::{
    Assignment, CpuDevice, Finalizer, Part, RenderDevice, reduce_exact, render_assigned, split_work,
};
use iqsim_render::synthetic::{Workload, work_list};
use iqsim_render::{CpuBackend, RenderError};
use support::hetero::{check_equivalence, mixed_list};

fn devices() -> Vec<Arc<dyn RenderDevice>> {
    vec![
        Arc::new(CpuDevice::with_id(CpuBackend::new(1), "cpu:a")),
        Arc::new(CpuDevice::with_id(
            CpuBackend::new(3).with_chunk_len(13),
            "cpu:b",
        )),
        Arc::new(CpuDevice::with_id(
            CpuBackend::new(2).with_chunk_len(4096),
            "cpu:c",
        )),
    ]
}

fn part(device: usize, weight: u32) -> Part {
    Part { device, weight }
}

#[test]
fn split_cpu_partitions_match_an_unsplit_run() {
    let assignments = [
        Assignment::host_finalized(0),
        Assignment::owner(1),
        Assignment {
            parts: vec![part(0, 1), part(1, 1)],
            finalizer: Finalizer::Host,
        },
        Assignment {
            parts: vec![part(0, 3), part(1, 1), part(2, 2)],
            finalizer: Finalizer::Device(2),
        },
        // A complete channel rendered on one device and finalized on another.
        Assignment {
            parts: vec![part(2, 1)],
            finalizer: Finalizer::Device(0),
        },
    ];
    let cov = check_equivalence(&devices(), &assignments, 4, 0x21);
    assert_eq!(cov.split_assignments, 2);
    assert!(cov.clips > 0, "the ADC clip path was not exercised");
    assert_eq!(cov.blocks, 4 * 4 * 2 + 2 * 4);
}

#[test]
fn split_keeps_each_emission_together_and_balances_by_weight() {
    let mut w = mixed_list(4000, 40, 3, 1_099_511_627_776.0, 30);
    for p in &mut w.paths {
        p.len = 2000;
    }
    let mut tails = w.paths.clone();
    for p in &mut tails {
        p.first = 2000;
    }
    w.paths.extend(tails);
    w.validate().unwrap();
    let lists = split_work(&w, &[3, 1]);
    assert_eq!(lists.len(), 2);
    assert_eq!(
        lists.iter().map(|l| l.paths.len()).sum::<usize>(),
        w.paths.len()
    );
    for l in &lists {
        l.validate().unwrap();
    }
    let mut remaining = w.paths.clone();
    for path in lists.iter().flat_map(|l| &l.paths) {
        let index = remaining.iter().position(|p| p == path).unwrap();
        remaining.swap_remove(index);
    }
    assert!(remaining.is_empty());
    // No emission in both lists.
    for p in &lists[0].paths {
        assert!(!lists[1].paths.iter().any(|q| q.emission == p.emission));
    }
    let samples = |l: &iqsim_worklist::BlockWorkList| -> u64 {
        l.paths.iter().map(|p| u64::from(p.len)).sum()
    };
    let (a, b) = (samples(&lists[0]), samples(&lists[1]));
    assert!(a > 2 * b && a < 4 * b, "weights 3:1 gave {a}:{b}");
    // Deterministic.
    let again = split_work(&w, &[3, 1]);
    assert_eq!(lists[0].content_hash(), again[0].content_hash());
}

#[test]
fn a_reduction_overflow_is_an_error_not_a_wrap() {
    let big = vec![i64::MAX - 1, 0, 5, 5];
    assert_eq!(
        reduce_exact(2, &[big.clone(), vec![2, 0, 0, 0]]),
        Err(RenderError::Overflow { k: 0 })
    );
    assert_eq!(
        reduce_exact(2, &[big, vec![0, 0, 1, 1]]).unwrap(),
        vec![i64::MAX - 1, 0, 6, 6]
    );
    assert!(matches!(
        reduce_exact(2, &[vec![0; 3]]),
        Err(RenderError::AccumulatorLength { .. })
    ));
}

#[test]
fn malformed_assignments_are_refused() {
    let d = devices();
    let w = work_list(Workload::Dense, 64, 4, 1);
    for bad in [
        Assignment {
            parts: Vec::new(),
            finalizer: Finalizer::Host,
        },
        Assignment {
            parts: vec![part(9, 1)],
            finalizer: Finalizer::Host,
        },
        Assignment {
            parts: vec![part(0, 0)],
            finalizer: Finalizer::Host,
        },
        Assignment {
            parts: vec![part(0, 1)],
            finalizer: Finalizer::Device(5),
        },
    ] {
        assert!(matches!(
            render_assigned(&d, &bad, &w),
            Err(RenderError::Assignment(_))
        ));
    }
}

#[test]
fn empty_partitions_and_empty_blocks_reduce_to_zero() {
    let d = devices();
    let w = work_list(Workload::Dense, 100, 1, 5);
    let a = Assignment {
        parts: vec![part(0, 1), part(1, 1), part(2, 1)],
        finalizer: Finalizer::Host,
    };
    let full = render_assigned(&d, &Assignment::host_finalized(0), &w)
        .unwrap()
        .to_host()
        .unwrap();
    assert_eq!(
        render_assigned(&d, &a, &w).unwrap().to_host().unwrap(),
        full
    );
    let mut none = w.clone();
    none.paths.clear();
    assert_eq!(
        render_assigned(&d, &a, &none).unwrap().to_host().unwrap(),
        vec![0; 200]
    );
}

#[test]
fn placement_uses_current_load_in_input_order() {
    let mut w = work_list(Workload::Dense, 64, 3, 5);
    w.paths[0].len = 1;
    w.paths.swap(1, 2);
    let lists = split_work(&w, &[2, 1]);
    assert_eq!(lists[0].paths, [w.paths[0], w.paths[2]]);
    assert_eq!(lists[1].paths, [w.paths[1]]);
    w.paths.truncate(2);
    w.paths[0].len = 64;
    assert_eq!(split_work(&w, &[2, 1])[1].paths, [w.paths[1]]);
}

#[test]
fn pathless_split_and_component_counts_are_checked_before_allocation() {
    let mut w = work_list(Workload::Dense, 64, 0, 5);
    let a = Assignment {
        parts: vec![part(0, 1), part(1, 1)],
        finalizer: Finalizer::Host,
    };
    for len in [0, u64::MAX] {
        w.len = len;
        assert!(matches!(
            render_assigned(&devices(), &a, &w),
            Err(RenderError::WorkList(_))
        ));
    }
    assert!(reduce_exact(usize::MAX, &[]).is_err());
    assert!(
        iqsim_render::device::finalize_port(
            &[],
            &iqsim_render::device::BlockSums::Host(vec![]),
            usize::MAX,
            iqsim_receiver::OutputFormat::Ci16
        )
        .is_err()
    );
}
