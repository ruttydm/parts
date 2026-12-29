#![forbid(unsafe_code)]
//! PartsBench-1000. See benchmarks/partsbench-1000/README.md for the sampling protocol.
mod corpus;
mod deep;
mod defects;
mod physics;

use corpus::{CATEGORIES, compile, design};
use parts_lang::rewrite_param_in_source;
use std::{collections::BTreeSet, fmt::Write, time::Instant};

#[test]
fn partsbench_1000_create_and_edit_corpus() {
    let mut sources = BTreeSet::new();
    let mut paths = 0;
    let mut report = String::from(
        "| Category | Count | Compile Pass | Watertight | Edit Survival | Mean ms |\n|---|---:|---:|---:|---:|---:|",
    );
    let start = Instant::now();
    for (domain, name) in CATEGORIES.iter().enumerate() {
        let clock = Instant::now();
        let mut shapes = BTreeSet::new();
        for index in 0..50 {
            let source = design(domain, index);
            let (doc, before) = compile(&source);
            let edit = doc.current_params()["span"] + 1.;
            let after_source = rewrite_param_in_source(&source, "span", edit).unwrap();
            let (edited, after) = compile(&after_source);
            assert_eq!(edited.current_params()["span"], edit);
            for mesh in [&before, &after] {
                corpus::check_mesh(mesh);
            }
            let signature = before
                .parts
                .iter()
                .map(|p| {
                    (
                        p.bounds.size().to_array().map(f32::to_bits),
                        p.volume_mm3.to_bits(),
                    )
                })
                .collect::<Vec<_>>();
            assert!(shapes.insert(signature), "duplicate dimensions {source}");
            assert!(
                before
                    .parts
                    .iter()
                    .any(|p| after.parts.iter().any(|q| p.name == q.name && {
                        let d = q.bounds.size().sub(p.bounds.size());
                        d.x.max(d.y).max(d.z) > 0.01
                    })),
                "no growth: {source}"
            );
            let names = before
                .faces
                .iter()
                .map(|f| f.path.as_str())
                .collect::<BTreeSet<_>>();
            let retained = after
                .faces
                .iter()
                .map(|f| f.path.as_str())
                .collect::<BTreeSet<_>>();
            assert!(!names.is_empty());
            paths += names.len();
            for path in names {
                assert!(
                    !path.is_empty() && retained.contains(path),
                    "lost {path}: {source}"
                );
            }
            assert!(sources.insert(source));
        }
        let n = shapes.len();
        write!(
            report,
            "\n| {name} | {n} | {n} | {n} | {n} | {:.3} |",
            clock.elapsed().as_secs_f64() * 1000. / n as f64
        )
        .unwrap();
    }

    assert_eq!(sources.len(), 1000);
    println!(
        "{report}\nCorpus: {:.3} s, {paths} paths retained",
        start.elapsed().as_secs_f64()
    );
}

#[test]
fn partsbench_1000_stratified_deep_domains() {
    deep::run();
}

#[test]
fn partsbench_1000_adversarial_defect_gate() {
    defects::run();
}
