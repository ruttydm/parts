#![forbid(unsafe_code)]

use crate::ast::{PartsProgram, parse_program};
use crate::eval::{
    EvaluatedPart, assemble_evaluated, build_unit_env, combine_solids_and_meshes, eval_part_decl,
    merge_scene_meshes,
};
use crate::{ModelKind, PartDoc, build_scene_for_doc};
use parts_geom::{BRepAssembly, SceneMesh};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::fs;
use std::path::{Path, PathBuf};
use std::time::Instant;

const FNV_OFFSET: u64 = 0xcbf2_9ce4_8422_2325;
const FNV_PRIME: u64 = 0x0000_0100_0000_01b3;

/// Deterministic 64-bit FNV-1a hasher (zero external dependencies, stable across runs/platforms).
#[derive(Debug, Clone)]
pub struct FnvHasher(u64);

impl FnvHasher {
    pub fn new() -> Self {
        Self(FNV_OFFSET)
    }

    pub fn write_bytes(&mut self, bytes: &[u8]) {
        for &b in bytes {
            self.0 ^= u64::from(b);
            self.0 = self.0.wrapping_mul(FNV_PRIME);
        }
    }

    pub fn write_str(&mut self, s: &str) {
        self.write_u64(s.len() as u64);
        self.write_bytes(s.as_bytes());
    }

    pub fn write_u64(&mut self, v: u64) {
        self.write_bytes(&v.to_le_bytes());
    }

    pub fn write_f32(&mut self, v: f32) {
        // Canonicalize -0.0 to +0.0 for deterministic hashing
        let bits = if v == 0.0 { 0u32 } else { v.to_bits() };
        self.write_bytes(&bits.to_le_bytes());
    }

    pub fn finish(&self) -> u64 {
        self.0
    }
}

impl Default for FnvHasher {
    fn default() -> Self {
        Self::new()
    }
}

pub fn fnv1a_str(s: &str) -> u64 {
    let mut h = FnvHasher::new();
    h.write_str(s);
    h.finish()
}

/// Single content-addressed node in the incremental `FeatureGraph` DAG.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FeatureNode {
    pub id: String,
    pub kind: String,
    pub deps: Vec<String>,
    pub content_hash: u64,
}

/// Content-addressed directed acyclic graph for a `.parts` / Partdown 2 document.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct FeatureGraph {
    pub nodes: Vec<FeatureNode>,
    pub root_hash: u64,
}

impl FeatureGraph {
    pub fn node_by_id(&self, id: &str) -> Option<&FeatureNode> {
        self.nodes.iter().find(|n| n.id == id)
    }

    /// Build a deterministic content-hashed `FeatureGraph` for a declarative `PartsProgram`.
    pub fn from_program(
        prog: &PartsProgram,
        overrides: &BTreeMap<String, f32>,
        source_path: Option<&Path>,
    ) -> Self {
        let mut nodes = Vec::new();
        let mut hash_by_ident: BTreeMap<String, (String, u64)> = BTreeMap::new();

        // 1. Parameter nodes
        for p in &prog.params {
            let val = overrides.get(&p.name).copied().unwrap_or(p.value);
            let mut h = FnvHasher::new();
            h.write_str("param");
            h.write_str(&p.name);
            h.write_str(&p.unit);
            h.write_f32(val);
            let digest = h.finish();
            let id = format!("param.{}", p.name);
            hash_by_ident.insert(p.name.clone(), (id.clone(), digest));
            nodes.push(FeatureNode {
                id,
                kind: "param".into(),
                deps: Vec::new(),
                content_hash: digest,
            });
        }

        // 2. Top-level `let` nodes (propagate upstream param hashes)
        for l in &prog.lets {
            let mut deps = Vec::new();
            let mut h = FnvHasher::new();
            h.write_str("let");
            h.write_str(&l.name);
            h.write_str(&l.expr);
            for ident in crate::units::collect_expr_idents(&l.expr) {
                if let Some((dep_id, dep_hash)) = hash_by_ident.get(&ident) {
                    deps.push(dep_id.clone());
                    h.write_str(dep_id);
                    h.write_u64(*dep_hash);
                }
            }
            deps.sort();
            deps.dedup();
            let digest = h.finish();
            let id = format!("let.{}", l.name);
            hash_by_ident.insert(l.name.clone(), (id.clone(), digest));
            nodes.push(FeatureNode {
                id,
                kind: "let".into(),
                deps,
                content_hash: digest,
            });
        }

        // 3. Bought SKU nodes
        for b in &prog.bought {
            let mut h = FnvHasher::new();
            h.write_str("buy");
            h.write_str(&b.name);
            h.write_str(&b.sku);
            h.write_u64(u64::from(b.qty));
            let digest = h.finish();
            let id = format!("buy.{}", b.name);
            hash_by_ident.insert(b.name.clone(), (id.clone(), digest));
            nodes.push(FeatureNode {
                id,
                kind: "buy".into(),
                deps: Vec::new(),
                content_hash: digest,
            });
        }

        // 4. External `use ... = import(...)` nodes
        let mut geom_node_hashes = Vec::new();
        for imp in &prog.imports {
            let resolved = resolve_import_path(&imp.path, source_path);
            let mut h = FnvHasher::new();
            h.write_str("import");
            h.write_str(&imp.name);
            h.write_str(&resolved.to_string_lossy());
            if let Ok(meta) = fs::metadata(&resolved) {
                h.write_u64(meta.len());
                if let Ok(mtime) = meta.modified()
                    && let Ok(dur) = mtime.duration_since(std::time::UNIX_EPOCH)
                {
                    h.write_u64(dur.as_secs());
                    h.write_u64(u64::from(dur.subsec_nanos()));
                }
            }
            let digest = h.finish();
            let id = format!("use.{}", imp.name);
            hash_by_ident.insert(imp.name.clone(), (id.clone(), digest));
            geom_node_hashes.push((id.clone(), digest));
            nodes.push(FeatureNode {
                id,
                kind: "import".into(),
                deps: Vec::new(),
                content_hash: digest,
            });
        }

        // 5. Part nodes — content hash depends ONLY on this part's AST + referenced upstream idents!
        for (idx, part) in prog.parts.iter().enumerate() {
            let idents = part.referenced_idents();
            let mut deps = Vec::new();
            let mut h = FnvHasher::new();
            h.write_str("part");
            h.write_u64(idx as u64);
            h.write_str(&part.name);
            h.write_str(prog.material.as_deref().unwrap_or("PETG"));
            h.write_str(&format!("{part:?}"));
            if let Some(sp) = source_path {
                h.write_str(&sp.to_string_lossy());
            }
            for ident in idents {
                if let Some((dep_id, dep_hash)) = hash_by_ident.get(&ident) {
                    deps.push(dep_id.clone());
                    h.write_str(dep_id);
                    h.write_u64(*dep_hash);
                }
            }
            deps.sort();
            deps.dedup();
            let digest = h.finish();
            let id = format!("part.{}", part.name);
            geom_node_hashes.push((id.clone(), digest));
            nodes.push(FeatureNode {
                id,
                kind: "part".into(),
                deps,
                content_hash: digest,
            });
        }

        // 6. Assembly root node
        let mut root_h = FnvHasher::new();
        root_h.write_str("assembly.root");
        root_h.write_str(prog.title.as_deref().unwrap_or("Declarative Assembly"));
        if let Some(asm) = &prog.assembly {
            let asm_dbg = format!("{asm:?}");
            root_h.write_str(&asm_dbg);
            // Include any param hashes referenced inside assembly placements, mates, or joints
            for (ident, (dep_id, dep_hash)) in &hash_by_ident {
                if asm_dbg.contains(ident) {
                    root_h.write_str(dep_id);
                    root_h.write_u64(*dep_hash);
                }
            }
        }
        if !prog.joints.is_empty() {
            let joints_dbg = format!("{:?}", prog.joints);
            root_h.write_str(&joints_dbg);
            for (ident, (dep_id, dep_hash)) in &hash_by_ident {
                if joints_dbg.contains(ident) {
                    root_h.write_str(dep_id);
                    root_h.write_u64(*dep_hash);
                }
            }
        }
        let mut root_deps = Vec::with_capacity(geom_node_hashes.len());
        for (gid, ghash) in &geom_node_hashes {
            root_deps.push(gid.clone());
            root_h.write_str(gid);
            root_h.write_u64(*ghash);
        }
        let root_hash = root_h.finish();
        nodes.push(FeatureNode {
            id: "assembly.root".into(),
            kind: "assembly".into(),
            deps: root_deps,
            content_hash: root_hash,
        });

        Self { nodes, root_hash }
    }
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct DagStats {
    pub total_nodes: usize,
    pub cache_hits: usize,
    pub cache_misses: usize,
    pub rebuild_ms: f32,
}

#[derive(Debug, Clone)]
struct CachedPartEntry {
    evaluated: EvaluatedPart,
    tessellated: SceneMesh,
}

/// Content-addressed incremental cache for parsed ASTs, per-part B-reps/meshes, and full scenes.
#[derive(Debug, Default)]
pub struct DagCache {
    pub entries: BTreeMap<u64, SceneMesh>,
    parsed_programs: BTreeMap<u64, PartsProgram>,
    part_entries: BTreeMap<u64, CachedPartEntry>,
    import_entries: BTreeMap<u64, SceneMesh>,
    disk_dir: Option<PathBuf>,
}

impl DagCache {
    pub fn new() -> Self {
        Self::default()
    }

    /// Create a cache that also records lightweight node manifests under `dir` (e.g. `.parts/cache`).
    pub fn with_disk_dir(dir: impl Into<PathBuf>) -> Self {
        Self {
            disk_dir: Some(dir.into()),
            ..Self::default()
        }
    }

    pub fn disk_dir(&self) -> Option<&Path> {
        self.disk_dir.as_deref()
    }

    pub fn clear(&mut self) {
        self.entries.clear();
        self.parsed_programs.clear();
        self.part_entries.clear();
        self.import_entries.clear();
    }

    fn write_disk_manifest(&self, node_id: &str, hash: u64, mesh: &SceneMesh) {
        let Some(ref dir) = self.disk_dir else {
            return;
        };
        if fs::create_dir_all(dir).is_err() {
            return;
        }
        let path = dir.join(format!("node_{hash:016x}.toml"));
        let content = format!(
            "hash = \"{hash:016x}\"\nnode_id = \"{}\"\nparts = {}\nfaces = {}\nvertices = {}\nwatertight = {}\n",
            node_id.replace('"', ""),
            mesh.parts.len(),
            mesh.faces.len(),
            mesh.vertices.len(),
            mesh.watertight
        );
        let _ = fs::write(path, content);
    }

    pub fn has_disk_manifest(&self, hash: u64) -> bool {
        self.disk_dir
            .as_ref()
            .is_some_and(|dir| dir.join(format!("node_{hash:016x}.toml")).is_file())
    }
}

/// Build or incrementally update the `SceneMesh` for `doc` using content-hashed `FeatureGraph` caching.
///
/// - Unchanged rebuilds hit the root cache (`cache_hits == total_nodes`, `cache_misses == 0`, `< 1 ms`).
/// - Multi-part declarative assemblies invalidate ONLY parts whose referenced params changed,
///   reusing cached per-part B-reps and tessellations for untouched parts!
pub fn build_scene_incremental(
    doc: &PartDoc,
    overrides: &BTreeMap<String, f32>,
    latch_deg: f32,
    cache: &mut DagCache,
) -> Result<(SceneMesh, DagStats), String> {
    let t0 = Instant::now();

    if doc.model_kind != ModelKind::Declarative {
        let hash = hash_builtin_request(doc, overrides, latch_deg);
        if let Some(cached) = cache.entries.get(&hash) {
            return Ok((
                cached.clone(),
                DagStats {
                    total_nodes: 1,
                    cache_hits: 1,
                    cache_misses: 0,
                    rebuild_ms: t0.elapsed().as_secs_f32() * 1000.0,
                },
            ));
        }
        let mesh = build_scene_for_doc(doc, overrides, latch_deg)?;
        cache.write_disk_manifest("builtin.root", hash, &mesh);
        cache.entries.insert(hash, mesh.clone());
        return Ok((
            mesh,
            DagStats {
                total_nodes: 1,
                cache_hits: 0,
                cache_misses: 1,
                rebuild_ms: t0.elapsed().as_secs_f32() * 1000.0,
            },
        ));
    }

    // Declarative `.parts 1` / Partdown 2 incremental FeatureGraph compilation
    let src_hash = fnv1a_str(&doc.source);
    let prog = if let Some(cached_prog) = cache.parsed_programs.get(&src_hash) {
        cached_prog.clone()
    } else {
        let is_pd = crate::partdown::is_partdown_source(&doc.source, doc.source_path.as_deref());
        let parsed = parse_program(&doc.source, is_pd)?;
        cache.parsed_programs.insert(src_hash, parsed.clone());
        parsed
    };

    let mut merged = doc.current_params();
    for (k, v) in overrides {
        merged.insert(k.clone(), *v);
    }

    let graph = FeatureGraph::from_program(&prog, &merged, doc.source_path.as_deref());
    let eval_node_count = prog.imports.len() + prog.parts.len() + 1; // imports + parts + assembly.root

    // Fast path: full assembly root hit!
    if let Some(cached_root) = cache.entries.get(&graph.root_hash) {
        let mut out_mesh = cached_root.clone();
        if latch_deg.abs() > 1e-4 && !doc.joints.is_empty() {
            crate::apply_declarative_joints(&mut out_mesh, &doc.joints, latch_deg);
        }
        return Ok((
            out_mesh,
            DagStats {
                total_nodes: eval_node_count,
                cache_hits: eval_node_count,
                cache_misses: 0,
                rebuild_ms: t0.elapsed().as_secs_f32() * 1000.0,
            },
        ));
    }

    let env = build_unit_env(&prog, &merged)?;
    let mut cache_hits = 0usize;
    let mut cache_misses = 0usize;

    // 1. Evaluate or fetch cached external imports
    let mut imported_uses: BTreeMap<String, SceneMesh> = BTreeMap::new();
    for imp in &prog.imports {
        let node_id = format!("use.{}", imp.name);
        let node_hash = graph
            .node_by_id(&node_id)
            .map(|n| n.content_hash)
            .unwrap_or(0);
        if let Some(m) = cache.import_entries.get(&node_hash) {
            cache_hits += 1;
            imported_uses.insert(imp.name.clone(), m.clone());
        } else {
            cache_misses += 1;
            let resolved = resolve_import_path(&imp.path, doc.source_path.as_deref());
            let m = parts_geom::load_external_cad(&resolved).map_err(|e| {
                format!(
                    "line {}: failed to import `{}` ({}): {e}",
                    imp.line,
                    imp.path,
                    resolved.display()
                )
            })?;
            cache.write_disk_manifest(&node_id, node_hash, &m);
            cache.import_entries.insert(node_hash, m.clone());
            imported_uses.insert(imp.name.clone(), m);
        }
    }

    // 2. Evaluate or fetch cached per-part B-reps & tessellations!
    let mut evaluated_parts: BTreeMap<String, EvaluatedPart> = BTreeMap::new();
    let mut part_meshes: Vec<SceneMesh> = Vec::with_capacity(prog.parts.len() + imported_uses.len());
    let mut part_order = Vec::with_capacity(prog.parts.len());

    for (idx, part) in prog.parts.iter().enumerate() {
        let node_id = format!("part.{}", part.name);
        let node_hash = graph
            .node_by_id(&node_id)
            .map(|n| n.content_hash)
            .unwrap_or(0);
        part_order.push(part.name.clone());

        if let Some(cached_part) = cache.part_entries.get(&node_hash) {
            cache_hits += 1;
            evaluated_parts.insert(part.name.clone(), cached_part.evaluated.clone());
            part_meshes.push(cached_part.tessellated.clone());
        } else {
            cache_misses += 1;
            let ep = eval_part_decl(&prog, part, &env, doc.source_path.as_deref(), idx)?;
            let mut local_solids = ep.solids.clone();
            local_solids.extend(ep.hardware_solids.clone());
            let tess = if ep.imported_meshes.is_empty() {
                BRepAssembly::to_scene_mesh(&part.name, &local_solids, 0.06)
            } else {
                combine_solids_and_meshes(&part.name, &local_solids, &ep.imported_meshes)
            };
            cache.write_disk_manifest(&node_id, node_hash, &tess);
            cache.part_entries.insert(
                node_hash,
                CachedPartEntry {
                    evaluated: ep.clone(),
                    tessellated: tess.clone(),
                },
            );
            evaluated_parts.insert(part.name.clone(), ep);
            part_meshes.push(tess);
        }
    }

    // 3. Assemble final scene (root node miss)
    cache_misses += 1;
    let title = prog.title.as_deref().unwrap_or(&doc.title);
    let mesh = if prog.assembly.is_some() {
        let mut ref_errors = Vec::new();
        let (all_solids, all_meshes) = assemble_evaluated(
            &prog,
            &env,
            &part_order,
            &evaluated_parts,
            &imported_uses,
            &mut ref_errors,
        )?;
        combine_solids_and_meshes(title, &all_solids, &all_meshes)
    } else {
        for m in imported_uses.values() {
            part_meshes.push(m.clone());
        }
        merge_scene_meshes(title, &part_meshes)
    };

    cache.write_disk_manifest("assembly.root", graph.root_hash, &mesh);
    cache.entries.insert(graph.root_hash, mesh.clone());

    let mut final_mesh = mesh;
    if latch_deg.abs() > 1e-4 && !doc.joints.is_empty() {
        crate::apply_declarative_joints(&mut final_mesh, &doc.joints, latch_deg);
    }

    Ok((
        final_mesh,
        DagStats {
            total_nodes: eval_node_count,
            cache_hits,
            cache_misses,
            rebuild_ms: t0.elapsed().as_secs_f32() * 1000.0,
        },
    ))
}

fn hash_builtin_request(
    doc: &PartDoc,
    overrides: &BTreeMap<String, f32>,
    latch_deg: f32,
) -> u64 {
    let mut h = FnvHasher::new();
    match &doc.model_kind {
        ModelKind::BearingBlock => h.write_str("bearing_block"),
        ModelKind::CableClip => h.write_str("cable_clip"),
        ModelKind::ElectronicsEnclosure => h.write_str("electronics_enclosure"),
        ModelKind::GearedLatch => h.write_str("geared_latch"),
        ModelKind::ServoBracket => h.write_str("servo_bracket"),
        ModelKind::ActuatorPod => h.write_str("actuator_pod"),
        ModelKind::Declarative => h.write_str("declarative"),
        ModelKind::External(p) => {
            h.write_str("external");
            h.write_str(&p.to_string_lossy());
            if let Ok(meta) = fs::metadata(p) {
                h.write_u64(meta.len());
            }
        }
    }
    h.write_f32(latch_deg);
    let mut merged = doc.current_params();
    for (k, v) in overrides {
        merged.insert(k.clone(), *v);
    }
    for (k, v) in &merged {
        h.write_str(k);
        h.write_f32(*v);
    }
    for p in &doc.params {
        h.write_str(&p.name);
        h.write_f32(p.default);
    }
    h.finish()
}

fn resolve_import_path(raw: &str, source_path: Option<&Path>) -> PathBuf {
    let pb = PathBuf::from(raw);
    if pb.is_relative()
        && let Some(dir) = source_path.and_then(Path::parent)
    {
        dir.join(pb)
    } else {
        pb
    }
}
