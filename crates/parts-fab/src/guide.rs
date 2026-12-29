use crate::orient::OrientationRecommendation;
use crate::{BomRow, FabReport};
use parts_geom::{PartInstance, PartKind, SceneMesh, SurfaceKind};
use parts_lang::{BoughtSku, PartDoc};
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, HashSet};
use std::fmt::Write as FmtWrite;

/// One animated, tool-annotated step in a mechanical assembly guide.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct GuideStep {
    pub step_number: usize,
    pub title: String,
    pub instruction: String,
    pub active_parts: Vec<String>,
    pub hardware_sku: Option<String>,
    pub target_face: Option<String>,
    pub tool: String,
    pub slide_offset_mm: [f32; 3],
    pub camera_preset: String,
    pub note: String,
}

/// Complete step-by-step assembly guide with specs, print orientation advice, and BOM.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AssemblyGuide {
    pub model_title: String,
    pub total_mass_g: f32,
    pub est_print_time_min: u32,
    pub est_total_cost_eur: f32,
    pub orientation_summary: String,
    pub steps: Vec<GuideStep>,
    pub bom: Vec<BomRow>,
}

/// Build an ordered step-by-step assembly guide from explicit `build { step "..." }` directives
/// in `doc.source`, or automatically synthesize a clean mechanical assembly sequence from
/// `mesh.parts`, `doc.bought`, and `doc.must_rules`.
pub fn build_assembly_guide(
    doc: &PartDoc,
    mesh: &SceneMesh,
    fab: &FabReport,
    orient: Option<&OrientationRecommendation>,
) -> AssemblyGuide {
    let orientation_summary = orient
        .map(|o| o.summary.clone())
        .unwrap_or_else(|| "Keep Upright (+Z): default build-plate orientation".to_string());

    let fit_targets = extract_fit_face_targets(doc);
    let parsed_steps = parse_explicit_build_steps(&doc.source, mesh, doc);

    let steps = if !parsed_steps.is_empty() {
        parsed_steps
    } else {
        synthesize_mechanical_steps(doc, mesh, fab, &fit_targets, &orientation_summary)
    };

    let bom_mass: f32 = fab.bom.iter().map(|r| r.mass_g).sum();
    let total_mass_g = if bom_mass > 0.01 {
        bom_mass
    } else {
        fab.print_mass_g
    };

    AssemblyGuide {
        model_title: doc.title.clone(),
        total_mass_g,
        est_print_time_min: fab.print_time_min,
        est_total_cost_eur: fab.total_cost_eur,
        orientation_summary,
        steps,
        bom: fab.bom.clone(),
    }
}

fn extract_fit_face_targets(doc: &PartDoc) -> HashMap<String, String> {
    let mut map = HashMap::new();
    for rule in &doc.must_rules {
        let raw = rule.raw.trim();
        let lower = raw.to_ascii_lowercase();
        let Some(pos) = lower.find("fit(") else {
            continue;
        };
        let rest = &raw[pos + 4..];
        let inner = rest.split(')').next().unwrap_or(rest);
        let core = inner.split(',').next().unwrap_or(inner).trim();
        if let Some((item, face)) = core.split_once(" in ") {
            let item_key = item.trim().to_ascii_lowercase();
            let face_val = face.trim().to_string();
            if !item_key.is_empty() && !face_val.is_empty() {
                map.insert(item_key, face_val);
            }
        }
    }
    map
}

fn parse_explicit_build_steps(source: &str, mesh: &SceneMesh, doc: &PartDoc) -> Vec<GuideStep> {
    let mut steps = Vec::new();
    let mut in_build = false;
    let mut brace_depth = 0i32;

    for raw_line in source.lines() {
        let line = raw_line.split('#').next().unwrap_or("").trim();
        if line.is_empty() {
            continue;
        }
        if !in_build && line.starts_with("build") && line.contains('{') {
            in_build = true;
            brace_depth = line.matches('{').count() as i32 - line.matches('}').count() as i32;
            continue;
        }
        if in_build {
            brace_depth += line.matches('{').count() as i32;
            brace_depth -= line.matches('}').count() as i32;
        }
        if let Some(rest) = line.strip_prefix("step ")
            && let Some(step) = parse_single_step_line(rest.trim(), steps.len() + 1, mesh, doc)
        {
            steps.push(step);
        }
        if in_build && brace_depth <= 0 {
            in_build = false;
        }
    }
    steps
}

fn parse_single_step_line(
    rest: &str,
    step_number: usize,
    mesh: &SceneMesh,
    doc: &PartDoc,
) -> Option<GuideStep> {
    let (title, tail) = if let Some(after_open) = rest.strip_prefix('"') {
        let close = after_open.find('"')?;
        (
            after_open[..close].trim().to_string(),
            after_open[close + 1..].trim(),
        )
    } else {
        let title = rest.trim().trim_end_matches(';').to_string();
        (title, "")
    };
    if title.is_empty() {
        return None;
    }

    let extract_kv = |key: &str| -> Option<String> {
        let pat = format!("{key}:");
        let idx = tail.find(&pat)?;
        let val = tail[idx + pat.len()..].trim();
        if let Some(after) = val.strip_prefix('"') {
            let end = after.find('"').unwrap_or(after.len());
            Some(after[..end].to_string())
        } else {
            let end = val.find([',', ';']).unwrap_or(val.len());
            Some(val[..end].trim().to_string())
        }
    };

    let active_parts: Vec<String> = extract_kv("parts")
        .or_else(|| extract_kv("part"))
        .map(|s| {
            s.split(['+', '/', ' '])
                .map(str::trim)
                .filter(|t| !t.is_empty())
                .map(String::from)
                .collect()
        })
        .unwrap_or_else(|| {
            mesh.parts
                .first()
                .map(|p| vec![p.label.clone()])
                .unwrap_or_default()
        });

    let hardware_sku = extract_kv("sku").or_else(|| {
        let tl = title.to_ascii_lowercase();
        doc.bought
            .iter()
            .find(|b| {
                tl.contains(&b.name.to_ascii_lowercase())
                    || tl.contains(&b.sku.to_ascii_lowercase())
            })
            .map(|b| b.sku.clone())
    });

    let target_face = extract_kv("face").or_else(|| extract_kv("on"));
    let tool =
        extract_kv("tool").unwrap_or_else(|| infer_tool_for_step(&title, hardware_sku.as_deref()));
    let camera_preset = extract_kv("camera").unwrap_or_else(|| "Isometric Front-Right".to_string());
    let note = extract_kv("note")
        .unwrap_or_else(|| "Verify seating alignment and clear mating surfaces.".to_string());

    let slide_offset_mm = active_parts
        .iter()
        .find_map(|ap| {
            mesh.parts
                .iter()
                .find(|p| p.name.eq_ignore_ascii_case(ap) || p.label.eq_ignore_ascii_case(ap))
                .filter(|p| p.explode_dir.len() > 1e-3)
                .map(|p| p.explode_dir.to_array())
        })
        .unwrap_or(if step_number == 1 {
            [0.0, 0.0, 0.0]
        } else {
            [0.0, 0.0, 20.0]
        });

    Some(GuideStep {
        step_number,
        title: title.clone(),
        instruction: format!("{title}."),
        active_parts,
        hardware_sku,
        target_face,
        tool,
        slide_offset_mm,
        camera_preset,
        note,
    })
}

fn infer_tool_for_step(title: &str, sku: Option<&str>) -> String {
    let combined = format!(
        "{} {}",
        title.to_ascii_lowercase(),
        sku.unwrap_or("").to_ascii_lowercase()
    );
    if combined.contains("insert") || combined.contains("ruthex") || combined.contains("heat") {
        "Soldering iron (220°C) + insert tip".into()
    } else if combined.contains("bearing") || combined.contains("608") || combined.contains("skf") {
        "Arbor press or smooth-jaw vise".into()
    } else if combined.contains("m3") {
        "2.5 mm hex key".into()
    } else if combined.contains("m4") {
        "3.0 mm hex key".into()
    } else if combined.contains("m5") {
        "4.0 mm hex key".into()
    } else if combined.contains("pin") || combined.contains("hinge") {
        "Thumb press / small mallet".into()
    } else {
        "Hand assembly".into()
    }
}

fn synthesize_mechanical_steps(
    doc: &PartDoc,
    mesh: &SceneMesh,
    fab: &FabReport,
    fit_targets: &HashMap<String, String>,
    orientation_summary: &str,
) -> Vec<GuideStep> {
    let mut steps: Vec<GuideStep> = Vec::new();
    let mut next_num = 1usize;

    let printed_parts: Vec<&PartInstance> = mesh
        .parts
        .iter()
        .filter(|p| matches!(p.kind, PartKind::Printed))
        .collect();

    // Base printed part(s): stationary (`explode_dir ~ 0`) or first printed part
    let mut base_parts: Vec<&PartInstance> = printed_parts
        .iter()
        .copied()
        .filter(|p| p.explode_dir.len() < 1e-3)
        .collect();
    if base_parts.is_empty() && !printed_parts.is_empty() {
        base_parts.push(printed_parts[0]);
    }
    let base_ids: HashSet<u32> = base_parts.iter().map(|p| p.part_id).collect();
    let moving_printed: Vec<&PartInstance> = printed_parts
        .iter()
        .copied()
        .filter(|p| !base_ids.contains(&p.part_id))
        .collect();

    // 1. Base printed structure preparation step
    if !base_parts.is_empty() {
        let names: Vec<String> = base_parts.iter().map(|p| p.label.clone()).collect();
        let primary = base_parts[0];
        let base_face = mesh
            .faces
            .iter()
            .find(|f| f.part_id == primary.part_id && !f.is_bought)
            .map(|f| f.path.clone());
        steps.push(GuideStep {
            step_number: next_num,
            title: format!("Prepare printed base — {}", names.join(" & ")),
            instruction: format!(
                "Print {} in {} at {:.2} mm layer height ({:.1} g total printed mass). Remove brim/supports and deburr critical bores and mating planes.",
                names.join(", "),
                doc.material,
                fab.layer_height_mm,
                fab.print_mass_g
            ),
            active_parts: names,
            hardware_sku: None,
            target_face: base_face,
            tool: "Flush cutters & deburring tool".into(),
            slide_offset_mm: [0.0, 0.0, 0.0],
            camera_preset: "Isometric Front-Right".into(),
            note: orientation_summary.to_string(),
        });
        next_num += 1;
    }

    // Partition bought SKUs by mechanical installation stage
    let mut inserts: Vec<&BoughtSku> = Vec::new();
    let mut bearings_and_pins: Vec<&BoughtSku> = Vec::new();
    let mut fasteners: Vec<&BoughtSku> = Vec::new();

    for sku in &doc.bought {
        let lower = format!(
            "{} {} {}",
            sku.name.to_ascii_lowercase(),
            sku.sku.to_ascii_lowercase(),
            sku.label.to_ascii_lowercase()
        );
        if lower.contains("insert") || lower.contains("ruthex") || lower.contains("rx-") {
            inserts.push(sku);
        } else if lower.contains("bearing")
            || lower.contains("608")
            || lower.contains("skf")
            || lower.contains("pin")
            || lower.contains("bushing")
        {
            bearings_and_pins.push(sku);
        } else {
            fasteners.push(sku);
        }
    }

    let find_bought_offset = |sku: &BoughtSku, default_off: [f32; 3]| -> [f32; 3] {
        mesh.parts
            .iter()
            .find(|p| matches!(&p.kind, PartKind::Bought { sku: s } if s == &sku.sku))
            .filter(|p| p.explode_dir.len() > 1e-3)
            .map(|p| p.explode_dir.to_array())
            .unwrap_or(default_off)
    };

    let find_target_face = |sku: &BoughtSku, keyword: &str| -> Option<String> {
        if let Some(f) = fit_targets.get(&sku.name.to_ascii_lowercase()) {
            return Some(f.clone());
        }
        mesh.faces
            .iter()
            .find(|f| !f.is_bought && f.path.to_ascii_lowercase().contains(keyword))
            .or_else(|| {
                mesh.faces
                    .iter()
                    .find(|f| !f.is_bought && matches!(f.kind, SurfaceKind::Cylinder { .. }))
            })
            .map(|f| f.path.clone())
    };

    // 2. Heat-set inserts
    for sku in inserts {
        let face = find_target_face(sku, "boss").or_else(|| find_target_face(sku, "insert"));
        let face_desc = face.as_deref().unwrap_or("mounting bosses");
        steps.push(GuideStep {
            step_number: next_num,
            title: format!("Install heat-set inserts ({}× {})", sku.qty, sku.label),
            instruction: format!(
                "Set soldering iron to 220°C and press {}× {} ({}) straight into {} until flush with the top rim. Hold steady for 5 seconds and allow plastic to solidify.",
                sku.qty, sku.label, sku.sku, face_desc
            ),
            active_parts: vec![sku.label.clone()],
            hardware_sku: Some(sku.sku.clone()),
            target_face: face,
            tool: "Soldering iron (220°C) + heat-set tip".into(),
            slide_offset_mm: find_bought_offset(sku, [0.0, 0.0, 18.0]),
            camera_preset: "Top-Down Detail".into(),
            note: "Avoid excess downward force; let thermal melt seat the brass knurling cleanly."
                .into(),
        });
        next_num += 1;
    }

    // 3. Bearings, bushings, and hinge pins
    for sku in bearings_and_pins {
        let is_bearing = sku.sku.to_ascii_lowercase().contains("608")
            || sku.label.to_ascii_lowercase().contains("bearing");
        let face = find_target_face(sku, if is_bearing { "seat" } else { "hinge" })
            .or_else(|| find_target_face(sku, "bore"));
        let face_desc = face.as_deref().unwrap_or("mating cylindrical bore");
        let tool = infer_tool_for_step(&sku.label, Some(&sku.sku));
        let action = if is_bearing {
            format!(
                "Align {}× {} ({}) coaxially with {} and press evenly on the outer race until fully seated against the back shoulder.",
                sku.qty, sku.label, sku.sku, face_desc
            )
        } else {
            format!(
                "Slide {}× {} ({}) through {} until centered and check smooth pivot articulation.",
                sku.qty, sku.label, sku.sku, face_desc
            )
        };
        steps.push(GuideStep {
            step_number: next_num,
            title: format!(
                "{} {} ({}×)",
                if is_bearing { "Seat" } else { "Insert" },
                sku.label,
                sku.qty
            ),
            instruction: action,
            active_parts: vec![sku.label.clone()],
            hardware_sku: Some(sku.sku.clone()),
            target_face: face,
            tool,
            slide_offset_mm: find_bought_offset(
                sku,
                if is_bearing {
                    [0.0, -24.0, 0.0]
                } else {
                    [0.0, 22.0, 0.0]
                },
            ),
            camera_preset: "Front Elevation".into(),
            note: if is_bearing {
                "Never press on the inner bearing race; verify free spin after seating."
            } else {
                "Confirm free pivot clearance across the full working swing arc."
            }
            .into(),
        });
        next_num += 1;
    }

    // 4. Secondary / moving printed parts (lid, latch, arm, cover)
    for part in moving_printed {
        let target_face = mesh
            .faces
            .iter()
            .find(|f| {
                !f.is_bought
                    && base_ids.contains(&f.part_id)
                    && (f.path.contains("rim")
                        || f.path.contains("lip")
                        || f.path.contains("hinge")
                        || f.path.contains("top"))
            })
            .map(|f| f.path.clone());
        let slide = if part.explode_dir.len() > 1e-3 {
            part.explode_dir.to_array()
        } else {
            [0.0, 0.0, 26.0]
        };
        let face_desc = target_face.as_deref().unwrap_or("base mating seat");
        steps.push(GuideStep {
            step_number: next_num,
            title: format!("Align & fit {}", part.label),
            instruction: format!(
                "Lower {} into place onto {} so all mounting holes and alignment bosses register cleanly without binding.",
                part.label, face_desc
            ),
            active_parts: vec![part.label.clone()],
            hardware_sku: None,
            target_face,
            tool: "Hand assembly".into(),
            slide_offset_mm: slide,
            camera_preset: "Exploded Isometric".into(),
            note: format!("Printed {} component ({:.1} g).", part.material, part.mass_g),
        });
        next_num += 1;
    }

    // 5. Locking fasteners & screws
    for sku in fasteners {
        let face = find_target_face(sku, "mount")
            .or_else(|| find_target_face(sku, "bolt"))
            .or_else(|| find_target_face(sku, "boss"));
        let face_desc = face.as_deref().unwrap_or("mounting bores");
        let tool = infer_tool_for_step(&sku.label, Some(&sku.sku));
        steps.push(GuideStep {
            step_number: next_num,
            title: format!("Fasten {}× {}", sku.qty, sku.label),
            instruction: format!(
                "Thread {}× {} ({}) through {} and tighten evenly in a cross pattern until snug (~0.6–0.9 N·m).",
                sku.qty, sku.label, sku.sku, face_desc
            ),
            active_parts: vec![sku.label.clone()],
            hardware_sku: Some(sku.sku.clone()),
            target_face: face,
            tool,
            slide_offset_mm: find_bought_offset(sku, [0.0, 0.0, 22.0]),
            camera_preset: "Three-Quarter Rear".into(),
            note: "Do not over-torque into polymer threads or brass inserts.".into(),
        });
        next_num += 1;
    }

    // 6. Final quality & proof inspection step
    steps.push(GuideStep {
        step_number: next_num,
        title: "Final mechanical check & functional test".into(),
        instruction: format!(
            "Inspect completed {} assembly: verify all fasteners are seated flush, moving joints clear smoothly, and total assembly matches target envelope ({:.0} × {:.0} × {:.0} mm).",
            doc.title,
            mesh.bounds.size().x,
            mesh.bounds.size().y,
            mesh.bounds.size().z
        ),
        active_parts: mesh.parts.iter().map(|p| p.label.clone()).collect(),
        hardware_sku: None,
        target_face: None,
        tool: "Digital calipers".into(),
        slide_offset_mm: [0.0, 0.0, 0.0],
        camera_preset: "Hero Isometric".into(),
        note: format!(
            "Estimated cost EUR {:.2} | Print time ~{} min | Mass {:.1} g.",
            fab.total_cost_eur, fab.print_time_min, fab.print_mass_g
        ),
    });

    steps
}

/// Export the assembly guide as standalone GitHub-Flavored Markdown.
pub fn export_guide_markdown(guide: &AssemblyGuide) -> String {
    let mut out = String::with_capacity(2048);
    let _ = writeln!(out, "# Assembly Guide — {}\n", guide.model_title);
    let _ = writeln!(out, "| Specification | Value |");
    let _ = writeln!(out, "|---|---|");
    let _ = writeln!(out, "| Total Mass | {:.1} g |", guide.total_mass_g);
    let _ = writeln!(
        out,
        "| Est. Print Time | {} min |",
        guide.est_print_time_min
    );
    let _ = writeln!(
        out,
        "| Est. Total Cost | €{:.2} |",
        guide.est_total_cost_eur
    );
    let _ = writeln!(
        out,
        "| Recommended Orientation | {} |\n",
        guide.orientation_summary.replace('|', "\\|")
    );

    out.push_str("## Bill of Materials\n\n");
    out.push_str("| Part | Kind | Spec | Qty | Mass (g) | Est. Cost (€) |\n");
    out.push_str("|---|---|---|---:|---:|---:|\n");
    for row in &guide.bom {
        let _ = writeln!(
            out,
            "| {} | {} | {} | {} | {:.1} | {:.2} |",
            row.part_name.replace('|', "\\|"),
            row.kind,
            row.spec.replace('|', "\\|"),
            row.qty,
            row.mass_g,
            row.est_cost_eur
        );
    }
    let total_qty: u32 = guide.bom.iter().map(|r| r.qty).sum();
    let _ = writeln!(
        out,
        "| **Total** | | | **{}** | **{:.1}** | **{:.2}** |\n",
        total_qty, guide.total_mass_g, guide.est_total_cost_eur
    );

    out.push_str("## Step-by-Step Assembly Instructions\n\n");
    for step in &guide.steps {
        let _ = writeln!(out, "### Step {}: {}\n", step.step_number, step.title);
        let _ = writeln!(out, "- **Tool:** {}", step.tool);
        if !step.active_parts.is_empty() {
            let _ = writeln!(out, "- **Parts:** {}", step.active_parts.join(", "));
        }
        if let Some(sku) = &step.hardware_sku {
            let _ = writeln!(out, "- **Hardware SKU:** `{sku}`");
        }
        if let Some(face) = &step.target_face {
            let _ = writeln!(out, "- **Target Face:** `{face}`");
        }
        let _ = writeln!(out, "- **Camera Preset:** {}", step.camera_preset);
        let _ = writeln!(
            out,
            "- **Slide-In Offset:** `[{:.1}, {:.1}, {:.1}] mm`\n",
            step.slide_offset_mm[0], step.slide_offset_mm[1], step.slide_offset_mm[2]
        );
        let _ = writeln!(out, "{}\n", step.instruction);
        if !step.note.is_empty() {
            let _ = writeln!(out, "> **Note:** {}\n", step.note);
        }
    }

    out
}

// ============================================================================
// Pure-Rust Multi-Page A4 Vector PDF 1.4 Writer (Zero External Dependencies)
// ============================================================================

const A4_W: f32 = 595.0;
const A4_H: f32 = 842.0;
const MARGIN: f32 = 40.0;

/// Export a self-contained multi-page `%PDF-1.4` A4 (`595 × 842 pt`) vector technical sheet:
/// - **Page 1:** Title block, specs, orientation recommendation, crisp 2D orthographic vector
///   blueprint drawings (Top XY & Front XZ projected directly from `mesh.edges`), and full BOM table.
/// - **Page 2+:** Numbered Step-by-Step Assembly Guide cards with tool badges, target face paths,
///   hardware SKU callouts, slide-in animation vectors, and notes.
pub fn export_guide_pdf(guide: &AssemblyGuide, mesh: &SceneMesh) -> Vec<u8> {
    let mut page_streams: Vec<String> = Vec::new();

    // First lay out step pages so we know the exact total page count for "Page K of N" headers
    let step_pages = layout_step_pages(guide);
    let total_pages = 1 + step_pages.len().max(1);

    // Page 1: Title + Specs + Orthographic Vector Blueprints + BOM
    page_streams.push(render_page1_overview(guide, mesh, total_pages));

    // Page 2+: Step-by-Step Assembly Guide cards
    if step_pages.is_empty() {
        page_streams.push(render_step_page(guide, &[], 2, total_pages));
    } else {
        for (idx, chunk) in step_pages.iter().enumerate() {
            page_streams.push(render_step_page(guide, chunk, idx + 2, total_pages));
        }
    }

    assemble_pdf_1_4(&page_streams)
}

fn sanitize_pdf_ascii(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for ch in s.chars() {
        match ch {
            '€' => out.push_str("EUR "),
            '°' => out.push_str(" deg"),
            '×' => out.push('x'),
            'Ø' | 'ø' => out.push_str("Dia "),
            '²' => out.push_str("^2"),
            '³' => out.push_str("^3"),
            '—' | '–' => out.push('-'),
            '·' => out.push('-'),
            'µ' => out.push('u'),
            '→' => out.push_str("->"),
            '“' | '”' => out.push('"'),
            '‘' | '’' => out.push('\''),
            '\n' | '\r' | '\t' => out.push(' '),
            c if c.is_ascii() && (0x20..=0x7E).contains(&(c as u8)) => out.push(c),
            _ => out.push(' '),
        }
    }
    out
}

fn pdf_escape(s: &str) -> String {
    let clean = sanitize_pdf_ascii(s);
    let mut out = String::with_capacity(clean.len() + 8);
    for ch in clean.chars() {
        match ch {
            '\\' => out.push_str("\\\\"),
            '(' => out.push_str("\\("),
            ')' => out.push_str("\\)"),
            c => out.push(c),
        }
    }
    out
}

fn truncate_ascii(s: &str, max_chars: usize) -> String {
    let clean = sanitize_pdf_ascii(s);
    if clean.len() <= max_chars {
        clean
    } else if max_chars > 3 {
        format!("{}...", &clean[..max_chars - 3])
    } else {
        clean[..max_chars].to_string()
    }
}

fn wrap_text(s: &str, max_chars: usize) -> Vec<String> {
    let clean = sanitize_pdf_ascii(s);
    let mut lines = Vec::new();
    let mut cur = String::new();
    for word in clean.split_whitespace() {
        if cur.is_empty() {
            cur.push_str(word);
        } else if cur.len() + 1 + word.len() <= max_chars {
            cur.push(' ');
            cur.push_str(word);
        } else {
            lines.push(std::mem::take(&mut cur));
            cur.push_str(word);
        }
    }
    if !cur.is_empty() {
        lines.push(cur);
    }
    if lines.is_empty() {
        lines.push(String::new());
    }
    lines
}

fn pdf_text(buf: &mut String, font: &str, size: f32, x: f32, y: f32, text: &str) {
    let _ = writeln!(
        buf,
        "BT /{font} {size:.1} Tf {x:.2} {y:.2} Td ({}) Tj ET",
        pdf_escape(text)
    );
}

fn pdf_rect_fill(buf: &mut String, x: f32, y: f32, w: f32, h: f32, rgb: [f32; 3]) {
    let _ = writeln!(
        buf,
        "{:.3} {:.3} {:.3} rg {x:.2} {y:.2} {w:.2} {h:.2} re f",
        rgb[0], rgb[1], rgb[2]
    );
}

fn pdf_rect_stroke(buf: &mut String, x: f32, y: f32, w: f32, h: f32, lw: f32, rgb: [f32; 3]) {
    let _ = writeln!(
        buf,
        "{lw:.2} w {:.3} {:.3} {:.3} RG {x:.2} {y:.2} {w:.2} {h:.2} re S",
        rgb[0], rgb[1], rgb[2]
    );
}

fn pdf_line(buf: &mut String, x0: f32, y0: f32, x1: f32, y1: f32, lw: f32, rgb: [f32; 3]) {
    let _ = writeln!(
        buf,
        "{lw:.2} w {:.3} {:.3} {:.3} RG {x0:.2} {y0:.2} m {x1:.2} {y1:.2} l S",
        rgb[0], rgb[1], rgb[2]
    );
}

fn render_page1_overview(guide: &AssemblyGuide, mesh: &SceneMesh, total_pages: usize) -> String {
    let mut s = String::with_capacity(8192);
    let content_w = A4_W - 2.0 * MARGIN;

    // 1. Navy Title Block Header
    pdf_rect_fill(&mut s, MARGIN, 756.0, content_w, 48.0, [0.10, 0.16, 0.25]);
    s.push_str("1 1 1 rg\n");
    pdf_text(&mut s, "F2", 16.0, MARGIN + 14.0, 782.0, &guide.model_title);
    s.push_str("0.78 0.85 0.94 rg\n");
    pdf_text(
        &mut s,
        "F1",
        9.0,
        MARGIN + 14.0,
        765.0,
        "PARTS ENGINEERING BLUEPRINT, BILL OF MATERIALS & ASSEMBLY GUIDE",
    );
    pdf_text(
        &mut s,
        "F3",
        8.5,
        A4_W - MARGIN - 68.0,
        782.0,
        &format!("Page 1 / {total_pages}"),
    );

    // 2. Model Specs Bar
    let specs_y = 706.0;
    pdf_rect_fill(&mut s, MARGIN, specs_y, content_w, 42.0, [0.95, 0.96, 0.98]);
    pdf_rect_stroke(
        &mut s,
        MARGIN,
        specs_y,
        content_w,
        42.0,
        0.6,
        [0.78, 0.82, 0.88],
    );
    let cols = [
        ("TOTAL MASS", format!("{:.1} g", guide.total_mass_g)),
        (
            "EST. PRINT TIME",
            format!("{} min", guide.est_print_time_min),
        ),
        (
            "EST. TOTAL COST",
            format!("EUR {:.2}", guide.est_total_cost_eur),
        ),
        ("ASSEMBLY STEPS", format!("{} steps", guide.steps.len())),
    ];
    let col_w = content_w / 4.0;
    for (i, (k, v)) in cols.iter().enumerate() {
        let cx = MARGIN + i as f32 * col_w;
        if i > 0 {
            pdf_line(
                &mut s,
                cx,
                specs_y + 5.0,
                cx,
                specs_y + 37.0,
                0.5,
                [0.80, 0.84, 0.89],
            );
        }
        s.push_str("0.38 0.44 0.52 rg\n");
        pdf_text(&mut s, "F2", 7.5, cx + 10.0, specs_y + 28.0, k);
        s.push_str("0.10 0.14 0.20 rg\n");
        pdf_text(&mut s, "F2", 11.5, cx + 10.0, specs_y + 11.0, v);
    }

    // Orientation Recommendation Ribbon
    let ori_y = 678.0;
    pdf_rect_fill(&mut s, MARGIN, ori_y, content_w, 22.0, [0.91, 0.95, 0.99]);
    pdf_rect_stroke(
        &mut s,
        MARGIN,
        ori_y,
        content_w,
        22.0,
        0.5,
        [0.65, 0.78, 0.92],
    );
    s.push_str("0.12 0.26 0.46 rg\n");
    pdf_text(&mut s, "F2", 8.0, MARGIN + 8.0, ori_y + 7.5, "ORIENTATION:");
    s.push_str("0.14 0.18 0.24 rg\n");
    pdf_text(
        &mut s,
        "F1",
        8.0,
        MARGIN + 76.0,
        ori_y + 7.5,
        &truncate_ascii(&guide.orientation_summary, 86),
    );

    // 3. Vector 2D Orthographic Blueprint Views (Top XY & Front XZ from `mesh.edges`)
    let vp_y = 448.0;
    let vp_h = 216.0;
    let vp_gap = 15.0;
    let vp_w = (content_w - vp_gap) * 0.5;
    let sz = mesh.bounds.size();

    draw_orthographic_viewport(
        &mut s,
        mesh,
        MARGIN,
        vp_y,
        vp_w,
        vp_h,
        OrthoView::TopXY,
        &format!("TOP VIEW (XY) - {:.1} x {:.1} mm", sz.x, sz.y),
    );
    draw_orthographic_viewport(
        &mut s,
        mesh,
        MARGIN + vp_w + vp_gap,
        vp_y,
        vp_w,
        vp_h,
        OrthoView::FrontXZ,
        &format!("FRONT VIEW (XZ) - {:.1} x {:.1} mm", sz.x, sz.z),
    );

    // 4. Formatted Bill of Materials Table
    let bom_top = 428.0;
    s.push_str("0.10 0.16 0.25 rg\n");
    pdf_text(&mut s, "F2", 11.0, MARGIN, bom_top, "BILL OF MATERIALS");
    pdf_line(
        &mut s,
        MARGIN,
        bom_top - 5.0,
        A4_W - MARGIN,
        bom_top - 5.0,
        1.0,
        [0.10, 0.16, 0.25],
    );

    let hdr_y = bom_top - 25.0;
    let row_h = 18.0;
    pdf_rect_fill(&mut s, MARGIN, hdr_y, content_w, row_h, [0.16, 0.23, 0.34]);
    s.push_str("1 1 1 rg\n");
    let col_x = [
        MARGIN + 6.0,   // Part
        MARGIN + 185.0, // Kind
        MARGIN + 245.0, // Spec
        MARGIN + 382.0, // Qty
        MARGIN + 416.0, // Mass
        MARGIN + 465.0, // Cost
    ];
    pdf_text(&mut s, "F2", 8.0, col_x[0], hdr_y + 5.5, "PART");
    pdf_text(&mut s, "F2", 8.0, col_x[1], hdr_y + 5.5, "KIND");
    pdf_text(&mut s, "F2", 8.0, col_x[2], hdr_y + 5.5, "SPEC / SKU");
    pdf_text(&mut s, "F2", 8.0, col_x[3], hdr_y + 5.5, "QTY");
    pdf_text(&mut s, "F2", 8.0, col_x[4], hdr_y + 5.5, "MASS (g)");
    pdf_text(&mut s, "F2", 8.0, col_x[5], hdr_y + 5.5, "COST");

    let mut cur_y = hdr_y - row_h;
    let max_bom_rows = ((cur_y - 68.0) / row_h).floor().max(1.0) as usize;
    for (idx, row) in guide.bom.iter().take(max_bom_rows).enumerate() {
        if idx % 2 == 1 {
            pdf_rect_fill(&mut s, MARGIN, cur_y, content_w, row_h, [0.96, 0.97, 0.98]);
        }
        pdf_line(
            &mut s,
            MARGIN,
            cur_y,
            A4_W - MARGIN,
            cur_y,
            0.35,
            [0.85, 0.88, 0.92],
        );
        s.push_str("0.12 0.15 0.20 rg\n");
        pdf_text(
            &mut s,
            "F1",
            8.0,
            col_x[0],
            cur_y + 5.5,
            &truncate_ascii(&row.part_name, 34),
        );
        pdf_text(
            &mut s,
            "F1",
            8.0,
            col_x[1],
            cur_y + 5.5,
            &truncate_ascii(&row.kind, 10),
        );
        pdf_text(
            &mut s,
            "F3",
            7.5,
            col_x[2],
            cur_y + 5.5,
            &truncate_ascii(&row.spec, 24),
        );
        pdf_text(
            &mut s,
            "F1",
            8.0,
            col_x[3],
            cur_y + 5.5,
            &format!("{}", row.qty),
        );
        pdf_text(
            &mut s,
            "F1",
            8.0,
            col_x[4],
            cur_y + 5.5,
            &format!("{:.1}", row.mass_g),
        );
        pdf_text(
            &mut s,
            "F1",
            8.0,
            col_x[5],
            cur_y + 5.5,
            &format!("EUR {:.2}", row.est_cost_eur),
        );
        cur_y -= row_h;
    }

    // BOM Totals footer
    let total_qty: u32 = guide.bom.iter().map(|r| r.qty).sum();
    pdf_rect_fill(
        &mut s,
        MARGIN,
        cur_y,
        content_w,
        row_h + 2.0,
        [0.91, 0.93, 0.96],
    );
    pdf_rect_stroke(
        &mut s,
        MARGIN,
        cur_y,
        content_w,
        row_h + 2.0,
        0.6,
        [0.65, 0.72, 0.82],
    );
    s.push_str("0.10 0.16 0.25 rg\n");
    pdf_text(&mut s, "F2", 8.5, col_x[0], cur_y + 6.0, "TOTAL");
    pdf_text(
        &mut s,
        "F2",
        8.5,
        col_x[3],
        cur_y + 6.0,
        &format!("{total_qty}"),
    );
    pdf_text(
        &mut s,
        "F2",
        8.5,
        col_x[4],
        cur_y + 6.0,
        &format!("{:.1}", guide.total_mass_g),
    );
    pdf_text(
        &mut s,
        "F2",
        8.5,
        col_x[5],
        cur_y + 6.0,
        &format!("EUR {:.2}", guide.est_total_cost_eur),
    );

    // Footer
    s.push_str("0.45 0.50 0.58 rg\n");
    pdf_text(
        &mut s,
        "F1",
        7.5,
        MARGIN,
        24.0,
        "Generated offline by parts-fab pure-Rust vector PDF exporter (A4 595x842 pt).",
    );

    s
}

#[derive(Clone, Copy)]
enum OrthoView {
    TopXY,
    FrontXZ,
}

#[allow(clippy::too_many_arguments)]
fn draw_orthographic_viewport(
    buf: &mut String,
    mesh: &SceneMesh,
    x: f32,
    y: f32,
    w: f32,
    h: f32,
    view: OrthoView,
    title: &str,
) {
    // Blueprint frame + header
    pdf_rect_fill(buf, x, y, w, h, [0.985, 0.99, 0.998]);
    pdf_rect_stroke(buf, x, y, w, h, 0.75, [0.65, 0.74, 0.86]);
    pdf_rect_fill(buf, x, y + h - 18.0, w, 18.0, [0.90, 0.93, 0.97]);
    buf.push_str("0.12 0.22 0.36 rg\n");
    pdf_text(buf, "F2", 8.0, x + 8.0, y + h - 12.5, title);

    let proj = |p: [f32; 3]| -> [f32; 2] {
        match view {
            OrthoView::TopXY => [p[0], p[1]],
            OrthoView::FrontXZ => [p[0], p[2]],
        }
    };

    // Collect 2D projected segments from `mesh.edges` (falling back to triangle edges if empty)
    let mut segs_2d: Vec<([f32; 2], [f32; 2])> = Vec::new();
    let mut min_u = f32::INFINITY;
    let mut min_v = f32::INFINITY;
    let mut max_u = f32::NEG_INFINITY;
    let mut max_v = f32::NEG_INFINITY;

    let mut push_seg = |a3: [f32; 3], b3: [f32; 3]| {
        let a = proj(a3);
        let b = proj(b3);
        if (b[0] - a[0]).hypot(b[1] - a[1]) < 1e-4 {
            return;
        }
        min_u = min_u.min(a[0]).min(b[0]);
        min_v = min_v.min(a[1]).min(b[1]);
        max_u = max_u.max(a[0]).max(b[0]);
        max_v = max_v.max(a[1]).max(b[1]);
        segs_2d.push((a, b));
    };

    if !mesh.edges.is_empty() {
        for e in &mesh.edges {
            push_seg(e.a, e.b);
        }
    } else {
        for tri in mesh.indices.as_chunks::<3>().0 {
            let p0 = mesh.vertices[tri[0] as usize].pos;
            let p1 = mesh.vertices[tri[1] as usize].pos;
            let p2 = mesh.vertices[tri[2] as usize].pos;
            push_seg(p0, p1);
            push_seg(p1, p2);
            push_seg(p2, p0);
        }
    }

    if segs_2d.is_empty() || !min_u.is_finite() {
        buf.push_str("0.50 0.55 0.62 rg\n");
        pdf_text(
            buf,
            "F1",
            8.0,
            x + 20.0,
            y + h * 0.5,
            "(No vector edges in mesh)",
        );
        return;
    }

    let pad = 16.0_f32;
    let draw_w = (w - 2.0 * pad).max(10.0);
    let draw_h = (h - 18.0 - 2.0 * pad).max(10.0);
    let span_u = (max_u - min_u).max(0.1);
    let span_v = (max_v - min_v).max(0.1);
    let scale = (draw_w / span_u).min(draw_h / span_v);
    let off_x = x + pad + (draw_w - span_u * scale) * 0.5;
    let off_y = y + pad + (draw_h - span_v * scale) * 0.5;

    // Subtle center crosshair
    let cx = off_x + span_u * scale * 0.5;
    let cy = off_y + span_v * scale * 0.5;
    pdf_line(buf, x + 6.0, cy, x + w - 6.0, cy, 0.25, [0.85, 0.89, 0.94]);
    pdf_line(buf, cx, y + 6.0, cx, y + h - 22.0, 0.25, [0.85, 0.89, 0.94]);

    // Deduplicate overlapping projected edges so PDF stream stays compact & razor sharp
    let mut seen: HashSet<(i32, i32, i32, i32)> = HashSet::new();
    buf.push_str("0.55 w 0.11 0.21 0.36 RG\n");
    let mut drawn = 0usize;
    for (a, b) in segs_2d {
        let ax = off_x + (a[0] - min_u) * scale;
        let ay = off_y + (a[1] - min_v) * scale;
        let bx = off_x + (b[0] - min_u) * scale;
        let by = off_y + (b[1] - min_v) * scale;
        let q = |v: f32| (v * 4.0).round() as i32;
        let mut k = (q(ax), q(ay), q(bx), q(by));
        if (k.0, k.1) > (k.2, k.3) {
            k = (k.2, k.3, k.0, k.1);
        }
        if k.0 == k.2 && k.1 == k.3 {
            continue;
        }
        if !seen.insert(k) {
            continue;
        }
        let _ = writeln!(buf, "{ax:.2} {ay:.2} m {bx:.2} {by:.2} l S");
        drawn += 1;
        if drawn >= 2400 {
            break;
        }
    }
}

fn estimate_card_height(step: &GuideStep) -> f32 {
    let instr_lines = wrap_text(&step.instruction, 84).len().max(1);
    let note_lines = if step.note.is_empty() {
        0
    } else {
        wrap_text(&step.note, 86).len()
    };
    let meta_rows = 1 + usize::from(step.hardware_sku.is_some() || step.target_face.is_some());
    52.0 + (meta_rows as f32 * 13.0) + (instr_lines as f32 * 12.0) + (note_lines as f32 * 11.0)
}

fn layout_step_pages(guide: &AssemblyGuide) -> Vec<Vec<GuideStep>> {
    let mut pages: Vec<Vec<GuideStep>> = Vec::new();
    let mut cur_page: Vec<GuideStep> = Vec::new();
    let usable_h = 708.0_f32; // y = 758 down to y = 50
    let mut used_h = 0.0_f32;
    let gap = 12.0_f32;

    for step in &guide.steps {
        let h = estimate_card_height(step);
        if !cur_page.is_empty() && used_h + h > usable_h {
            pages.push(std::mem::take(&mut cur_page));
            used_h = 0.0;
        }
        cur_page.push(step.clone());
        used_h += h + gap;
    }
    if !cur_page.is_empty() {
        pages.push(cur_page);
    }
    pages
}

fn render_step_page(
    guide: &AssemblyGuide,
    steps: &[GuideStep],
    page_num: usize,
    total_pages: usize,
) -> String {
    let mut s = String::with_capacity(4096);
    let content_w = A4_W - 2.0 * MARGIN;

    // Header strip
    pdf_rect_fill(&mut s, MARGIN, 774.0, content_w, 30.0, [0.10, 0.16, 0.25]);
    s.push_str("1 1 1 rg\n");
    pdf_text(
        &mut s,
        "F2",
        11.5,
        MARGIN + 12.0,
        785.0,
        &format!("{} - STEP-BY-STEP ASSEMBLY GUIDE", guide.model_title),
    );
    pdf_text(
        &mut s,
        "F3",
        8.5,
        A4_W - MARGIN - 68.0,
        785.0,
        &format!("Page {page_num} / {total_pages}"),
    );

    let mut cur_top = 758.0_f32;
    for step in steps {
        let card_h = estimate_card_height(step);
        let card_bot = (cur_top - card_h).max(46.0);
        let actual_h = cur_top - card_bot;

        // Card container
        pdf_rect_fill(
            &mut s,
            MARGIN,
            card_bot,
            content_w,
            actual_h,
            [0.99, 0.992, 0.996],
        );
        pdf_rect_stroke(
            &mut s,
            MARGIN,
            card_bot,
            content_w,
            actual_h,
            0.7,
            [0.76, 0.81, 0.88],
        );

        // Step header ribbon
        let hdr_h = 24.0;
        let hdr_y = cur_top - hdr_h;
        pdf_rect_fill(&mut s, MARGIN, hdr_y, 58.0, hdr_h, [0.14, 0.30, 0.52]);
        s.push_str("1 1 1 rg\n");
        pdf_text(
            &mut s,
            "F2",
            9.0,
            MARGIN + 8.0,
            hdr_y + 8.0,
            &format!("STEP {:02}", step.step_number),
        );

        pdf_rect_fill(
            &mut s,
            MARGIN + 58.0,
            hdr_y,
            content_w - 58.0,
            hdr_h,
            [0.92, 0.94, 0.97],
        );
        s.push_str("0.10 0.15 0.22 rg\n");
        pdf_text(
            &mut s,
            "F2",
            10.0,
            MARGIN + 66.0,
            hdr_y + 8.0,
            &truncate_ascii(&step.title, 56),
        );

        // Tool badge aligned right inside header
        let tool_badge = format!("TOOL: {}", truncate_ascii(&step.tool, 24));
        s.push_str("0.20 0.34 0.50 rg\n");
        pdf_text(
            &mut s,
            "F3",
            7.5,
            A4_W - MARGIN - 165.0,
            hdr_y + 8.5,
            &tool_badge,
        );

        let mut text_y = hdr_y - 14.0;

        // Metadata line 1: Parts + Camera + Slide Offset
        let parts_str = if step.active_parts.is_empty() {
            "-".to_string()
        } else {
            step.active_parts.join(", ")
        };
        let meta1 = format!(
            "Parts: {}   |   View: {}   |   Slide: [{:.0}, {:.0}, {:.0}] mm",
            truncate_ascii(&parts_str, 34),
            step.camera_preset,
            step.slide_offset_mm[0],
            step.slide_offset_mm[1],
            step.slide_offset_mm[2]
        );
        s.push_str("0.32 0.38 0.46 rg\n");
        pdf_text(&mut s, "F3", 7.5, MARGIN + 10.0, text_y, &meta1);
        text_y -= 13.0;

        // Metadata line 2 (if SKU or Target Face present)
        if step.hardware_sku.is_some() || step.target_face.is_some() {
            let mut bits = Vec::new();
            if let Some(sku) = &step.hardware_sku {
                bits.push(format!("SKU: {sku}"));
            }
            if let Some(face) = &step.target_face {
                bits.push(format!("Target Face: {face}"));
            }
            s.push_str("0.12 0.32 0.48 rg\n");
            pdf_text(
                &mut s,
                "F3",
                7.8,
                MARGIN + 10.0,
                text_y,
                &bits.join("   |   "),
            );
            text_y -= 13.0;
        }

        // Wrapped instruction body
        s.push_str("0.10 0.13 0.18 rg\n");
        for line in wrap_text(&step.instruction, 84) {
            pdf_text(&mut s, "F1", 8.8, MARGIN + 10.0, text_y, &line);
            text_y -= 12.0;
        }

        // Technical note
        if !step.note.is_empty() {
            s.push_str("0.38 0.43 0.50 rg\n");
            for (i, line) in wrap_text(&step.note, 86).iter().enumerate() {
                let prefix = if i == 0 { "Note: " } else { "      " };
                pdf_text(
                    &mut s,
                    "F1",
                    8.0,
                    MARGIN + 10.0,
                    text_y,
                    &format!("{prefix}{line}"),
                );
                text_y -= 11.0;
            }
        }

        cur_top = card_bot - 12.0;
    }

    s.push_str("0.45 0.50 0.58 rg\n");
    pdf_text(
        &mut s,
        "F1",
        7.5,
        MARGIN,
        24.0,
        "Generated offline by parts-fab pure-Rust vector PDF exporter (A4 595x842 pt).",
    );

    s
}

/// Assemble valid `%PDF-1.4` bytes with exact 20-byte `xref` offsets, `trailer`, `startxref`, `%%EOF`.
fn assemble_pdf_1_4(page_streams: &[String]) -> Vec<u8> {
    let n_pages = page_streams.len();
    // Object numbering:
    // 1 = Catalog
    // 2 = Pages
    // 3 = Font F1 (Helvetica)
    // 4 = Font F2 (Helvetica-Bold)
    // 5 = Font F3 (Courier)
    // For page i in 0..n_pages:
    //   content_id = 6 + 2*i
    //   page_id    = 7 + 2*i
    let total_objs = 5 + 2 * n_pages;
    let mut offsets: Vec<usize> = vec![0; total_objs + 1];
    let mut out: Vec<u8> = Vec::with_capacity(16384);

    // PDF 1.4 Header
    out.extend_from_slice(b"%PDF-1.4\n%\xE2\xE3\xCF\xD3\n");

    let push_obj = |out: &mut Vec<u8>, offsets: &mut [usize], id: usize, body: &[u8]| {
        offsets[id] = out.len();
        out.extend_from_slice(format!("{id} 0 obj\n").as_bytes());
        out.extend_from_slice(body);
        if !body.ends_with(b"\n") {
            out.push(b'\n');
        }
        out.extend_from_slice(b"endobj\n");
    };

    // 1: Catalog
    push_obj(
        &mut out,
        &mut offsets,
        1,
        b"<< /Type /Catalog /Pages 2 0 R >>",
    );

    // 2: Pages
    let kids: Vec<String> = (0..n_pages).map(|i| format!("{} 0 R", 7 + 2 * i)).collect();
    let pages_dict = format!(
        "<< /Type /Pages /Kids [ {} ] /Count {} >>",
        kids.join(" "),
        n_pages
    );
    push_obj(&mut out, &mut offsets, 2, pages_dict.as_bytes());

    // 3..5: Standard Type1 Base-14 Fonts (zero external font files required!)
    push_obj(
        &mut out,
        &mut offsets,
        3,
        b"<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica >>",
    );
    push_obj(
        &mut out,
        &mut offsets,
        4,
        b"<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica-Bold >>",
    );
    push_obj(
        &mut out,
        &mut offsets,
        5,
        b"<< /Type /Font /Subtype /Type1 /BaseFont /Courier >>",
    );

    // Content streams and Page dictionaries
    for (i, stream_str) in page_streams.iter().enumerate() {
        let content_id = 6 + 2 * i;
        let page_id = 7 + 2 * i;
        let trimmed = stream_str.trim_end_matches(['\r', '\n']);
        let stream_bytes = trimmed.as_bytes();

        let mut content_obj = Vec::with_capacity(stream_bytes.len() + 64);
        content_obj.extend_from_slice(
            format!("<< /Length {} >>\nstream\n", stream_bytes.len()).as_bytes(),
        );
        content_obj.extend_from_slice(stream_bytes);
        content_obj.extend_from_slice(b"\nendstream");
        push_obj(&mut out, &mut offsets, content_id, &content_obj);

        let page_dict = format!(
            "<< /Type /Page /Parent 2 0 R /MediaBox [0 0 {A4_W:.0} {A4_H:.0}] /Resources << /Font << /F1 3 0 R /F2 4 0 R /F3 5 0 R >> >> /Contents {content_id} 0 R >>"
        );
        push_obj(&mut out, &mut offsets, page_id, page_dict.as_bytes());
    }

    // Strict PDF 1.4 xref table (exact 20-byte entries)
    let xref_offset = out.len();
    out.extend_from_slice(format!("xref\n0 {}\n", total_objs + 1).as_bytes());
    out.extend_from_slice(b"0000000000 65535 f \n");
    for &off in offsets.iter().skip(1) {
        out.extend_from_slice(format!("{off:010} 00000 n \n").as_bytes());
    }

    // Trailer + startxref + %%EOF
    out.extend_from_slice(
        format!(
            "trailer\n<< /Size {} /Root 1 0 R >>\nstartxref\n{xref_offset}\n%%EOF\n",
            total_objs + 1
        )
        .as_bytes(),
    );

    out
}
