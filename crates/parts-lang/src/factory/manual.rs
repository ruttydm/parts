//! Printable and interactive manuals share the same insertion order and BOM.
//! Tool capacities and example settings are not certified joint specifications.
#![forbid(unsafe_code)]
use crate::{PartDoc, evaluate_doc_harness};
use parts_geom::{PartKind, SceneMesh, Vec3};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write;

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct AssemblyStep {
    pub number: usize,
    pub part: String,
    pub instruction: String,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct InteractiveManualReport {
    pub title: String,
    pub steps: Vec<AssemblyStep>,
    pub required_tools: Vec<String>,
    pub bom: Vec<String>,
    pub torque_table: BTreeMap<String, String>,
    pub wire_cut_list: Vec<String>,
}

const CRIMP: &str = "Check the route and service loop before cutting. Match the terminal and die to the wire gauge, strip to the terminal drawing, crimp conductor and insulation separately, then inspect, pull-test and check continuity.";
const MAINTENANCE: &str = "Isolate power and support moving parts. Disassemble in reverse order. Inspect fasteners, bearing play, insulation and strain relief. Replace damaged parts and repeat the assembly checks.";
const TORQUE: &str = "Confirm the joint specification, material and thread engagement before tightening. Example settings are for planning only.";

impl InteractiveManualReport {
    pub fn new(doc: &PartDoc, mesh: &SceneMesh) -> Self {
        let mut tools = BTreeSet::new();
        let mut bom = Vec::new();
        let mut torque_table = BTreeMap::new();
        let mut steps = Vec::new();
        let mut purchased = BTreeMap::new();
        for b in &doc.bought {
            *purchased.entry(b.sku.as_str()).or_insert(0_u64) += u64::from(b.qty);
        }
        let mut instances = BTreeMap::new();
        for (i, p) in mesh.parts.iter().enumerate() {
            let action = match &p.kind {
                PartKind::Printed => {
                    bom.push(format!("1 × {} · {}", p.name, p.material));
                    if p.material.to_lowercase().contains("fr4") {
                        tools.insert("soldering iron");
                    }
                    if i == 0 {
                        "Orient on the work surface and check datum faces"
                    } else {
                        "Align mating faces and check clearance before seating"
                    }
                }
                PartKind::Bought { sku } => {
                    *instances.entry(sku.as_str()).or_insert(0_u64) += 1;
                    if sku.starts_with("din912/") {
                        let setting = if sku.starts_with("din912/m3x") {
                            tools.insert("2.5 mm hex key");
                            "M3 · 1.2 N·m example only, verify joint"
                        } else if sku.starts_with("din912/m4x") {
                            tools.insert("3 mm hex key");
                            "M4 · verify joint torque before use"
                        } else {
                            "Verify socket and joint torque"
                        };
                        tools.insert("torque driver 1.2 N·m (example capacity, confirm range)");
                        torque_table.insert(sku.clone(), setting.into());
                        "Start by hand, check alignment and tighten to the approved joint specification"
                    } else if sku.starts_with("WIRE-AWG") {
                        "Route between the listed terminals and secure strain relief"
                    } else if p.label.to_lowercase().contains("bearing") {
                        tools.insert("arbor press");
                        "Align the bearing with its seat and support the fitted race"
                    } else {
                        "Check orientation and seat at the indicated position"
                    }
                }
            };
            steps.push(AssemblyStep {
                number: i + 1,
                part: p.name.clone(),
                instruction: format!("{action}. {}.", p.label),
            });
        }
        for (sku, n) in instances {
            let count = purchased.entry(sku).or_default();
            *count = (*count).max(n);
        }
        bom.extend(purchased.into_iter().map(|(sku, n)| format!("{n} × {sku}")));
        let mut wire_cut_list = Vec::new();
        if let Some(h) = evaluate_doc_harness(doc, mesh) {
            tools.extend(["soldering iron", "wire stripper", "terminal crimper"]);
            for (i, w) in h.bom.iter().enumerate() {
                let status = if h
                    .wires
                    .get(i)
                    .is_some_and(|wire| wire.bend_ok && wire.clearance_ok)
                {
                    "estimated"
                } else {
                    "review bend and clearance before cutting"
                };
                wire_cut_list.push(format!(
                    "{} · {} → {} · {} AWG · {:.1} mm ({status})",
                    w.name, w.from_label, w.to_label, w.awg, w.cut_length_mm
                ));
            }
        }
        Self {
            title: doc.title.clone(),
            steps,
            required_tools: tools.into_iter().map(str::to_string).collect(),
            bom,
            torque_table,
            wire_cut_list,
        }
    }
}

fn escape(s: &str) -> String {
    s.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
        .replace('"', "&quot;")
        .replace('\'', "&#39;")
}

fn md(s: &str) -> String {
    escape(s)
        .replace(['\n', '\r'], " ")
        .replace('\\', "\\\\")
        .replace('|', "\\|")
        .replace('[', "\\[")
        .replace(']', "\\]")
        .replace('*', "\\*")
        .replace('_', "\\_")
}

pub fn generate_assembly_manual_md(doc: &PartDoc, mesh: &SceneMesh) -> String {
    let r = InteractiveManualReport::new(doc, mesh);
    let mut out = format!("# {} · Assembly and maintenance\n", md(&r.title));
    for (heading, items) in [("Required tools", &r.required_tools), ("BOM", &r.bom)] {
        let _ = writeln!(out, "\n## {heading}\n");
        for item in items {
            let _ = writeln!(out, "- [ ] {}", md(item));
        }
    }
    out.push_str("\n## Assembly sequence\n\n");
    for s in r.steps {
        let _ = writeln!(
            out,
            "{}. [ ] **{}** — {}",
            s.number,
            md(&s.part),
            md(&s.instruction)
        );
    }
    let _ = writeln!(
        out,
        "\n## Fastener torque\n\n{TORQUE}\n\n| SKU | Specification |\n|---|---|"
    );
    for (sku, spec) in r.torque_table {
        let _ = writeln!(out, "| {} | {} |", md(&sku), md(&spec));
    }
    out.push_str("\n## Wire cut-list and crimp guide\n\n");
    if r.wire_cut_list.is_empty() {
        out.push_str("No routed wires.\n");
    }
    for wire in r.wire_cut_list {
        let _ = writeln!(out, "- [ ] {}", md(&wire));
    }
    let _ = writeln!(out, "\n{CRIMP}\n\n## Maintenance\n\n{MAINTENANCE}");
    out
}

// Isometric projection of actual triangles. Keep one compound path per
// lighting band per part, with consistent winding so adjacent faces join.
fn project(v: Vec3) -> (f32, f32) {
    (0.8660254 * (v.x - v.y), 0.5 * (v.x + v.y) - v.z)
}

fn exploded_svg(mesh: &SceneMesh) -> String {
    let center = mesh.bounds.center();
    let radius = mesh.bounds.radius();
    let scale = 134.0 / radius;
    let xy = |p: Vec3| {
        let (x, y) = project(p.sub(center));
        (320.0 + scale * x, 250.0 + scale * y)
    };
    let mut paths: BTreeMap<u32, [String; 3]> = BTreeMap::new();
    for &tri in mesh.indices.as_chunks::<3>().0 {
        let [Some(a), Some(b), Some(c)] = tri.map(|i| mesh.vertices.get(i as usize)) else {
            continue;
        };
        let [p, q, r] = [a, b, c].map(|v| Vec3::new(v.pos[0], v.pos[1], v.pos[2]));
        let n = q.sub(p).cross(r.sub(p));
        if n.dot(Vec3::new(1., 1., 1.)) <= 0. {
            continue;
        }
        let band = if n.z >= n.x.max(n.y) {
            0
        } else if n.y > n.x {
            1
        } else {
            2
        };
        let [(ax, ay), (bx, by), (cx, cy)] = [p, q, r].map(xy);
        let path = &mut paths.entry(a.part_id).or_default()[band];
        let _ = write!(path, "M{ax:.1} {ay:.1}L{bx:.1} {by:.1} {cx:.1} {cy:.1}Z");
    }
    let mut out = String::from(
        r#"<svg viewBox="0 0 640 500" role="img" aria-label="Exploded assembly with numbered parts">"#,
    );
    let mut sorted: Vec<_> = mesh.parts.iter().enumerate().collect();
    let depth = |v: Vec3| v.x + v.y + v.z;
    sorted.sort_by(|(_, a), (_, b)| depth(a.bounds.center()).total_cmp(&depth(b.bounds.center())));
    for (i, part) in sorted {
        let (x, y) = xy(part.bounds.center());
        let (mut dx, mut dy) = project(part.explode_dir);
        let length = dx.hypot(dy);
        let step = i + 1;
        if length > 0.001 {
            dx = dx / length * 92.;
            dy = dy / length * 72.;
        } else if i > 0 {
            let theta = std::f32::consts::TAU * i as f32 / mesh.parts.len() as f32;
            (dx, dy) = (100. * theta.cos(), 72. * theta.sin());
        }
        let _ = write!(
            out,
            r#"<g id="piece{step}" class="piece" data-dx="{dx}" data-dy="{dy}" transform="translate({dx} {dy})"><title>{step} · {}</title><path class="guide" d="M{x} {y}l{} {}"/>"#,
            escape(&part.name),
            -dx,
            -dy
        );
        if let Some(bands) = paths.get(&part.part_id) {
            for (shade, path) in bands.iter().enumerate() {
                let _ = write!(out, r#"<path class="tone{shade}" d="{path}"/>"#);
            }
        }
        let _ = write!(
            out,
            r#"<circle cx="{x}" cy="{y}" r="11"/><text x="{x}" y="{}">{step}</text></g>"#,
            y + 4.
        );
    }
    out.push_str("</svg>");
    out
}

const STYLE: &str = r#"
*{box-sizing:border-box}body{font:16px/1.5 system-ui;color:#193441;background:#f4f6f3;margin:0 auto;padding:3vw;max-width:1220px}
header,article,figure{padding:1.4rem;background:white;border-radius:16px;margin:0 0 1rem}
h1,h2{line-height:1.2;margin:.4rem 0 1rem}h2{font-size:1.1rem}small,output{color:#24655f;font-weight:650}
main{display:grid;grid-template-columns:1.05fr 1fr;gap:1rem}figure{position:sticky;top:1rem;align-self:start}
label{display:block;cursor:pointer;padding:.4rem 0}label:has(:checked){color:#617773;text-decoration:line-through}
input,progress{accent-color:#08776b}input[type=checkbox]{width:1rem;height:1rem;margin-right:.65rem}
progress,svg,table{width:100%}svg{background:#edf3f0;border-radius:12px}th,td{text-align:left;padding:.4rem;border-bottom:1px solid #d6e0de}
.piece{--color:#497b81;fill:var(--color)}.piece.current{--color:#c15a24}.tone0{filter:brightness(1.34)}.tone2{filter:brightness(.7)}
.guide{stroke:#76837e;stroke-dasharray:3 5;fill:none}circle{fill:#193441;stroke:white}text{fill:white;text-anchor:middle;font:bold 12px system-ui}
.current circle{fill:#ad4715}li{padding-left:.2rem}li:has(:focus-within){background:#fff6e8}
@media(max-width:760px),print{main{display:block}figure{position:static}article,li{break-inside:avoid}}
"#;

const SCRIPT: &str = r#"
const steps=[...document.querySelectorAll('ol input')], pieces=[...document.querySelectorAll('.piece')];
function refresh(){
  const done=steps.filter(s=>s.checked).length;
  document.querySelector('progress').value=done;
  document.querySelector('output').textContent=done+' / '+steps.length+' steps complete';
  const next=steps.findIndex(s=>!s.checked);
  for (const piece of pieces) piece.classList.toggle('current',piece.id==='piece'+(next+1));
}
for(const step of steps)step.addEventListener('change',refresh);
document.querySelector('#spread').addEventListener('input',e=>{
  const t=e.target.value/100;
  for(const p of pieces){
    const dx=p.dataset.dx*t, dy=p.dataset.dy*t;
    const badge=p.querySelector('circle');
    p.setAttribute('transform','translate('+dx+' '+dy+')');
    p.querySelector('.guide').setAttribute('d','M'+badge.getAttribute('cx')+' '+badge.getAttribute('cy')+'l'+(-dx)+' '+(-dy));
  }
});
refresh();
"#;

pub fn generate_interactive_assembly_manual_html(doc: &PartDoc, mesh: &SceneMesh) -> String {
    let r = InteractiveManualReport::new(doc, mesh);
    let title = escape(&r.title);
    let mut out = format!(
        r#"<!doctype html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>{title} · Assembly</title><style>{STYLE}</style></head>
<body><header><small>ASSEMBLY &amp; MAINTENANCE</small><h1>{title}</h1>
<output aria-live="polite"></output><progress aria-label="Assembly progress" value="0" max="{}"></progress></header>
<main><figure>{}<figcaption><label>Exploded view <input type="range" id="spread" min="0" max="100" value="100"></label>Numbers match assembly order. Orange marks the next step.</figcaption></figure><section>"#,
        r.steps.len().max(1),
        exploded_svg(mesh)
    );
    for (heading, items) in [
        ("Required tools", &r.required_tools),
        ("BOM checklist", &r.bom),
    ] {
        let _ = write!(out, "<article><h2>{heading}</h2>");
        for item in items {
            let _ = write!(
                out,
                r#"<label><input type="checkbox">{}</label>"#,
                escape(item)
            );
        }
        out.push_str("</article>");
    }
    out.push_str("<article><h2>Assembly sequence</h2><ol>");
    for step in r.steps {
        let _ = write!(
            out,
            r#"<li><label><input type="checkbox" id="step{}"><b>{}</b> · {}</label></li>"#,
            step.number,
            escape(&step.part),
            escape(&step.instruction)
        );
    }
    let _ = write!(
        out,
        "</ol></article><article><h2>Fastener torque</h2><p>{TORQUE}</p><table><tr><th>SKU</th><th>Specification</th></tr>"
    );
    for (sku, spec) in r.torque_table {
        let _ = write!(
            out,
            "<tr><td>{}</td><td>{}</td></tr>",
            escape(&sku),
            escape(&spec)
        );
    }
    out.push_str("</table></article><article><h2>Wire cut-list and crimp guide</h2>");
    if r.wire_cut_list.is_empty() {
        out.push_str("<p>No routed wires.</p>");
    }
    for wire in r.wire_cut_list {
        let _ = write!(
            out,
            r#"<label><input type="checkbox">{}</label>"#,
            escape(&wire)
        );
    }
    let _ = write!(
        out,
        "<p>{CRIMP}</p></article><article><h2>Maintenance</h2><p>{MAINTENANCE}</p></article></section></main><script>{SCRIPT}</script></body></html>"
    );
    out
}
