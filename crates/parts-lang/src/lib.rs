#![forbid(unsafe_code)]

use parts_geom::SceneMesh;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::fs;
use std::path::{Path, PathBuf};
use toml_edit::{ArrayOfTables, DocumentMut, Item, Table, value};

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum ModelKind {
    BearingBlock,
    CableClip,
    External(PathBuf),
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ParamSpec {
    pub name: String,
    pub value: f32,
    pub default: f32,
    pub min: f32,
    pub max: f32,
    pub step: f32,
    pub unit: String,
    pub label: String,
    pub line: usize,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BoughtSku {
    pub name: String,
    pub sku: String,
    pub label: String,
    pub qty: u32,
    pub unit_cost_eur: f32,
    pub line: usize,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MustRule {
    pub raw: String,
    pub line: usize,
    pub summary: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PartDoc {
    pub source_path: Option<PathBuf>,
    pub title: String,
    pub model_kind: ModelKind,
    pub source: String,
    pub params: Vec<ParamSpec>,
    pub bought: Vec<BoughtSku>,
    pub must_rules: Vec<MustRule>,
    pub printer_profile: String,
    pub material: String,
    pub nozzle_mm: f32,
    pub layer_mm: f32,
}

impl PartDoc {
    pub fn default_params(&self) -> BTreeMap<String, f32> {
        self.params
            .iter()
            .map(|p| (p.name.clone(), p.default))
            .collect()
    }

    pub fn current_params(&self) -> BTreeMap<String, f32> {
        self.params
            .iter()
            .map(|p| (p.name.clone(), p.value))
            .collect()
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ReviewPin {
    pub id: String,
    pub face: String,
    pub author: String,
    pub text: String,
    pub resolved: bool,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct SidecarView {
    pub camera_yaw: Option<f32>,
    pub camera_pitch: Option<f32>,
    pub camera_distance: Option<f32>,
    pub pins: Vec<ReviewPin>,
}

const SAMPLE_BEARING_BLOCK: &str = r#"parts 0.1

# 608-2RS Pillow-Block Bearing Housing
name     = "608-2RS Bearing Block"
model    = "bearing_block"
printer  = "Bambu Lab P1S"
material = "PETG"
nozzle   = 0.4 mm
layer    = 0.20 mm

# Parametric dimensions (live sliders; Keep surgically rewrites one token)
param bore_d = 22.20 mm in 21.80..23.00 step 0.02 "Bearing seat Ø"
param pitch  = 54.0 mm  in 32.0..72.0   step 1.0  "Bolt pitch"
param wall   = 5.0 mm   in 1.4..9.0     step 0.5  "Tower wall"
param height = 32.0 mm  in 24.0..48.0   step 1.0  "Center height"
param depth  = 18.0 mm  in 12.0..30.0   step 1.0  "Block depth"

# Off-the-shelf bought hardware (exact solids + BOM costing)
buy bearing = "skf/608-2rs"  x 1 @ 2.40 "SKF 608-2RS Bearing"
buy bolts   = "din912/m4x12" x 2 @ 0.18 "M4×12 Socket Head Cap Screw"

# Inline physical proofs (checked by `parts check`)
must watertight(housing)
must fit(bearing in housing.seat, gap: 0.04..0.24 mm)
must no_clash(housing, bolts)
must wall >= 1.6 mm
must hold 35 N radial on housing.seat, safety_factor: 2.0
"#;

const SAMPLE_CABLE_CLIP: &str = r#"parts 0.1

# Hinged PETG Desk Cable Clip with M3 Heat-Set Insert
name     = "PETG Desk Cable Clip"
model    = "cable_clip"
printer  = "Bambu Lab P1S"
material = "PETG"
nozzle   = 0.4 mm
layer    = 0.20 mm

# Parametric dimensions (live sliders; Keep surgically rewrites one token)
param desk  = 26.0 mm in 18.0..38.0 step 0.5 "Desk thickness"
param cable = 6.5 mm  in 3.5..10.5  step 0.5 "Cable diameter"
param wall  = 4.0 mm  in 1.4..7.0   step 0.5 "Clamp wall"
param width = 18.0 mm in 12.0..28.0 step 1.0 "Clip width"

# Off-the-shelf bought hardware (exact solids + BOM costing)
buy insert = "ruthex/rx-m3x5.7" x 1 @ 0.22 "Ruthex M3×5.7 Heat-Set Insert"
buy pin    = "din912/m3x20"     x 1 @ 0.14 "M3×20 Steel Hinge Pin"

# Inline physical proofs (checked by `parts check`)
must watertight(clamp, latch)
must fit(insert in clamp.insert_bore)
must swing_clear(latch, 0..115 deg)
must wall >= 1.6 mm
must hold 18 N snap on latch.lip, safety_factor: 1.8
"#;

pub fn sample_bearing_block_source() -> &'static str {
    SAMPLE_BEARING_BLOCK
}

pub fn sample_cable_clip_source() -> &'static str {
    SAMPLE_CABLE_CLIP
}

pub fn parse_parts(source: &str, path: Option<&Path>) -> Result<PartDoc, String> {
    let mut saw_header = false;
    let mut title = path
        .and_then(|p| p.file_stem())
        .and_then(|s| s.to_str())
        .unwrap_or("Untitled Part")
        .to_string();
    let mut model_name: Option<String> = None;
    let mut printer_profile = "Bambu Lab P1S".to_string();
    let mut material = "PETG".to_string();
    let mut nozzle_mm = 0.4_f32;
    let mut layer_mm = 0.20_f32;
    let mut params = Vec::new();
    let mut bought = Vec::new();
    let mut must_rules = Vec::new();

    for (idx, raw_line) in source.lines().enumerate() {
        let line_no = idx + 1;
        let line = strip_comment(raw_line).trim();
        if line.is_empty() {
            continue;
        }

        if !saw_header {
            if let Some(ver) = line.strip_prefix("parts ") {
                if ver.trim().is_empty() {
                    return Err(format!("line {line_no}: expected version after `parts`"));
                }
                saw_header = true;
                continue;
            }
            return Err(format!(
                "line {line_no}: expected `parts 0.1` header, found `{line}`"
            ));
        }

        if let Some(rest) = line.strip_prefix("param ") {
            params.push(parse_param_line(rest.trim(), line_no)?);
        } else if let Some(rest) = line.strip_prefix("buy ") {
            bought.push(parse_buy_line(rest.trim(), line_no)?);
        } else if let Some(rest) = line.strip_prefix("must ") {
            let expr = rest.trim();
            must_rules.push(MustRule {
                raw: line.to_string(),
                line: line_no,
                summary: summarize_must(expr),
            });
        } else if let Some((k, v)) = line.split_once('=') {
            let key = k.trim();
            let val = v.trim();
            match key {
                "name" => title = parse_quoted_or_raw(val),
                "model" => model_name = Some(parse_quoted_or_raw(val)),
                "printer" => printer_profile = parse_quoted_or_raw(val),
                "material" => material = parse_quoted_or_raw(val),
                "nozzle" => nozzle_mm = parse_length_mm(val, line_no, "nozzle")?,
                "layer" => layer_mm = parse_length_mm(val, line_no, "layer")?,
                _ => {
                    return Err(format!(
                        "line {line_no}: unknown metadata key `{key}`"
                    ));
                }
            }
        } else {
            return Err(format!(
                "line {line_no}: unrecognized statement `{line}`"
            ));
        }
    }

    if !saw_header {
        return Err("empty `.parts` source (missing `parts 0.1` header)".into());
    }

    let model_kind = match model_name.as_deref().map(|s| s.to_ascii_lowercase()) {
        Some(ref m) if m == "bearing_block" || m == "bearing-block" => ModelKind::BearingBlock,
        Some(ref m) if m == "cable_clip" || m == "cable-clip" => ModelKind::CableClip,
        Some(other) => {
            let p = other.strip_prefix("external:").unwrap_or(&other);
            let pb = PathBuf::from(p);
            if pb.is_relative()
                && let Some(src_dir) = path.and_then(|sp| sp.parent())
            {
                ModelKind::External(src_dir.join(pb))
            } else {
                ModelKind::External(pb)
            }
        }
        None => {
            if title.to_ascii_lowercase().contains("cable")
                || title.to_ascii_lowercase().contains("clip")
            {
                ModelKind::CableClip
            } else {
                ModelKind::BearingBlock
            }
        }
    };

    Ok(PartDoc {
        source_path: path.map(Path::to_path_buf),
        title,
        model_kind,
        source: source.to_string(),
        params,
        bought,
        must_rules,
        printer_profile,
        material,
        nozzle_mm,
        layer_mm,
    })
}

pub fn rewrite_param_in_source(
    source: &str,
    name: &str,
    new_value: f32,
) -> Result<String, String> {
    let mut out = String::with_capacity(source.len() + 16);
    let mut replaced = false;

    for chunk in source.split_inclusive('\n') {
        let (line_body, line_ending) = if let Some(stripped) = chunk.strip_suffix("\r\n") {
            (stripped, "\r\n")
        } else if let Some(stripped) = chunk.strip_suffix('\n') {
            (stripped, "\n")
        } else {
            (chunk, "")
        };

        if !replaced && let Some(updated) = try_rewrite_param_line(line_body, name, new_value) {
            out.push_str(&updated);
            out.push_str(line_ending);
            replaced = true;
            continue;
        }
        out.push_str(chunk);
    }

    if !replaced {
        return Err(format!("parameter `{name}` not found in `.parts` source"));
    }
    Ok(out)
}

fn try_rewrite_param_line(line: &str, target_name: &str, new_value: f32) -> Option<String> {
    let bytes = line.as_bytes();
    let len = bytes.len();
    let mut i = 0usize;

    // Leading whitespace
    while i < len && bytes[i].is_ascii_whitespace() {
        i += 1;
    }
    if !line[i..].starts_with("param") {
        return None;
    }
    i += "param".len();
    if i >= len || !bytes[i].is_ascii_whitespace() {
        return None;
    }
    while i < len && bytes[i].is_ascii_whitespace() {
        i += 1;
    }

    // Parameter identifier
    let id_start = i;
    while i < len && (bytes[i].is_ascii_alphanumeric() || bytes[i] == b'_') {
        i += 1;
    }
    if &line[id_start..i] != target_name {
        return None;
    }

    while i < len && bytes[i].is_ascii_whitespace() {
        i += 1;
    }
    if i >= len || bytes[i] != b'=' {
        return None;
    }
    i += 1;
    while i < len && bytes[i].is_ascii_whitespace() {
        i += 1;
    }

    // Numeric value literal span
    let num_start = i;
    if i < len && (bytes[i] == b'+' || bytes[i] == b'-') {
        i += 1;
    }
    let mut saw_digit = false;
    while i < len && bytes[i].is_ascii_digit() {
        saw_digit = true;
        i += 1;
    }
    if i < len && bytes[i] == b'.' {
        i += 1;
        while i < len && bytes[i].is_ascii_digit() {
            saw_digit = true;
            i += 1;
        }
    }
    if !saw_digit {
        return None;
    }
    let old_token = &line[num_start..i];
    let formatted = format_matching_precision(new_value, old_token);

    let mut rebuilt = String::with_capacity(line.len() + 8);
    rebuilt.push_str(&line[..num_start]);
    rebuilt.push_str(&formatted);
    rebuilt.push_str(&line[i..]);
    Some(rebuilt)
}

fn format_matching_precision(val: f32, old_token: &str) -> String {
    let old_dec = old_token
        .split_once('.')
        .map(|(_, frac)| frac.len())
        .unwrap_or(0);
    // Keep at least old_dec decimals, or expand up to 3 decimals if needed to avoid rounding away precision
    for dec in old_dec..=3 {
        let s = format!("{val:.dec$}");
        if let Ok(parsed) = s.parse::<f32>()
            && (parsed - val).abs() < 5e-4
        {
            return s;
        }
    }
    format!("{val:.3}")
}

fn sidecar_path_for(model_path: &Path) -> PathBuf {
    model_path.with_extension("view.toml")
}

fn default_pins_for(model_path: &Path) -> SidecarView {
    let lower = model_path
        .file_name()
        .and_then(|s| s.to_str())
        .unwrap_or("")
        .to_ascii_lowercase();
    if lower.contains("bearing") {
        SidecarView {
            camera_yaw: Some(0.72),
            camera_pitch: Some(0.44),
            camera_distance: Some(132.0),
            pins: vec![
                ReviewPin {
                    id: "pin-1".into(),
                    face: "housing.seat".into(),
                    author: "Rutger".into(),
                    text: "Verify 608-2RS press clearance (+0.06 mm printed gap after 0.14 mm PETG shrink).".into(),
                    resolved: false,
                },
                ReviewPin {
                    id: "pin-2".into(),
                    face: "housing.mounts[left]".into(),
                    author: "Rutger".into(),
                    text: "Confirm M4 DIN 912 socket head clears tower outer wall + 3 mm hex key access.".into(),
                    resolved: false,
                },
            ],
        }
    } else if lower.contains("cable") || lower.contains("clip") {
        SidecarView {
            camera_yaw: Some(0.68),
            camera_pitch: Some(0.42),
            camera_distance: Some(115.0),
            pins: vec![
                ReviewPin {
                    id: "pin-1".into(),
                    face: "clamp.insert_bore".into(),
                    author: "Rutger".into(),
                    text: "Drawn Ø4.14 mm pilot yields printed Ø4.00 mm for Ruthex M3x5.7 heat-set insert.".into(),
                    resolved: false,
                },
                ReviewPin {
                    id: "pin-2".into(),
                    face: "latch.lip".into(),
                    author: "Rutger".into(),
                    text: "Check snap-fit retention overhang and PETG Z-layer safety factor under 18 N pull.".into(),
                    resolved: false,
                },
            ],
        }
    } else {
        SidecarView::default()
    }
}

pub fn load_sidecar(model_path: &Path) -> SidecarView {
    let sp = sidecar_path_for(model_path);
    let Ok(raw) = fs::read_to_string(&sp) else {
        return default_pins_for(model_path);
    };
    let Ok(doc) = raw.parse::<DocumentMut>() else {
        return default_pins_for(model_path);
    };

    let mut view = SidecarView::default();
    if let Some(cam) = doc.get("camera").and_then(Item::as_table) {
        view.camera_yaw = cam.get("yaw").and_then(toml_f32);
        view.camera_pitch = cam.get("pitch").and_then(toml_f32);
        view.camera_distance = cam.get("distance").and_then(toml_f32);
    }
    if let Some(pins) = doc.get("pins").and_then(Item::as_array_of_tables) {
        for tbl in pins.iter() {
            let id = tbl
                .get("id")
                .and_then(Item::as_str)
                .unwrap_or("pin")
                .to_string();
            let face = tbl
                .get("face")
                .and_then(Item::as_str)
                .unwrap_or("")
                .to_string();
            let author = tbl
                .get("author")
                .and_then(Item::as_str)
                .unwrap_or("reviewer")
                .to_string();
            let text = tbl
                .get("text")
                .and_then(Item::as_str)
                .unwrap_or("")
                .to_string();
            let resolved = tbl
                .get("resolved")
                .and_then(Item::as_bool)
                .unwrap_or(false);
            if !face.is_empty() || !text.is_empty() {
                view.pins.push(ReviewPin {
                    id,
                    face,
                    author,
                    text,
                    resolved,
                });
            }
        }
    }
    view
}

pub fn save_sidecar(model_path: &Path, sidecar: &SidecarView) -> Result<(), String> {
    let sp = sidecar_path_for(model_path);
    let mut doc = DocumentMut::new();

    if sidecar.camera_yaw.is_some()
        || sidecar.camera_pitch.is_some()
        || sidecar.camera_distance.is_some()
    {
        let mut cam = Table::new();
        if let Some(y) = sidecar.camera_yaw {
            cam["yaw"] = value(f64::from(y));
        }
        if let Some(p) = sidecar.camera_pitch {
            cam["pitch"] = value(f64::from(p));
        }
        if let Some(d) = sidecar.camera_distance {
            cam["distance"] = value(f64::from(d));
        }
        doc["camera"] = Item::Table(cam);
    }

    if !sidecar.pins.is_empty() {
        let mut arr = ArrayOfTables::new();
        for pin in &sidecar.pins {
            let mut tbl = Table::new();
            tbl["id"] = value(pin.id.as_str());
            tbl["face"] = value(pin.face.as_str());
            tbl["author"] = value(pin.author.as_str());
            tbl["text"] = value(pin.text.as_str());
            tbl["resolved"] = value(pin.resolved);
            arr.push(tbl);
        }
        doc["pins"] = Item::ArrayOfTables(arr);
    }

    if let Some(parent) = sp.parent()
        && !parent.as_os_str().is_empty()
    {
        fs::create_dir_all(parent).map_err(|e| format!("failed to create sidecar dir: {e}"))?;
    }
    fs::write(&sp, doc.to_string())
        .map_err(|e| format!("failed to write sidecar '{}': {e}", sp.display()))
}

pub fn build_scene_for_doc(
    doc: &PartDoc,
    overrides: &BTreeMap<String, f32>,
    latch_deg: f32,
) -> Result<SceneMesh, String> {
    let mut merged = doc.current_params();
    for (k, v) in overrides {
        merged.insert(k.clone(), *v);
    }
    let baseline = doc.default_params();

    match &doc.model_kind {
        ModelKind::BearingBlock => Ok(parts_geom::build_bearing_block(&merged, Some(&baseline))),
        ModelKind::CableClip => Ok(parts_geom::build_cable_clip(
            &merged,
            latch_deg,
            Some(&baseline),
        )),
        ModelKind::External(path) => parts_geom::load_external_cad(path),
    }
}

// ============================================================================
// Parsing Helpers
// ============================================================================

fn toml_f32(item: &Item) -> Option<f32> {
    item.as_float()
        .map(|f| f as f32)
        .or_else(|| item.as_integer().map(|i| i as f32))
}

fn strip_comment(line: &str) -> &str {
    let mut in_quotes = false;
    for (idx, ch) in line.char_indices() {
        if ch == '"' {
            in_quotes = !in_quotes;
        } else if ch == '#' && !in_quotes {
            return &line[..idx];
        }
    }
    line
}

fn parse_quoted_or_raw(s: &str) -> String {
    let t = s.trim();
    if t.starts_with('"') && t.ends_with('"') && t.len() >= 2 {
        t[1..t.len() - 1].to_string()
    } else {
        t.to_string()
    }
}

fn extract_trailing_label(s: &str) -> (&str, Option<String>) {
    let t = s.trim_end();
    if let Some(stripped) = t.strip_suffix('"')
        && let Some(open) = stripped.rfind('"')
    {
        let label = stripped[open + 1..].to_string();
        let before = stripped[..open].trim_end();
        return (before, Some(label));
    }
    (t, None)
}

fn parse_length_mm(val: &str, line_no: usize, field: &str) -> Result<f32, String> {
    let tokens: Vec<&str> = val.split_whitespace().collect();
    if tokens.is_empty() {
        return Err(format!("line {line_no}: `#UNIT!` missing value for `{field}`"));
    }
    let num: f32 = tokens[0]
        .parse()
        .map_err(|_| format!("line {line_no}: invalid number `{}` for `{field}`", tokens[0]))?;
    match tokens.get(1).copied() {
        None | Some("mm") => Ok(num),
        Some("cm") => Ok(num * 10.0),
        Some("in") => Ok(num * 25.4),
        Some(other) => Err(format!(
            "line {line_no}: `#UNIT!` unsupported length unit `{other}` for `{field}` (expected mm, cm, or in)"
        )),
    }
}

fn parse_param_line(rest: &str, line_no: usize) -> Result<ParamSpec, String> {
    let (lhs, rhs) = rest
        .split_once('=')
        .ok_or_else(|| format!("line {line_no}: expected `=` in param declaration"))?;
    let name = lhs.trim().to_string();
    if name.is_empty() {
        return Err(format!("line {line_no}: empty parameter name"));
    }

    let (body, label_opt) = extract_trailing_label(rhs.trim());
    let tokens: Vec<&str> = body.split_whitespace().collect();
    if tokens.len() < 3 {
        return Err(format!(
            "line {line_no}: expected `param <name> = <val> <unit> in <min>..<max> [step <s>] [\"Label\"]`"
        ));
    }

    let value: f32 = tokens[0]
        .parse()
        .map_err(|_| format!("line {line_no}: invalid param value `{}`", tokens[0]))?;

    let mut pos = 1usize;
    let unit = if tokens[pos] == "in" {
        return Err(format!(
            "line {line_no}: `#UNIT!` missing physical unit on `param {name}` (e.g. `mm` or `deg`)"
        ));
    } else {
        let u = tokens[pos].to_string();
        pos += 1;
        u
    };

    if tokens.len() < 4 || tokens.get(pos).copied() != Some("in") {
        return Err(format!(
            "line {line_no}: expected `in <min>..<max>` in `param {name}`"
        ));
    }
    pos += 1;
    let range_tok = tokens
        .get(pos)
        .ok_or_else(|| format!("line {line_no}: missing `<min>..<max>` range in `param {name}`"))?;
    let (min_s, max_s) = range_tok
        .split_once("..")
        .ok_or_else(|| format!("line {line_no}: invalid range `{range_tok}` (expected min..max)"))?;
    let min: f32 = min_s
        .parse()
        .map_err(|_| format!("line {line_no}: invalid range min `{min_s}`"))?;
    let max: f32 = max_s
        .parse()
        .map_err(|_| format!("line {line_no}: invalid range max `{max_s}`"))?;
    if min > max {
        return Err(format!(
            "line {line_no}: invalid range {min}..{max} (min > max)"
        ));
    }
    pos += 1;

    let mut step = if (max - min) <= 2.0 { 0.05 } else { 0.5 };
    if tokens.get(pos).copied() == Some("step") {
        let s_tok = tokens
            .get(pos + 1)
            .ok_or_else(|| format!("line {line_no}: missing value after `step`"))?;
        step = s_tok
            .parse()
            .map_err(|_| format!("line {line_no}: invalid step `{s_tok}`"))?;
        if step <= 0.0 {
            return Err(format!("line {line_no}: step must be > 0"));
        }
    }

    let label = label_opt.unwrap_or_else(|| name.replace('_', " "));
    Ok(ParamSpec {
        name,
        value,
        default: value,
        min,
        max,
        step,
        unit,
        label,
        line: line_no,
    })
}

fn parse_buy_line(rest: &str, line_no: usize) -> Result<BoughtSku, String> {
    let (lhs, rhs) = rest
        .split_once('=')
        .ok_or_else(|| format!("line {line_no}: expected `=` in buy declaration"))?;
    let name = lhs.trim().to_string();
    let rhs = rhs.trim();

    // First quoted string is SKU
    let Some(after_q) = rhs.strip_prefix('"') else {
        return Err(format!("line {line_no}: expected quoted SKU in `buy {name}`"));
    };
    let Some(end_q) = after_q.find('"') else {
        return Err(format!("line {line_no}: unterminated SKU string in `buy {name}`"));
    };
    let sku = after_q[..end_q].to_string();
    let tail = after_q[end_q + 1..].trim();

    let (meta_part, label_opt) = extract_trailing_label(tail);
    let tokens: Vec<&str> = meta_part.split_whitespace().collect();
    let mut qty = 1u32;
    let mut unit_cost_eur = 0.0f32;
    let mut i = 0usize;
    while i < tokens.len() {
        match tokens[i] {
            "x" | "X" => {
                if let Some(q) = tokens.get(i + 1) {
                    qty = q
                        .parse()
                        .map_err(|_| format!("line {line_no}: invalid buy qty `{q}`"))?;
                    i += 2;
                    continue;
                }
            }
            "@" => {
                if let Some(p) = tokens.get(i + 1) {
                    let clean_p = p.trim_start_matches('€');
                    unit_cost_eur = clean_p
                        .parse()
                        .map_err(|_| format!("line {line_no}: invalid buy price `{p}`"))?;
                    i += 2;
                    continue;
                }
            }
            _ => {}
        }
        i += 1;
    }

    let label = label_opt.unwrap_or_else(|| sku.clone());
    Ok(BoughtSku {
        name,
        sku,
        label,
        qty,
        unit_cost_eur,
        line: line_no,
    })
}

fn summarize_must(expr: &str) -> String {
    if expr.starts_with("watertight") {
        "Solid manifold topology".into()
    } else if expr.starts_with("fit(") {
        format!("Calibrated bore fit: {expr}")
    } else if expr.starts_with("no_clash") {
        format!("Zero interference: {expr}")
    } else if expr.starts_with("swing_clear") {
        format!("Kinematic sweep: {expr}")
    } else if expr.starts_with("wall") {
        format!("Minimum wall: {expr}")
    } else if expr.starts_with("hold ") {
        format!("Load strength: {expr}")
    } else {
        expr.to_string()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::{SystemTime, UNIX_EPOCH};

    #[test]
    fn parse_embedded_samples_and_build_scenes() {
        let bdoc = parse_parts(sample_bearing_block_source(), None).expect("parse bearing");
        assert_eq!(bdoc.model_kind, ModelKind::BearingBlock);
        assert_eq!(bdoc.params.len(), 5);
        assert_eq!(bdoc.bought.len(), 2);
        assert_eq!(bdoc.must_rules.len(), 5);
        let bmesh = build_scene_for_doc(&bdoc, &BTreeMap::new(), 0.0).expect("build bearing");
        assert!(bmesh.watertight);
        assert_eq!(bmesh.parts.len(), 4);

        let cdoc = parse_parts(sample_cable_clip_source(), None).expect("parse cable clip");
        assert_eq!(cdoc.model_kind, ModelKind::CableClip);
        assert_eq!(cdoc.params.len(), 4);
        assert_eq!(cdoc.bought.len(), 2);
        let cmesh = build_scene_for_doc(&cdoc, &BTreeMap::new(), 35.0).expect("build clip");
        assert!(cmesh.watertight);
        assert_eq!(cmesh.parts.len(), 4);
    }

    #[test]
    fn surgical_param_rewrite_preserves_comments_and_other_lines() {
        let src = sample_bearing_block_source();
        let rewritten = rewrite_param_in_source(src, "bore_d", 22.34).expect("rewrite bore_d");
        assert!(rewritten.contains(
            "param bore_d = 22.34 mm in 21.80..23.00 step 0.02 \"Bearing seat Ø\""
        ));
        assert!(rewritten.contains("# Parametric dimensions"));
        assert!(rewritten.contains("param pitch  = 54.0 mm"));

        // Exactly 1 line changed!
        let diffs: Vec<_> = src
            .lines()
            .zip(rewritten.lines())
            .filter(|(a, b)| a != b)
            .collect();
        assert_eq!(diffs.len(), 1);

        let doc = parse_parts(&rewritten, None).expect("reparse rewritten");
        let bore = doc.params.iter().find(|p| p.name == "bore_d").unwrap();
        assert!((bore.value - 22.34).abs() < 1e-4);
    }

    #[test]
    fn missing_unit_raises_unit_diagnostic() {
        let bad = "parts 0.1\nparam bore_d = 22.2 in 21..23 \"Seat\"\n";
        let err = parse_parts(bad, None).unwrap_err();
        assert!(err.contains("#UNIT!"), "expected #UNIT! error, got: {err}");
    }

    #[test]
    fn sidecar_save_and_load_roundtrip() {
        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        let model_path = std::env::temp_dir().join(format!("parts_lang_{nanos}_test.parts"));
        let sidecar = SidecarView {
            camera_yaw: Some(1.1),
            camera_pitch: Some(0.5),
            camera_distance: Some(140.0),
            pins: vec![ReviewPin {
                id: "pin-9".into(),
                face: "housing.seat".into(),
                author: "Tester".into(),
                text: "Check press fit".into(),
                resolved: false,
            }],
        };
        save_sidecar(&model_path, &sidecar).expect("save_sidecar");
        let loaded = load_sidecar(&model_path);
        let _ = std::fs::remove_file(model_path.with_extension("view.toml"));

        assert!((loaded.camera_yaw.unwrap() - 1.1).abs() < 1e-4);
        assert_eq!(loaded.pins.len(), 1);
        assert_eq!(loaded.pins[0].face, "housing.seat");
        assert_eq!(loaded.pins[0].text, "Check press fit");
    }

    #[test]
    fn samples_on_disk_match_embedded_and_load_sidecars() {
        let manifest_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
        let samples_dir = manifest_dir.join("../../samples");

        let b_path = samples_dir.join("bearing-block.parts");
        let b_src = std::fs::read_to_string(&b_path).expect("read bearing-block.parts");
        assert_eq!(b_src, sample_bearing_block_source());
        let b_doc = parse_parts(&b_src, Some(&b_path)).expect("parse bearing-block.parts");
        assert_eq!(b_doc.model_kind, ModelKind::BearingBlock);
        let b_sidecar = load_sidecar(&b_path);
        assert_eq!(b_sidecar.pins.len(), 2);
        assert_eq!(b_sidecar.pins[0].face, "housing.seat");

        let c_path = samples_dir.join("cable-clip.parts");
        let c_src = std::fs::read_to_string(&c_path).expect("read cable-clip.parts");
        assert_eq!(c_src, sample_cable_clip_source());
        let c_doc = parse_parts(&c_src, Some(&c_path)).expect("parse cable-clip.parts");
        assert_eq!(c_doc.model_kind, ModelKind::CableClip);
        let c_sidecar = load_sidecar(&c_path);
        assert_eq!(c_sidecar.pins.len(), 2);
        assert_eq!(c_sidecar.pins[0].face, "clamp.insert_bore");
    }
}
