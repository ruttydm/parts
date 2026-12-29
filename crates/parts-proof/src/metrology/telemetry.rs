//! File/stream adapters, independent of OS device enumeration. Feed captured USB
//! keyboard reports, wedge text, delimited readings, or flat JSON lines.
#![forbid(unsafe_code)]
use super::check_zone;
use crate::CheckItem;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CaliperReading {
    pub feature: String,
    pub value_mm: f32,
    pub timestamp_ms: Option<u64>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "source", rename_all = "snake_case")]
pub enum WorkshopTelemetryPacket {
    Caliper(CaliperReading),
    Klipper {
        timestamp_ms: u64,
        nozzle_c: f32,
        bed_c: f32,
        position_mm: [f32; 3],
    },
    Grbl {
        timestamp_ms: u64,
        position_mm: [f32; 3],
        feed_mm_min: f32,
        spindle_rpm: f32,
    },
    LoadCell {
        timestamp_ms: u64,
        force_n: f32,
    },
    ThermalCam {
        timestamp_ms: u64,
        width: u32,
        height: u32,
        temperature_c: Vec<f32>,
    },
}

fn keyboard(bytes: &[u8]) -> Result<String, String> {
    if !bytes.len().is_multiple_of(8) {
        return Err("truncated USB boot keyboard report".into());
    }
    let mut previous = [0; 6];
    let mut text = String::new();
    for report in bytes.as_chunks::<8>().0 {
        if report[1] != 0 || report[0] & !0x22 != 0 {
            return Err("unsupported keyboard modifiers".into());
        }
        let shift = report[0] != 0;
        for &code in &report[2..] {
            if code == 0 || previous.contains(&code) {
                continue;
            }
            let ch = match code {
                4..=29 => char::from(b'a' + code - 4),
                30..=38 if !shift => char::from(b'1' + code - 30),
                89..=97 => char::from(b'1' + code - 89),
                39 | 98 => '0',
                40 | 88 => '\n',
                43 => '\t',
                44 => ' ',
                45 | 86 => '-',
                46 if shift => '+',
                87 => '+',
                54 => ',',
                55 | 99 => '.',
                _ => return Err(format!("unsupported keyboard code {code}")),
            };
            text.push(ch);
        }
        previous.copy_from_slice(&report[2..]);
    }
    Ok(text)
}

fn reading(
    feature: &str,
    value: &str,
    unit: &str,
    time: Option<u64>,
) -> Result<CaliperReading, String> {
    let scale = match unit.trim().to_ascii_lowercase().as_str() {
        "" | "mm" => 1.,
        "in" | "inch" | "inches" => 25.4,
        _ => return Err(format!("unsupported caliper unit {unit}")),
    };
    let value_mm = value
        .trim()
        .parse::<f32>()
        .map_err(|_| "invalid caliper number")?
        * scale;
    if !value_mm.is_finite() {
        return Err("non-finite caliper number".into());
    }
    Ok(CaliperReading {
        feature: feature.to_owned(),
        value_mm,
        timestamp_ms: time,
    })
}

fn quoted(s: &mut &str) -> Result<String, String> {
    *s = s.strip_prefix('"').ok_or("expected JSON string")?;
    let mut out = String::new();
    loop {
        let mut chars = s.chars();
        match chars.next().ok_or("unterminated JSON string")? {
            '"' => {
                *s = chars.as_str().trim_start();
                return Ok(out);
            }
            '\\' => out.push(match chars.next().ok_or("incomplete JSON escape")? {
                c @ ('"' | '/' | '\\') => c,
                'n' => '\n',
                'r' => '\r',
                't' => '\t',
                _ => return Err("unsupported JSON escape".into()),
            }),
            c if c.is_control() => return Err("invalid control character".into()),
            c => out.push(c),
        }
        *s = chars.as_str();
    }
}

fn json(line: &str) -> Result<CaliperReading, String> {
    let mut s = line
        .strip_prefix('{')
        .and_then(|s| s.strip_suffix('}'))
        .ok_or("expected JSON object")?
        .trim();
    let mut fields = BTreeMap::new();
    loop {
        let name = quoted(&mut s)?;
        s = s.strip_prefix(':').ok_or("expected ':'")?.trim_start();
        let val = if s.starts_with('"') {
            quoted(&mut s)?
        } else {
            let end = s.find(',').unwrap_or(s.len());
            let raw = s[..end].trim();
            s = &s[end..];
            if raw != "null" && (raw.starts_with('+') || raw.parse::<f64>().is_err()) {
                return Err("expected scalar JSON number".into());
            }
            raw.to_string()
        };
        if fields.insert(name, val).is_some() {
            return Err("duplicate JSON field".into());
        }
        if s.is_empty() {
            break;
        }
        s = s.strip_prefix(',').ok_or("expected ','")?.trim_start();
    }
    let get = |name: &str| fields.get(name).map(String::as_str);
    let time = get("timestamp_ms")
        .filter(|v| *v != "null")
        .map(str::parse)
        .transpose()
        .map_err(|_| "invalid timestamp")?;
    let value = get("value_mm")
        .or_else(|| get("value"))
        .ok_or("missing value_mm or value")?;
    let unit = get("unit").unwrap_or("mm");
    if get("value_mm").is_some() && (get("value").is_some() || !unit.eq_ignore_ascii_case("mm")) {
        return Err("ambiguous caliper value".into());
    }
    reading(get("feature").unwrap_or(""), value, unit, time)
}

fn text_row(line: &str) -> Result<CaliperReading, String> {
    let line = line.trim();
    if line.starts_with('{') {
        return json(line);
    }
    let columns: Vec<_> = if line.contains([',', ';', '\t']) {
        line.split([',', ';', '\t'])
            .map(|s| s.trim().trim_matches('"'))
            .collect()
    } else {
        line.split_whitespace().collect()
    };
    match columns.as_slice() {
        [value] => {
            let split = value
                .find(|c: char| c.is_ascii_alphabetic())
                .unwrap_or(value.len());
            reading("", &value[..split], &value[split..], None)
        }
        [value, unit] if value.parse::<f32>().is_ok() => reading("", value, unit, None),
        [name, value] => reading(name, value, "mm", None),
        [name, value, unit] => reading(name, value, unit, None),
        // Mitutoyo exports can prefix the reading with a record ID and date/time.
        [id, .., value, unit] => reading(id, value, unit, None),
        _ => Err("invalid caliper record".into()),
    }
}

// Mitutoyo exports vary by template. Match named columns instead of
// mistaking a date, record number or tolerance for the actual reading.
struct CsvHeader {
    value: usize,
    feature: Option<usize>,
    unit: Option<usize>,
    timestamp: Option<usize>,
    millimetres: bool,
}
fn columns(line: &str) -> Vec<&str> {
    line.split([',', ';', '\t'])
        .map(|s| s.trim().trim_matches('"'))
        .collect()
}
impl CsvHeader {
    fn parse(line: &str) -> Option<Self> {
        if line.starts_with('{') {
            return None;
        }
        let names = columns(line);
        let find = |keys: &[&str]| {
            names
                .iter()
                .position(|name| keys.iter().any(|key| name.eq_ignore_ascii_case(key)))
        };
        let value = find(&[
            "measurement",
            "reading",
            "value",
            "value_mm",
            "measured value",
        ])?;
        Some(Self {
            value,
            feature: find(&["feature", "name", "id", "no.", "no"]),
            unit: find(&["unit", "units"]),
            timestamp: find(&["timestamp_ms"]),
            millimetres: names[value].eq_ignore_ascii_case("value_mm"),
        })
    }
    fn read(&self, line: &str) -> Result<CaliperReading, String> {
        let fields = columns(line);
        let field = |i: usize| fields.get(i).copied().ok_or("missing column");
        let timestamp = self
            .timestamp
            .map(field)
            .transpose()?
            .map(str::parse)
            .transpose()
            .map_err(|_| "invalid timestamp")?;
        let unit = self.unit.map(field).transpose()?.unwrap_or("mm");
        if unit.is_empty() || (self.millimetres && !unit.eq_ignore_ascii_case("mm")) {
            return Err("missing or inconsistent units".into());
        }
        reading(
            self.feature.map(field).transpose()?.unwrap_or(""),
            field(self.value)?,
            unit,
            timestamp,
        )
    }
}

pub fn parse_caliper_stream(data: impl AsRef<[u8]>) -> Result<Vec<CaliperReading>, String> {
    let data = data.as_ref();
    let decoded;
    let text = if data.contains(&0) {
        decoded = keyboard(data)?;
        &decoded
    } else {
        std::str::from_utf8(data).map_err(|_| "invalid caliper text")?
    };
    let mut readings = vec![];
    let mut header = None;
    for (i, line) in text.lines().enumerate() {
        let line = line.trim();
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        if readings.is_empty()
            && header.is_none()
            && let Some(csv) = CsvHeader::parse(line)
        {
            header = Some(csv);
            continue;
        }
        let row = match &header {
            Some(csv) => csv.read(line),
            None => text_row(line),
        };
        readings.push(row.map_err(|e| format!("caliper row {}: {e}", i + 1))?);
    }
    if readings.is_empty() {
        return Err("no caliper readings".into());
    }
    Ok(readings)
}

/// Compare one reading to a bilateral size tolerance. None indicates in-spec.
pub fn reconcile_caliper_against_nominal(
    reading: &CaliperReading,
    nominal_mm: f32,
    tolerance_mm: f32,
) -> Option<CheckItem> {
    let mut diagnostics = vec![];
    check_zone(
        &mut diagnostics,
        &reading.feature,
        "Caliper deviation",
        reading.value_mm - nominal_mm,
        tolerance_mm,
    );
    diagnostics.pop()
}
