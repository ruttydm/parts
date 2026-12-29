//! Deterministic .parttest qualification. Each cell rebuilds the swept design
//! with thermally perturbed length parameters. Mass is measured at reference
//! temperature because thermal expansion does not add material.
#![forbid(unsafe_code)]
use crate::{
    CTE_PETG_PER_K, CalibrationProfile, DiagnosticCode, ProofOptions, Severity,
    default_calibration, evaluate_with_options,
};
use parts_lang::{PartDoc, UnitDim, build_scene_for_doc, parse_parts, units::parse_unit_token};
use serde::{Deserialize, Serialize};
use std::{
    collections::BTreeMap,
    path::{Path, PathBuf},
};

#[derive(Clone, Debug, Serialize, Deserialize)]
pub enum TestAssertion {
    AllChecksPass,
    MaxMassG(f32),
    MinWallMm(f32),
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ParameterSweep {
    pub name: String,
    pub unit: String,
    pub values: Vec<f32>,
}
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct TestSuite {
    pub name: String,
    pub target: PathBuf,
    pub temperatures_c: Vec<f32>,
    pub printers: Vec<String>,
    pub sweeps: Vec<ParameterSweep>,
    pub assertions: Vec<TestAssertion>,
}

#[derive(Clone, Debug)]
pub struct PrinterCorner {
    pub calibration: CalibrationProfile,
    pub alpha_per_k: f32,
}
#[derive(Clone, Debug)]
pub struct TestBenchOptions {
    pub printers: BTreeMap<String, PrinterCorner>,
    pub default_printer: String,
    pub reference_temp_c: f32,
    pub proof: ProofOptions,
}
impl Default for TestBenchOptions {
    fn default() -> Self {
        let default_printer = String::from("bambu-p1s-petg");
        Self {
            printers: BTreeMap::from([(
                default_printer.clone(),
                PrinterCorner {
                    calibration: default_calibration(),
                    alpha_per_k: CTE_PETG_PER_K as f32,
                },
            )]),
            default_printer,
            reference_temp_c: 20.,
            proof: ProofOptions::default(),
        }
    }
}
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct TestCaseReport {
    pub name: String,
    pub printer: String,
    pub temp_c: f32,
    pub swept: BTreeMap<String, f32>,
    pub thermal_scale: Option<f32>,
    pub mass_g: Option<f32>,
    pub min_wall_mm: Option<f32>,
    pub passed: bool,
    pub failures: Vec<String>,
    /// Smallest dimensionless fractional headroom of numeric assertions.
    pub worst_case_margin: Option<f32>,
}
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct TestSuiteReport {
    pub name: String,
    pub total_cases: usize,
    pub passed: usize,
    pub failed: usize,
    pub worst_case_margin: Option<f32>,
    pub cases: Vec<TestCaseReport>,
}

fn string(s: &str) -> Result<String, String> {
    s.trim()
        .strip_prefix('"')
        .and_then(|v| v.strip_suffix('"'))
        .filter(|s| !s.trim().is_empty() && !s.contains('"'))
        .map(str::to_owned)
        .ok_or_else(|| format!("expected nonempty quoted string, got {s}"))
}
fn number(s: &str) -> Result<f32, String> {
    s.trim()
        .parse::<f32>()
        .ok()
        .filter(|v| v.is_finite())
        .ok_or_else(|| format!("expected finite number, got {s}"))
}
fn positive(s: &str) -> Result<f32, String> {
    let x = number(s)?;
    if x <= 0. {
        return Err("assertion limit must be positive".into());
    }
    Ok(x)
}
fn assignment(s: &str) -> Result<(&str, Vec<&str>), String> {
    let (name, values) = s.split_once('=').ok_or("expected axis = [values]")?;
    let values = values
        .trim()
        .strip_prefix('[')
        .and_then(|v| v.strip_suffix(']'))
        .ok_or("expected [values]")?;
    let items: Vec<_> = values.split(',').map(str::trim).collect();
    if items.iter().any(|v| v.is_empty()) {
        return Err("empty matrix value".into());
    }
    Ok((name.trim(), items))
}
fn parse_line(suite: &mut TestSuite, line: &str) -> Result<(), String> {
    if let Some(s) = line.strip_prefix("suite ")
        && suite.name.is_empty()
    {
        suite.name = string(s)?;
    } else if let Some(s) = line.strip_prefix("target ")
        && suite.target.as_os_str().is_empty()
    {
        suite.target = string(s)?.into();
    } else if let Some(s) = line.strip_prefix("matrix ") {
        let (axis, vals) = assignment(s)?;
        match axis {
            "temp_c" if suite.temperatures_c.is_empty() => {
                suite.temperatures_c = vals.into_iter().map(number).collect::<Result<_, _>>()?
            }
            "printer" if suite.printers.is_empty() => {
                suite.printers = vals.into_iter().map(string).collect::<Result<_, _>>()?
            }
            _ => return Err(format!("unknown or duplicate matrix axis {axis}")),
        }
    } else if let Some(s) = line.strip_prefix("sweep param ") {
        let (name, vals) = assignment(s)?;
        if name.is_empty()
            || name.contains(char::is_whitespace)
            || suite.sweeps.iter().any(|p| p.name == name)
        {
            return Err("invalid or duplicate sweep name".into());
        }
        let mut sweep = ParameterSweep {
            name: name.into(),
            unit: String::new(),
            values: Vec::new(),
        };
        for raw in vals {
            let mut fields = raw.split_whitespace();
            let value = number(fields.next().ok_or("missing value")?)?;
            let unit = fields.next().ok_or("#UNIT! sweep values require units")?;
            if fields.next().is_some() || (!sweep.unit.is_empty() && sweep.unit != unit) {
                return Err("#UNIT! inconsistent sweep units".into());
            }
            sweep.unit = unit.into();
            sweep.values.push(value);
        }
        suite.sweeps.push(sweep);
    } else if let Some(s) = line.strip_prefix("assert ") {
        let assertion = match s.split_whitespace().collect::<Vec<_>>().as_slice() {
            ["all_checks_pass"] => TestAssertion::AllChecksPass,
            ["max_mass_g", "<=", v] => TestAssertion::MaxMassG(positive(v)?),
            ["min_wall_mm", ">=", v] => TestAssertion::MinWallMm(positive(v)?),
            _ => return Err(format!("unknown assertion {s}")),
        };
        suite.assertions.push(assertion);
    } else {
        return Err(format!("unexpected or duplicate declaration: {line}"));
    }
    Ok(())
}

pub fn parse_parttest(source: &str) -> Result<TestSuite, String> {
    let mut suite = TestSuite {
        name: String::new(),
        target: PathBuf::new(),
        temperatures_c: vec![],
        printers: vec![],
        sweeps: vec![],
        assertions: vec![],
    };
    for (i, raw) in source.lines().enumerate() {
        let mut quoted = false;
        let line = raw
            .split(|c| {
                if c == '"' {
                    quoted = !quoted
                }
                c == '#' && !quoted
            })
            .next()
            .unwrap()
            .trim();
        if !line.is_empty() {
            parse_line(&mut suite, line).map_err(|e| format!(".parttest line {}: {e}", i + 1))?;
        }
    }
    if suite.name.is_empty() || suite.target.as_os_str().is_empty() || suite.assertions.is_empty() {
        return Err("suite, target and at least one assertion required".into());
    }
    Ok(suite)
}

fn evaluate_case(
    case: &mut TestCaseReport,
    doc: &PartDoc,
    suite: &TestSuite,
    options: &TestBenchOptions,
) -> Result<(), String> {
    let profile = options
        .printers
        .get(&case.printer)
        .ok_or_else(|| format!("#CAL! missing calibration for {}", case.printer))?;
    let scale = 1. + profile.alpha_per_k * (case.temp_c - options.reference_temp_c);
    if scale <= 0. || !scale.is_finite() || case.temp_c < -273.15 {
        return Err("invalid thermal corner".into());
    }
    case.thermal_scale = Some(scale);
    let mut params = doc.current_params();
    for sweep in &suite.sweeps {
        let param = doc
            .params
            .iter()
            .find(|p| p.name == sweep.name)
            .ok_or_else(|| format!("#REF! unknown parameter {}", sweep.name))?;
        let x = case.swept[&sweep.name];
        if sweep.unit != param.unit {
            return Err(format!("#UNIT! {} requires {}", sweep.name, param.unit));
        }
        if !x.is_finite() || x < param.min || x > param.max {
            return Err(format!(
                "{} outside {}..{}",
                param.name, param.min, param.max
            ));
        }
        params.insert(param.name.clone(), x);
    }
    let nominal = build_scene_for_doc(doc, &params, 0.)?;
    let mass = nominal.total_mass_g;
    case.mass_g = Some(mass);
    for p in &doc.params {
        if let Some((UnitDim::Length, _)) = parse_unit_token(&p.unit) {
            params.insert(p.name.clone(), params[&p.name] * scale);
        }
    }
    let mesh = if scale == 1. {
        nominal
    } else {
        build_scene_for_doc(doc, &params, 0.)?
    };
    let proof = evaluate_with_options(doc, &mesh, &params, &profile.calibration, &options.proof);
    let wall = proof.min_wall_mm;
    case.min_wall_mm = Some(wall);
    // An unresolved or invalid model cannot establish even a numeric assertion.
    let all_checks = suite
        .assertions
        .iter()
        .any(|a| matches!(a, TestAssertion::AllChecksPass));
    for check in &proof.checks {
        if check.severity == Severity::Fail
            && (all_checks
                || matches!(
                    check.code,
                    DiagnosticCode::Unit
                        | DiagnosticCode::Ref
                        | DiagnosticCode::Solid
                        | DiagnosticCode::Cal
                ))
        {
            case.failures
                .push(format!("{} {}", check.code.as_str(), check.detail));
        }
    }
    for assertion in &suite.assertions {
        let (margin, message) = match assertion {
            TestAssertion::AllChecksPass => continue,
            TestAssertion::MaxMassG(limit) => (
                (limit - mass) / limit,
                format!("mass {mass:.4} g exceeds {limit} g"),
            ),
            TestAssertion::MinWallMm(limit) => (
                (wall - limit) / limit,
                format!("wall {wall:.4} mm below {limit} mm"),
            ),
        };
        if !margin.is_finite() {
            return Err("numeric assertion could not be evaluated".into());
        }
        if margin < 0. {
            case.failures.push(message)
        }
        case.worst_case_margin = Some(case.worst_case_margin.map_or(margin, |m| m.min(margin)));
    }
    Ok(())
}

pub fn run_test_suite(suite: &TestSuite, base_dir: &Path) -> Result<TestSuiteReport, String> {
    run_test_suite_with_options(suite, base_dir, &TestBenchOptions::default())
}
pub fn run_parttest(path: impl AsRef<Path>) -> Result<TestSuiteReport, String> {
    let path = path.as_ref();
    let source = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
    run_test_suite(
        &parse_parttest(&source)?,
        path.parent().unwrap_or(Path::new(".")),
    )
}
pub fn run_test_suite_with_options(
    suite: &TestSuite,
    base_dir: &Path,
    options: &TestBenchOptions,
) -> Result<TestSuiteReport, String> {
    let target = base_dir.join(&suite.target);
    let source =
        std::fs::read_to_string(&target).map_err(|e| format!("{}: {e}", target.display()))?;
    let doc = parse_parts(&source, Some(&target))?;
    let mut temps = suite.temperatures_c.clone();
    if temps.is_empty() {
        temps.push(options.reference_temp_c)
    }
    let mut printers = suite.printers.clone();
    if printers.is_empty() {
        printers.push(options.default_printer.clone())
    }
    let total_cases = suite
        .sweeps
        .iter()
        .map(|s| s.values.len())
        .chain([temps.len(), printers.len()])
        .try_fold(1_usize, |n, w| n.checked_mul(w))
        .ok_or("matrix size overflow")?;
    if total_cases == 0 || suite.assertions.is_empty() {
        return Err("empty matrix or assertion list".into());
    }
    let mut cases = Vec::new();
    for index in 0..total_cases {
        let mut rem = index;
        let mut swept = BTreeMap::new();
        for sweep in suite.sweeps.iter().rev() {
            let width = sweep.values.len();
            swept.insert(sweep.name.clone(), sweep.values[rem % width]);
            rem /= width;
        }
        let printer = printers[rem % printers.len()].clone();
        let temp_c = temps[rem / printers.len()];
        let mut name = format!("{} · {printer} · {temp_c} °C", index + 1);
        for sweep in &suite.sweeps {
            name.push_str(&format!(
                " · {}={} {}",
                sweep.name, swept[&sweep.name], sweep.unit
            ));
        }
        let mut case = TestCaseReport {
            name,
            printer,
            temp_c,
            swept,
            thermal_scale: None,
            mass_g: None,
            min_wall_mm: None,
            passed: false,
            failures: vec![],
            worst_case_margin: None,
        };
        if let Err(e) = evaluate_case(&mut case, &doc, suite, options) {
            case.failures.push(e)
        }
        case.passed = case.failures.is_empty();
        cases.push(case);
    }
    let passed = cases.iter().filter(|c| c.passed).count();
    let worst_case_margin = cases
        .iter()
        .filter_map(|c| c.worst_case_margin)
        .reduce(f32::min);
    Ok(TestSuiteReport {
        name: suite.name.clone(),
        total_cases,
        passed,
        failed: total_cases - passed,
        worst_case_margin,
        cases,
    })
}

fn escape(s: &str) -> String {
    s.chars()
        .filter(|&c| {
            matches!(c, '\n' | '\r' | '\t') || c >= ' ' && c != '\u{fffe}' && c != '\u{ffff}'
        })
        .collect::<String>()
        .replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
        .replace('"', "&quot;")
        .replace('\'', "&apos;")
}
pub fn to_junit_xml(report: &TestSuiteReport) -> String {
    let name = escape(&report.name);
    let mut xml = format!(
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<testsuite name=\"{name}\" tests=\"{}\" failures=\"{}\" errors=\"0\">\n",
        report.total_cases, report.failed
    );
    for case in &report.cases {
        xml.push_str(&format!(
            "  <testcase classname=\"{name}\" name=\"{}\">",
            escape(&case.name)
        ));
        if !case.passed {
            let reason = escape(&case.failures.join(" | "));
            xml.push_str(&format!("<failure message=\"{reason}\">{reason}</failure>"));
        }
        xml.push_str("</testcase>\n");
    }
    xml.push_str("</testsuite>\n");
    xml
}
