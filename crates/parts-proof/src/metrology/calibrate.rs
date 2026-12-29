//! Estimate measured/nominal scale and symmetric lost motion from axis-facing
//! planes. A static scan cannot distinguish backlash from other width offsets.
#![forbid(unsafe_code)]
use super::{ScanDiffReport, icp::solve};
use crate::{BoreCalibration, BoreOrientation, CalibrationProfile};
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MachineCalibrationFit {
    pub profile: CalibrationProfile,
    /// None means the scan did not constrain this axis.
    pub scale_xyz: [Option<f32>; 3],
    /// Signed width bias after removing scale. Requires several distinct widths.
    pub xy_backlash_mm: [Option<f32>; 2],
    pub parts_lock_patch: String,
}

fn axis_fit(report: &ScanDiffReport, i: usize) -> (Option<f32>, Option<f32>) {
    let mut a = [[0.; 3]; 3];
    let mut b = [0.; 3];
    let mut signs = [0; 2];
    let mut span = [(f32::INFINITY, f32::NEG_INFINITY); 2];
    let mut min = f32::INFINITY;
    let mut max = f32::NEG_INFINITY;
    for p in &report.points {
        let n = p.normal.to_array()[i];
        if n.abs() < 0.99999
            || report
                .gdt
                .cylinders
                .iter()
                .any(|c| c.is_bore && c.face_id == p.face_id)
        {
            continue;
        }
        let x = p.nominal.to_array()[i];
        min = min.min(x);
        max = max.max(x);
        let side = usize::from(n > 0.);
        signs[side] += 1;
        span[side].0 = span[side].0.min(x);
        span[side].1 = span[side].1.max(x);
        super::icp::accumulate(
            &mut a,
            &mut b,
            [1., x, n.signum() * 0.5],
            p.aligned.to_array()[i] - x,
        );
    }
    if signs.iter().any(|&s| s < 3) || max - min < 1e-4 {
        return (None, None);
    }
    if i < 2
        && span.iter().any(|(lo, hi)| hi - lo > 0.001)
        && let Some([_, s, w]) = solve(a, b)
    {
        return (Some(1. + s as f32), Some(w as f32));
    }
    // With only two opposing surfaces, width and scale are confounded.
    let denom = a[1][1] - a[0][1].powi(2) / a[0][0];
    if denom <= 1e-8 {
        return (None, None);
    }
    let s = (b[1] - a[0][1] * b[0] / a[0][0]) / denom;
    (Some(1. + s as f32), None)
}

pub fn fit_machine_calibration_from_scan(
    report: &ScanDiffReport,
    base: &CalibrationProfile,
) -> Result<MachineCalibrationFit, String> {
    let axes = [0, 1, 2].map(|i| axis_fit(report, i));
    let scale_xyz = axes.map(|t| t.0);
    let xy_backlash_mm = [axes[0].1, axes[1].1];
    let mut profile = base.clone();
    let mut patch = String::from("[metrology]\n");
    for (name, value) in [
        "scale_x",
        "scale_y",
        "scale_z",
        "backlash_x_mm",
        "backlash_y_mm",
    ]
    .into_iter()
    .zip(scale_xyz.into_iter().chain(xy_backlash_mm))
    {
        if let Some(v) = value {
            if !v.is_finite() || (name.starts_with("scale") && v <= 0.) {
                return Err("invalid scale or width estimate".into());
            }
            patch.push_str(&format!("{name} = {v:.7}\n"));
        }
    }
    let mut observed = false;
    for orient in [
        BoreOrientation::Vertical,
        BoreOrientation::Horizontal,
        BoreOrientation::Angled,
    ] {
        let errors: Vec<_> = report
            .gdt
            .cylinders
            .iter()
            .filter(|c| c.is_bore && c.orientation == orient)
            .map(|c| -c.diameter_error_mm)
            .collect();
        if errors.is_empty() {
            continue;
        }
        observed = true;
        let offset = errors.iter().sum::<f32>() / errors.len() as f32;
        // A single scan does not measure between-build repeatability.
        let repeat = base
            .bore_calibration_for(orient)
            .ok_or_else(|| format!("{} repeatability unavailable", orient.as_str()))?
            .repeatability_mm;
        let cal = BoreCalibration::new(offset, repeat);
        if !cal.is_valid() {
            return Err("invalid bore calibration".into());
        }
        match orient {
            BoreOrientation::Vertical => {
                profile.vertical_bore = Some(cal);
                profile.xy_hole_shrink_mm = offset;
            }
            BoreOrientation::Horizontal => profile.horizontal_bore = Some(cal),
            BoreOrientation::Angled => profile.angled_bore = Some(cal),
        }
        patch.push_str(&format!(
            "{}_bore_undersize_mm = {offset:.6}\n",
            orient.as_str()
        ));
    }
    if !observed && scale_xyz.iter().all(Option::is_none) {
        return Err("scan does not constrain calibration".into());
    }
    Ok(MachineCalibrationFit {
        profile,
        scale_xyz,
        xy_backlash_mm,
        parts_lock_patch: patch,
    })
}
