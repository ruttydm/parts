#![forbid(unsafe_code)]

use parts_geom::{BRepSolid, PartKind, Vec3, ops};
use serde::{Deserialize, Serialize};

const DENSITY_STEEL: f32 = 7.85;
const DENSITY_BRASS: f32 = 8.47;

/// Engineering specification for an off-the-shelf hardware SKU in the Open Hardware Pack.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct HardwareSpec {
    pub sku: &'static str,
    pub label: &'static str,
    pub material: &'static str,
    pub od_mm: f32,
    pub id_mm: f32,
    pub length_mm: f32,
    pub pilot_d_mm: f32,
    pub clearance_d_mm: f32,
    pub head_d_mm: f32,
    pub head_h_mm: f32,
    pub unit_cost_eur: f32,
    pub color: [f32; 3],
    pub density_g_cm3: f32,
}

const CATALOG: &[HardwareSpec] = &[
    HardwareSpec {
        sku: "skf/608-2rs",
        label: "SKF 608-2RS Deep Groove Ball Bearing",
        material: "100Cr6 Bearing Steel",
        od_mm: 22.0,
        id_mm: 8.0,
        length_mm: 7.0,
        pilot_d_mm: 22.20,
        clearance_d_mm: 22.30,
        head_d_mm: 22.0,
        head_h_mm: 7.0,
        unit_cost_eur: 2.40,
        color: [0.68, 0.72, 0.77],
        density_g_cm3: DENSITY_STEEL,
    },
    HardwareSpec {
        sku: "ruthex/rx-m3x5.7",
        label: "Ruthex M3×5.7 Heat-Set Insert",
        material: "CW614N Brass",
        od_mm: 4.6,
        id_mm: 3.0,
        length_mm: 5.7,
        pilot_d_mm: 4.14,
        clearance_d_mm: 3.4,
        head_d_mm: 4.6,
        head_h_mm: 5.7,
        unit_cost_eur: 0.14,
        color: [0.85, 0.67, 0.25],
        density_g_cm3: DENSITY_BRASS,
    },
    HardwareSpec {
        sku: "ruthex/rx-m2.5x4",
        label: "Ruthex M2.5×4.0 Heat-Set Insert",
        material: "CW614N Brass",
        od_mm: 3.9,
        id_mm: 2.5,
        length_mm: 4.0,
        pilot_d_mm: 3.34,
        clearance_d_mm: 2.8,
        head_d_mm: 3.9,
        head_h_mm: 4.0,
        unit_cost_eur: 0.12,
        color: [0.85, 0.67, 0.25],
        density_g_cm3: DENSITY_BRASS,
    },
    HardwareSpec {
        sku: "din912/m4x12",
        label: "M4×12 Socket Head Cap Screw",
        material: "12.9 Oxide Steel",
        od_mm: 4.0,
        id_mm: 0.0,
        length_mm: 12.0,
        pilot_d_mm: 4.4,
        clearance_d_mm: 4.5,
        head_d_mm: 7.0,
        head_h_mm: 4.0,
        unit_cost_eur: 0.18,
        color: [0.22, 0.24, 0.28],
        density_g_cm3: DENSITY_STEEL,
    },
    HardwareSpec {
        sku: "din912/m3x10",
        label: "M3×10 Socket Head Cap Screw",
        material: "12.9 Oxide Steel",
        od_mm: 3.0,
        id_mm: 0.0,
        length_mm: 10.0,
        pilot_d_mm: 3.3,
        clearance_d_mm: 3.4,
        head_d_mm: 5.5,
        head_h_mm: 3.0,
        unit_cost_eur: 0.12,
        color: [0.22, 0.24, 0.28],
        density_g_cm3: DENSITY_STEEL,
    },
    HardwareSpec {
        sku: "din912/m3x20",
        label: "M3×20 Socket Head Cap Screw",
        material: "12.9 Oxide Steel",
        od_mm: 3.0,
        id_mm: 0.0,
        length_mm: 20.0,
        pilot_d_mm: 3.3,
        clearance_d_mm: 3.4,
        head_d_mm: 5.5,
        head_h_mm: 3.0,
        unit_cost_eur: 0.14,
        color: [0.22, 0.24, 0.28],
        density_g_cm3: DENSITY_STEEL,
    },
    #[allow(clippy::approx_constant)]
    HardwareSpec {
        sku: "din6325/d3x16-steel",
        label: "DIN 6325 Ø3×16 Hardened Steel Dowel Pin",
        material: "Hardened Steel",
        od_mm: 3.0,
        id_mm: 0.0,
        length_mm: 16.0,
        pilot_d_mm: 3.14,
        clearance_d_mm: 3.2,
        head_d_mm: 3.0,
        head_h_mm: 16.0,
        unit_cost_eur: 0.16,
        color: [0.76, 0.78, 0.82],
        density_g_cm3: DENSITY_STEEL,
    },
];

pub fn all_hardware_specs() -> &'static [HardwareSpec] {
    CATALOG
}

pub fn lookup_sku(sku: &str) -> Option<&'static HardwareSpec> {
    let norm = sku.trim().to_ascii_lowercase();
    CATALOG.iter().find(|s| s.sku == norm)
}

impl HardwareSpec {
    /// Whether this SKU is a heat-set threaded insert.
    pub fn is_insert(&self) -> bool {
        self.sku.starts_with("ruthex/")
    }

    /// Whether this SKU is a socket head cap screw.
    pub fn is_screw(&self) -> bool {
        self.sku.starts_with("din912/")
    }

    /// Whether this SKU is a bearing.
    pub fn is_bearing(&self) -> bool {
        self.sku.starts_with("skf/")
    }

    /// Build an exact analytic revolved/cylindrical `BRepSolid` for this hardware SKU,
    /// positioned at `at_pos` and oriented along `axis` (default `+Z`).
    ///
    /// Convention for `at_pos` (entry plane of seat along `axis`):
    /// - Screws (`din912/*`): head sits above `at_pos` (`z in [0.05, head_h + 0.05]`), shank extends
    ///   downward into the bore (`z in [-length, 0.05]`) with slight clearance from `clearance_d_mm`.
    /// - Heat-set inserts (`ruthex/*`): knurled sleeve seats cleanly down into the pilot bore
    ///   (`z in [-length, -0.05]`) with core body diameter clearing `pilot_d_mm`.
    /// - Bearings (`skf/*`): annular race sits centered into the seat (`z in [-length, -0.04]`).
    /// - Dowel pins (`din6325/*`): chamfered cylindrical pin extends from `z = -length * 0.5` to `+length * 0.5`.
    pub fn build_brep_solid(&self, name: &str, at_pos: Vec3, axis: Vec3) -> BRepSolid {
        let local = if self.is_bearing() {
            let r_in = (self.id_mm * 0.5).max(1.0);
            let r_out = self.od_mm * 0.5;
            let c = 0.35_f32.min((r_out - r_in) * 0.15);
            let z0 = -self.length_mm - 0.04;
            let z1 = -0.04;
            let prof = [
                (r_in + c, z0),
                (r_out - c, z0),
                (r_out, z0 + c),
                (r_out, z1 - c),
                (r_out - c, z1),
                (r_in + c, z1),
                (r_in, z1 - c),
                (r_in, z0 + c),
            ];
            ops::revolve(&prof, 360.0, name).expect("bearing revolve")
        } else if self.is_insert() {
            // Core brass body diameter clears drawn pilot_d_mm by 0.08 mm radially so seated
            // assemblies remain clash-free while preserving realistic knurled insert geometry.
            let r_in = (self.id_mm * 0.44).max(0.8);
            let r_core = (self.pilot_d_mm * 0.5 - 0.08).max(r_in + 0.35);
            let r_groove = (r_core - 0.18).max(r_in + 0.20);
            let r_lead = (r_core - 0.14).max(r_in + 0.22);
            let h = self.length_mm;
            let z0 = -h - 0.04;
            let prof = [
                (r_in, z0),
                (r_lead, z0),
                (r_lead, z0 + h * 0.20),
                (r_core, z0 + h * 0.26),
                (r_core, z0 + h * 0.50),
                (r_groove, z0 + h * 0.56),
                (r_groove, z0 + h * 0.66),
                (r_core, z0 + h * 0.72),
                (r_core, z0 + h - 0.22),
                (r_lead, z0 + h),
                (r_in, z0 + h),
            ];
            ops::revolve(&prof, 360.0, name).expect("insert revolve")
        } else if self.is_screw() {
            let r_shank = (self.od_mm * 0.5 - 0.08).max(0.8);
            let r_head = (self.head_d_mm * 0.5 - 0.05).max(r_shank + 0.5);
            let head_h = self.head_h_mm;
            let shank_l = self.length_mm;
            let z_seat = 0.05;
            let prof = [
                (0.0, z_seat - shank_l),
                (r_shank - 0.25, z_seat - shank_l),
                (r_shank, z_seat - shank_l + 0.25),
                (r_shank, z_seat),
                (r_head, z_seat),
                (r_head, z_seat + head_h - 0.25),
                (r_head - 0.25, z_seat + head_h),
                (0.0, z_seat + head_h),
            ];
            ops::revolve(&prof, 360.0, name).expect("screw revolve")
        } else {
            // Dowel pin or generic cylindrical hardware
            let r = (self.od_mm * 0.5 - 0.04).max(0.5);
            let h = self.length_mm;
            let c = 0.30_f32.min(r * 0.25).min(h * 0.1);
            let z0 = -h * 0.5;
            let z1 = h * 0.5;
            let prof = [
                (0.0, z0),
                (r - c, z0),
                (r, z0 + c),
                (r, z1 - c),
                (r - c, z1),
                (0.0, z1),
            ];
            ops::revolve(&prof, 360.0, name)
                .unwrap_or_else(|_| ops::cylinder_solid(self.od_mm, self.length_mm, name).unwrap())
        };

        let oriented = orient_from_z(&local, axis);
        let placed = ops::translate(&oriented, at_pos.x, at_pos.y, at_pos.z);
        let explode = if axis.len() > 1e-5 {
            axis.normalize().scale(22.0)
        } else {
            Vec3::new(0.0, 0.0, 22.0)
        };
        placed.with_meta(
            self.label,
            self.material,
            PartKind::Bought {
                sku: self.sku.to_string(),
            },
            self.color,
            explode,
            self.density_g_cm3,
        )
    }
}

fn orient_from_z(solid: &BRepSolid, axis: Vec3) -> BRepSolid {
    let ax = if axis.len() > 1e-5 {
        axis.normalize()
    } else {
        Vec3::Z
    };
    if ax.z > 0.999 {
        solid.clone()
    } else if ax.z < -0.999 {
        ops::rotate_xyz(solid, 180.0, 0.0, 0.0)
    } else if ax.x > 0.999 {
        ops::rotate_xyz(solid, 0.0, 90.0, 0.0)
    } else if ax.x < -0.999 {
        ops::rotate_xyz(solid, 0.0, -90.0, 0.0)
    } else if ax.y > 0.999 {
        ops::rotate_xyz(solid, -90.0, 0.0, 0.0)
    } else if ax.y < -0.999 {
        ops::rotate_xyz(solid, 90.0, 0.0, 0.0)
    } else {
        // General orientation using spherical angles (theta around Y, phi around Z)
        let tilt_deg = ax.z.clamp(-1.0, 1.0).acos().to_degrees();
        let yaw_deg = ax.y.atan2(ax.x).to_degrees();
        let s1 = ops::rotate_xyz(solid, 0.0, tilt_deg, 0.0);
        ops::rotate_xyz(&s1, 0.0, 0.0, yaw_deg)
    }
}
