//! Representative cell data at beginning of life. Except for the cited fits,
//! these are engineering priors, not manufacturer specifications or ARC fits.
use serde::{Deserialize, Serialize};

pub(super) const R: f64 = 8.314_462_618;
pub(super) const T_REF: f64 = 298.15;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum CellChemistry {
    Nmc811Cyl21700,
    Nmc811Pouch,
    Nca18650,
    LfpPrismatic,
    Lfp21700,
    LiPoDrone,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct CellProperties {
    pub capacity_ah: f64,
    pub mass_kg: f64,
    /// Stack thickness, width, height. Cylinders use diameter, diameter, length.
    pub size_mm: [f64; 3],
    pub cp_j_kg_k: f64,
    pub k_in_plane_w_m_k: f64,
    pub k_through_plane_w_m_k: f64,
    /// Negative then positive electrode. Effective transport times R²/D
    /// at 25 °C and exchange currents expressed in multiples of 1C.
    pub diffusion_time_s: [f64; 2],
    pub exchange_rate_c: [f64; 2],
    pub max_concentration_mol_m3: [f64; 2],
    pub resistance_ohm: f64,
    pub resistance_ea_j_mol: f64,
    pub cutoff_v: f64,
    pub charge_limit_v: f64,
    pub breathing_strain: f64,
    pub cycle_strain_1000: f64,
    pub pressure_limit_mpa: f64,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct Reaction {
    pub frequency_hz: f64,
    pub ea_j_mol: f64,
    /// Per kg of reactant. Multiply by effective loading for J/kg of cell.
    pub heat_j_kg: f64,
}

impl Reaction {
    pub fn rate_per_s(self, temp_c: f64) -> f64 {
        self.frequency_hz * (-self.ea_j_mol / (R * (temp_c + 273.15))).exp()
    }
}

/// SEI, negative, positive, electrolyte. Hatchard/Kim family reference
/// parameters as tabulated by Melcher et al., doi:10.3390/en9040292,
/// <https://cn.comsol.com/paper/download/360401/melcher_presentation.pdf#page=21>
/// These four published reactions do not include an electrical short.
pub const REFERENCE_REACTIONS: [Reaction; 4] = [
    Reaction {
        frequency_hz: 1.667e15,
        ea_j_mol: 135080.,
        heat_j_kg: 257000.,
    },
    Reaction {
        frequency_hz: 2.5e13,
        ea_j_mol: 135080.,
        heat_j_kg: 1714000.,
    },
    Reaction {
        frequency_hz: 6.667e13,
        ea_j_mol: 139600.,
        heat_j_kg: 314000.,
    },
    Reaction {
        frequency_hz: 5.14e25,
        ea_j_mol: 274000.,
        heat_j_kg: 155000.,
    },
];

impl CellChemistry {
    pub fn properties(self) -> CellProperties {
        use CellChemistry::*;
        // Thermal conductivity along foils and across the stack respectively.
        let (
            capacity_ah,
            mass_kg,
            size_mm,
            cp_j_kg_k,
            k_in_plane_w_m_k,
            k_through_plane_w_m_k,
            resistance_ohm,
        ) = match self {
            Nmc811Cyl21700 => (5., 0.070, [21., 21., 70.], 1000., 26., 0.9, 0.013),
            Nmc811Pouch => (10., 0.188, [8., 90., 135.], 1020., 24., 0.65, 0.0045),
            Nca18650 => (3.4, 0.048, [18., 18., 65.], 970., 25., 0.85, 0.020),
            LfpPrismatic => (100., 1.95, [48., 174., 133.], 1100., 23., 0.8, 0.00055),
            Lfp21700 => (3.2, 0.067, [21., 21., 70.], 1060., 22., 0.95, 0.012),
            LiPoDrone => (2.2, 0.055, [7., 35., 105.], 1010., 27., 0.7, 0.003),
        };
        let (breathing_strain, cycle_strain_1000, pressure_limit_mpa) = match self {
            Nmc811Pouch => (0.025, 0.065, 0.25),
            LiPoDrone => (0.035, 0.085, 0.15),
            LfpPrismatic => (0.015, 0.04, 0.35),
            // Casing limits free external diameter growth.
            _ => (0.002, 0.006, 0.6),
        };
        let (diffusion_time_s, exchange_rate_c, cathode_capacity) = match self {
            Nmc811Cyl21700 | Nmc811Pouch => (
                [5.86e-6_f64.powi(2) / 3.3e-14, 5.22e-6_f64.powi(2) / 2.0e-14],
                [1.8, 2.4],
                51545.,
            ),
            Nca18650 => ([1150., 1450.], [1.6, 2.1], 49000.),
            LfpPrismatic | Lfp21700 => ([950., 1050.], [2.0, 1.9], 22800.),
            LiPoDrone => ([280., 350.], [4.5, 5.0], 51000.),
        };
        CellProperties {
            diffusion_time_s,
            exchange_rate_c,
            max_concentration_mol_m3: [29603., cathode_capacity],
            capacity_ah,
            mass_kg,
            size_mm,
            cp_j_kg_k,
            k_in_plane_w_m_k,
            k_through_plane_w_m_k,
            resistance_ohm,
            breathing_strain,
            cycle_strain_1000,
            pressure_limit_mpa,
            resistance_ea_j_mol: if self.is_lfp() { 19500. } else { 16500. },
            cutoff_v: if self.is_lfp() {
                2.
            } else if self == LiPoDrone {
                3.
            } else {
                2.5
            },
            charge_limit_v: if self.is_lfp() { 3.65 } else { 4.2 },
        }
    }

    pub(super) fn is_lfp(self) -> bool {
        matches!(self, Self::Lfp21700 | Self::LfpPrismatic)
    }

    pub(super) fn cylindrical(self) -> bool {
        matches!(self, Self::Lfp21700 | Self::Nmc811Cyl21700 | Self::Nca18650)
    }

    pub fn r0_ohm(self, soc: f64, temp_c: f64) -> f64 {
        let p = self.properties();
        let s = soc.clamp(0., 1.);
        p.resistance_ohm
            * (1. + 0.85 * (1. - s).powi(5) + 0.12 * s.powi(6))
            * (p.resistance_ea_j_mol / R * ((temp_c + 273.15).recip() - T_REF.recip())).exp()
    }

    /// Approximate entropy profiles at 10% intervals, microvolts/K.
    /// Graphite staging shape informed by doi:10.3390/e27040364.
    pub fn dudt_v_k(self, soc: f64) -> f64 {
        use CellChemistry::*;
        let uv = match self {
            Nmc811Cyl21700 | Nmc811Pouch => [
                -420., -250., -100., 35., 85., 60., -20., -45., -30., -20., -60.,
            ],
            Nca18650 => [
                -390., -240., -110., 25., 70., 45., -25., -60., -55., -40., -90.,
            ],
            LfpPrismatic | Lfp21700 => {
                [-320., -185., -80., 10., 55., 60., 25., 10., 0., -15., -60.]
            }
            LiPoDrone => [
                -480., -330., -160., -50., 10., 20., -70., -120., -80., -45., -120.,
            ],
        };
        interpolate(soc, uv) * 1e-6
    }

    pub fn ocv_v(self, soc: f64, temp_c: f64) -> f64 {
        self.surface_ocv(soc, soc, temp_c)
    }

    /// Arguments are state of charge inferred from each particle's surface.
    pub(super) fn surface_ocv(self, negative: f64, positive: f64, temp_c: f64) -> f64 {
        use CellChemistry::*;
        let s = positive.clamp(0., 1.);
        let cathode = match self {
            // Chen et al., JES 167 080534 (2020), doi:10.1149/1945-7111/ab9050.
            Nmc811Cyl21700 | Nmc811Pouch => {
                let x = 0.9084 - 0.6423 * s;
                4.4875
                    - 0.8090 * x
                    - 0.0428 * (18.5138 * (x - 0.5542)).tanh()
                    - 17.7326 * (15.7890 * (x - 0.3117)).tanh()
                    + 17.5842 * (15.9308 * (x - 0.3120)).tanh()
            }
            // Reconstruct effective cathode potentials from full-cell curves.
            _ => {
                anode_v(s)
                    + interpolate(
                        s,
                        match self {
                            LfpPrismatic | Lfp21700 => [
                                2.65, 3.20, 3.26, 3.285, 3.30, 3.31, 3.32, 3.33, 3.34, 3.37, 3.55,
                            ],
                            Nca18650 => [
                                2.85, 3.37, 3.51, 3.59, 3.65, 3.70, 3.77, 3.86, 3.95, 4.07, 4.19,
                            ],
                            _ => [
                                3.15, 3.59, 3.69, 3.74, 3.78, 3.82, 3.87, 3.93, 4.00, 4.09, 4.2,
                            ],
                        },
                    )
            }
        };
        cathode - anode_v(negative) + (temp_c - 25.) * self.dudt_v_k(s)
    }
}

pub(super) fn anode_v(soc: f64) -> f64 {
    let x = 0.0279 + 0.8735 * soc.clamp(0., 1.);
    1.9793 * (-39.3631 * x).exp() + 0.2482
        - 0.0909 * (29.8538 * (x - 0.1234)).tanh()
        - 0.04478 * (14.9159 * (x - 0.2769)).tanh()
        - 0.0205 * (30.4444 * (x - 0.6103)).tanh()
}

fn interpolate(soc: f64, points: [f64; 11]) -> f64 {
    let x = 10. * soc.clamp(0., 1.);
    let i = (x.floor() as usize).min(9);
    points[i] + (points[i + 1] - points[i]) * (x - i as f64)
}
