//! Engineered Metamaterials Compiler: Auxetic, Phononic & Thermal Lattices (P13.9 / GIN-5905).
//!
//! Geometry uses millimetres. The reports describe ideal periodic materials and
//! lossless ducts, without calibration for a particular build process.
#![forbid(unsafe_code)]

mod auxetic;
mod frame;
mod pad;
mod phononic;
mod surface;
mod thermal_lattice;

pub use auxetic::{AuxeticKind, AuxeticReport, AuxeticSpec, generate_auxetic_pad};
pub use phononic::{
    AcousticSample, PhononicKind, PhononicReport, PhononicSpec, generate_phononic_muffler,
};
pub use thermal_lattice::{
    ThermalLatticeKind, ThermalLatticeReport, ThermalLatticeSpec, generate_thermal_lattice,
};

fn positive(values: &[f64]) -> Result<(), String> {
    if values.iter().all(|v| v.is_finite() && *v > 0.0) {
        Ok(())
    } else {
        Err("#UNIT! expected finite positive material properties and dimensions".into())
    }
}
