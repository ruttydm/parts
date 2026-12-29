//! Offline production planning. Prices are engineering estimates in EUR, not supplier quotes.
#![forbid(unsafe_code)]

pub mod breakeven;
pub mod costing;
pub mod manual;
pub mod protocol;

pub use breakeven::*;
pub use costing::*;
pub use manual::*;
pub use protocol::*;
