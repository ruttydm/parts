//! Dispatch one invocation per interface, then one per DG node, in separate
//! compute passes. State layout is (rho, mx, my, energy). Bindings 1, 2 and
//! 5 must be distinct. Supply one area per node and two boundary ghost states.
//! For SSP-RK3 use alpha = 1, 1/4, 2/3 with a fixed base state. Reset the
//! rejection flag before each stage, retry the step with a smaller dt if set.
//! Apply the slope limiter on the host between stages.
pub const COMPRESSIBLE_DG_WGSL: &str = include_str!("compressible.wgsl");
