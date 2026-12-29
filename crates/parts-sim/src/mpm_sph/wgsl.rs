//! Portable gather kernels. Each dispatch uses ceil(item_count / 64) groups.
//! Buffers hold exactly the active records. Matrices are WGSL column-major,
//! so transpose row-major CPU arrays and pad each column to a vec4.

/// Dispatch p2g and grid_op over nodes, then g2p over particles. Include
/// ghost nodes for the entire stencil. Set external_stress for host-supplied
/// P Fᵀ (plasticity, inflation, damage), otherwise use Neo-Hookean stress.
/// Clear fault before the step and discard the result on a nonzero fault.
pub const MLS_MPM_WGSL: &str = include_str!("mls_mpm.wgsl");

/// Dispatch density_pressure then force_integrate over particles. For DFSPH
/// enable project, then alternate projection_coeff and projection_apply
/// for divergence and density passes in turn, followed by advect. Swap the
/// input/output bindings after advect (or after force_integrate for WCSPH).
pub const DFSPH_SLOSH_WGSL: &str = include_str!("dfsph_slosh.wgsl");
