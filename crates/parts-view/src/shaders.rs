#![forbid(unsafe_code)]

//! WGSL shaders for the depth-buffered 3D studio CAD viewport renderer.

/// Subtle studio backdrop radial/vertical gradient shader (fullscreen triangle).
/// Uses 16-byte immediate `bg_params = (bg_r, bg_g, bg_b, is_light)`.
pub const BG_WGSL: &str = r#"
struct BgParams {
    color: vec4<f32>,
}
var<immediate> bg: BgParams;

struct VsOut {
    @builtin(position) pos: vec4<f32>,
    @location(0) uv: vec2<f32>,
}

@vertex
fn vs(@builtin(vertex_index) idx: u32) -> VsOut {
    var p = vec2<f32>(-1.0, -1.0);
    if (idx == 1u) {
        p = vec2<f32>(3.0, -1.0);
    } else if (idx == 2u) {
        p = vec2<f32>(-1.0, 3.0);
    }
    let uv = vec2<f32>(p.x * 0.5 + 0.5, 0.5 - p.y * 0.5);
    return VsOut(vec4<f32>(p, 0.9999, 1.0), uv);
}

// Sub-LSB noise so the long, dark gradient never shows 8-bit banding.
fn dither(p: vec2<f32>) -> f32 {
    return fract(52.9829189 * fract(dot(p, vec2<f32>(0.06711056, 0.00583715)))) - 0.5;
}

@fragment
fn fs(in: VsOut) -> @location(0) vec4<f32> {
    let base = clamp(bg.color.rgb, vec3<f32>(0.0), vec3<f32>(1.0));
    let is_light = bg.color.w > 0.5;
    // One large softbox on a seamless paper sweep: a broad pool of light behind the part that
    // falls off into the corners, with the floor staying a touch brighter than the ceiling.
    let d = (in.uv - vec2<f32>(0.5, 0.47)) * vec2<f32>(1.0, 1.12);
    let r2 = dot(d, d);
    let pool = exp(-r2 * 4.2);
    let corner = smoothstep(0.10, 0.72, r2);
    let floor_lift = smoothstep(0.30, 1.0, in.uv.y);
    var col = base;
    if (is_light) {
        col = mix(base, vec3<f32>(1.0), pool * 0.62);
        col = col * (1.0 - corner * 0.055) - vec3<f32>(0.010) * floor_lift;
    } else {
        col = base * (0.80 + 0.62 * pool) + vec3<f32>(0.012) * pool;
        col = col * (1.0 - corner * 0.26) + base * 0.07 * floor_lift;
    }
    col = col + vec3<f32>(dither(in.pos.xy) / 255.0);
    return vec4<f32>(clamp(col, vec3<f32>(0.0), vec3<f32>(1.0)), 1.0);
}
"#;

/// Studio CAD solid surface shader (`TriangleList`): matte-satin printed plastic with faint layer
/// lines, brushed metal lit by a procedural softbox studio, planar section hatching, DFM overhang
/// analysis, spatial diff, face selection/hover, and sRGB output.
pub const SOLID_WGSL: &str = r#"
struct Uniforms {
    view_proj: mat4x4<f32>,
    eye_and_mode: vec4<f32>,
    section_plane: vec4<f32>,
    accent_and_bg: vec4<f32>,
    select_and_hover: vec4<f32>,
}

@group(0) @binding(0) var<uniform> u: Uniforms;

struct VsIn {
    @location(0) pos: vec3<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) color: vec3<f32>,
    @location(3) vertex_data: vec4<f32>,
}

struct VsOut {
    @builtin(position) clip_pos: vec4<f32>,
    @location(0) world_pos: vec3<f32>,
    @location(1) world_normal: vec3<f32>,
    @location(2) base_color: vec3<f32>,
    @location(3) vertex_data: vec4<f32>,
}

fn srgb_to_linear(c: vec3<f32>) -> vec3<f32> {
    return pow(clamp(c, vec3<f32>(0.0), vec3<f32>(1.0)), vec3<f32>(2.2));
}

fn linear_to_srgb(c: vec3<f32>) -> vec3<f32> {
    return pow(clamp(c, vec3<f32>(0.0), vec3<f32>(1.0)), vec3<f32>(1.0 / 2.2));
}

fn luma(c: vec3<f32>) -> f32 {
    return dot(c, vec3<f32>(0.2126, 0.7152, 0.0722));
}

// Normalized analysis fields. Preserve a narrow transition at fracture and shock thresholds.
fn field_color(mode: f32, t: f32) -> vec3<f32> {
    if (mode < 12.5) {
        // Maxwell |E|: indigo, electric cyan, magenta and a white-hot core.
        let field = mix(vec3<f32>(0.19, 0.07, 0.42), vec3<f32>(0.02, 0.91, 1.0), smoothstep(0.0, 0.5, t));
        let peak = mix(field, vec3<f32>(0.99, 0.06, 0.69), smoothstep(0.5, 0.90, t));
        return mix(peak, vec3<f32>(1.0, 0.93, 1.0), smoothstep(0.90, 1.0, t));
    }
    if (mode < 13.5) {
        // MPM: steel through yield, then a distinct crimson crack band.
        let strain = mix(vec3<f32>(0.39, 0.50, 0.60), vec3<f32>(1.0, 0.66, 0.08), smoothstep(0.0, 0.72, t));
        return mix(strain, vec3<f32>(0.96, 0.02, 0.16), smoothstep(0.82, 0.85, t));
    }
    if (mode < 14.5) {
        // Sealed, wetted or vapor-filled, then breach or critical heat flux.
        let wet = mix(vec3<f32>(0.02, 0.61, 0.36), vec3<f32>(0.02, 0.89, 0.96), smoothstep(0.0, 0.5, t));
        return mix(wet, vec3<f32>(1.0, 0.25, 0.20), smoothstep(0.5, 1.0, t));
    }
    if (mode < 15.5) {
        // Cell temperature normalized over 25–175 °C, or equivalent swelling risk.
        let celsius = 25.0 + 150.0 * t;
        let warm = mix(vec3<f32>(0.12, 0.23, 0.38), vec3<f32>(1.0, 0.63, 0.04), smoothstep(25.0, 80.0, celsius));
        let hot = mix(warm, vec3<f32>(1.0, 0.07, 0.02), smoothstep(80.0, 150.0, celsius));
        return mix(hot, vec3<f32>(1.0, 0.96, 0.83), smoothstep(150.0, 175.0, celsius));
    }
    if (mode < 16.5) {
        // Mach 1 is at t = 0.45. Isolate the sonic line from the shock jump.
        let sub = mix(vec3<f32>(0.04, 0.10, 0.29), vec3<f32>(0.01, 0.73, 0.59), smoothstep(0.0, 0.45, t));
        let sonic = mix(sub, vec3<f32>(0.33, 1.0, 0.95), 1.0 - smoothstep(0.006, 0.022, abs(t - 0.45)));
        let sup = mix(sonic, vec3<f32>(1.0, 0.78, 0.09), smoothstep(0.47, 0.8, t));
        return mix(sup, vec3<f32>(0.97, 0.04, 0.59), smoothstep(0.8, 0.84, t));
    }
    if (mode < 17.5) {
        // Ten-year durability: sage slate, aged ochre, high-risk crimson.
        let aged = mix(vec3<f32>(0.33, 0.51, 0.45), vec3<f32>(0.84, 0.57, 0.20), smoothstep(0.0, 0.5, t));
        return mix(aged, vec3<f32>(0.76, 0.03, 0.13), smoothstep(0.5, 1.0, t));
    }
    if (mode < 18.5) {
        // Safety: slate teal through caution amber to violation crimson.
        let caution = mix(vec3<f32>(0.10, 0.48, 0.55), vec3<f32>(1.0, 0.64, 0.04), smoothstep(0.0, 0.5, t));
        return mix(caution, vec3<f32>(0.99, 0.03, 0.18), smoothstep(0.5, 1.0, t));
    }
    if (mode < 19.5) {
        // Corrosion: silver mint, verdigris, tarnished copper and deep rust.
        let patina = mix(vec3<f32>(0.76, 0.91, 0.87), vec3<f32>(0.12, 0.66, 0.54), smoothstep(0.0, 0.32, t));
        let copper = mix(patina, vec3<f32>(0.82, 0.46, 0.18), smoothstep(0.32, 0.56, t));
        return mix(copper, vec3<f32>(0.61, 0.04, 0.27), smoothstep(0.56, 1.0, t));
    }
    if (mode < 20.5) {
        // Metal fabrication: machined steel, molten gold and a white-hot orange core.
        let gold = mix(vec3<f32>(0.24, 0.40, 0.68), vec3<f32>(1.0, 0.82, 0.12), smoothstep(0.0, 0.5, t));
        let molten = mix(gold, vec3<f32>(1.0, 0.25, 0.04), smoothstep(0.5, 0.8, t));
        return mix(molten, vec3<f32>(1.0, 0.91, 0.72), smoothstep(0.8, 1.0, t));
    }
    if (mode < 21.5) {
        // Buckling and whirl: stiff steel indigo through amber to the critical limit.
        let margin = mix(vec3<f32>(0.22, 0.30, 0.58), vec3<f32>(1.0, 0.77, 0.06), smoothstep(0.0, 0.5, t));
        return mix(margin, vec3<f32>(1.0, 0.02, 0.46), smoothstep(0.5, 1.0, t));
    }
    if (mode < 22.5) {
        // Contact: full oil film through mixed lubrication to scarlet scuffing.
        let film = mix(vec3<f32>(0.01, 0.36, 0.32), vec3<f32>(0.82, 0.50, 0.16), smoothstep(0.0, 0.5, t));
        return mix(film, vec3<f32>(1.0, 0.12, 0.03), smoothstep(0.5, 1.0, t));
    }
    if (mode < 23.5) {
        // Radiation: the T^4 model supplies temperature, with 295 K at t = 175/300.
        let orbit = mix(vec3<f32>(0.01, 0.43, 0.95), vec3<f32>(0.02, 0.76, 0.53), smoothstep(0.0, 175.0 / 300.0, t));
        let solar = mix(orbit, vec3<f32>(1.0, 0.48, 0.06), smoothstep(175.0 / 300.0, 0.87, t));
        return mix(solar, vec3<f32>(1.0, 0.88, 0.69), smoothstep(0.87, 1.0, t));
    }
    // Magnetics and plasma: cobalt violet, cyan and magenta, then a white-gold peak.
    let field = mix(vec3<f32>(0.18, 0.06, 0.46), vec3<f32>(0.02, 0.95, 1.0), smoothstep(0.0, 0.44, t));
    let plasma = mix(field, vec3<f32>(1.0, 0.08, 0.87), smoothstep(0.44, 0.60, t));
    let violet = mix(plasma, vec3<f32>(0.62, 0.18, 1.0), smoothstep(0.60, 0.78, t));
    return mix(violet, vec3<f32>(1.0, 0.96, 0.76), smoothstep(0.78, 1.0, t));
}

// Procedural light tent: bright overhead softbox, a tall side strip, dark floor. Gives metal
// something to reflect without an environment map.
fn studio(r: vec3<f32>, rough: f32) -> vec3<f32> {
    let sky = smoothstep(-0.35, 0.95, r.z);
    var c = mix(vec3<f32>(0.10, 0.10, 0.11), vec3<f32>(0.58, 0.60, 0.63), sky);
    let key = max(dot(r, normalize(vec3<f32>(0.55, -0.55, 0.72))), 0.0);
    c = c + vec3<f32>(1.10, 1.06, 1.00) * pow(key, mix(26.0, 5.0, rough));
    let strip = max(dot(r, normalize(vec3<f32>(-0.86, -0.34, 0.30))), 0.0);
    c = c + vec3<f32>(0.46, 0.50, 0.56) * pow(strip, mix(40.0, 8.0, rough));
    return c;
}

@vertex
fn vs(in: VsIn) -> VsOut {
    var out: VsOut;
    out.clip_pos = u.view_proj * vec4<f32>(in.pos, 1.0);
    out.world_pos = in.pos;
    out.world_normal = in.normal;
    out.base_color = in.color;
    out.vertex_data = in.vertex_data;
    return out;
}

@fragment
fn fs(in: VsOut, @builtin(front_facing) front_facing: bool) -> @location(0) vec4<f32> {
    // Screen-space derivatives first, while control flow is still uniform.
    let layer_px = fwidth(in.world_pos.z) / 0.2;
    let field_px = fwidth(in.vertex_data.y);

    let section_active = dot(u.section_plane.xyz, u.section_plane.xyz) > 0.5;
    var section_dist = -1000.0;
    if (section_active) {
        section_dist = dot(in.world_pos, u.section_plane.xyz) + u.section_plane.w;
        if (section_dist > 0.0) {
            discard;
        }
    }

    let n_len = length(in.world_normal);
    var n = select(vec3<f32>(0.0, 0.0, 1.0), in.world_normal / n_len, n_len > 1e-5);
    if (!front_facing) {
        n = -n;
    }

    let v_vec = u.eye_and_mode.xyz - in.world_pos;
    let v_len = length(v_vec);
    let v = select(vec3<f32>(0.0, -1.0, 0.0), v_vec / v_len, v_len > 1e-5);

    let mode = u.eye_and_mode.w;
    let is_light = u.accent_and_bg.w > 0.5;
    let face_id = in.vertex_data.x;
    let overhang_deg = in.vertex_data.y;
    let diff_tag = in.vertex_data.z;
    let is_bought = in.vertex_data.w > 0.5;

    // Resolve material albedo in sRGB first, then convert to linear light for physically consistent shading.
    var albedo_srgb = clamp(in.base_color, vec3<f32>(0.02), vec3<f32>(0.98));

    let contoured_field = mode >= 11.5 && mode < 24.5;
    let mold_fill = mode >= 9.5 && mode < 10.5;
    if ((contoured_field || mold_fill) && overhang_deg < -0.5) {
        // Unsimulated assembly context retains a trace of its original material.
        let neutral = select(vec3<f32>(0.46, 0.48, 0.50), vec3<f32>(0.70, 0.72, 0.74), is_light);
        albedo_srgb = mix(neutral, albedo_srgb, 0.25);
    } else if (contoured_field) {
        let t = clamp(overhang_deg, 0.0, 1.0);
        // 25 °C isotherms for cells, deciles elsewhere. Fade lines on flat or undersampled fields.
        let levels = select(10.0, 6.0, mode >= 14.5 && mode < 15.5);
        let width = field_px * levels;
        let d = abs(fract(t * levels + 0.5) - 0.5);
        let line = 1.0 - smoothstep(0.0, max(0.0001, width * 1.4), d);
        let visible = smoothstep(0.0, 0.001, width) * (1.0 - smoothstep(0.20, 0.45, width));
        albedo_srgb = field_color(mode, t) * (1.0 - 0.20 * line * visible);
    } else if (mode >= 10.5) {
        albedo_srgb = mix(vec3<f32>(0.26,0.53,0.62), vec3<f32>(0.18,0.97,0.74), overhang_deg);
    } else if (mode >= 9.5) {
        // Cold late fronts, hot early fronts. White gate and magenta terminal pockets.
        let t = clamp(overhang_deg, 0.0, 1.0);
        let wave = 0.8 + 0.2 * smoothstep(0.0, 0.09, abs(fract(t * 12.0) - 0.5));
        albedo_srgb = mix(vec3<f32>(1.0, 0.33, 0.04), vec3<f32>(0.1, 0.38, 1.0), t) * wave;
        if (t <= 0.025) { albedo_srgb = vec3<f32>(1., 0.98, 0.62); }
        if (t >= 0.975) { albedo_srgb = vec3<f32>(0.95, 0.04, 0.62); }
    } else if (mode >= 8.5) {
        let t = overhang_deg*2.0-1.0;
        let extreme = select(vec3<f32>(0.08,0.3,1.),vec3<f32>(0.96,0.05,0.19),t>0.0);
        albedo_srgb = mix(vec3<f32>(0.02,0.83,0.47),extreme,abs(t));
    } else if (mode >= 7.5) {
        // CamStock mode: preserve direct per-vertex CNC dexel stock RGB colors
        // (virgin aluminum, satin machined, amber rest material, red gouge).
    } else if (mode >= 6.5) {
        // Topology Optimization Load-Path Density mode:
        // - Bought hardware: calm neutral brushed titanium so structural load paths stand out.
        // - Printed parts: 4-stop load-path density colormap:
        //   0.00..0.25 dark charcoal slate #252933 (removable low-stress material)
        //   0.50       crisp emerald teal  #2aa198 (secondary rib structure)
        //   0.78       warm golden amber   #f0b429 (high-utilization load path)
        //   1.00       bright ivory-gold   #fff4c2 (critical primary load spine)
        //   plus crisp iso-density contour lines.
        if (is_bought) {
            albedo_srgb = select(vec3<f32>(0.50, 0.52, 0.55), vec3<f32>(0.72, 0.74, 0.77), is_light);
        } else {
            let t = clamp(overhang_deg, 0.0, 1.0);
            let c0 = vec3<f32>(0.145, 0.161, 0.200); // 0.00..0.25 dark charcoal slate #252933
            let c1 = vec3<f32>(0.165, 0.631, 0.596); // 0.50       crisp emerald teal  #2aa198
            let c2 = vec3<f32>(0.941, 0.706, 0.161); // 0.78       warm golden amber   #f0b429
            let c3 = vec3<f32>(1.000, 0.957, 0.761); // 1.00       bright ivory-gold   #fff4c2
            var ramp = c0;
            if (t < 0.25) {
                ramp = mix(c0 * 0.88, c0, t * 4.0);
            } else if (t < 0.50) {
                ramp = mix(c0, c1, (t - 0.25) * 4.0);
            } else if (t < 0.78) {
                ramp = mix(c1, c2, (t - 0.50) / 0.28);
            } else {
                ramp = mix(c2, c3, (t - 0.78) / 0.22);
            }
            // Crisp iso-density contours every 0.125 across the load-path density field.
            let iso_raw = smoothstep(0.44, 0.47, abs(fract(t * 8.0) - 0.5));
            let interior = smoothstep(0.0, 0.015, t) * (1.0 - smoothstep(0.985, 1.0, t));
            let low_zone = 1.0 - smoothstep(0.20, 0.30, t);
            let iso_col = mix(ramp * 0.80, ramp + vec3<f32>(0.10, 0.13, 0.16), low_zone);
            albedo_srgb = clamp(mix(ramp, iso_col, iso_raw * interior * 0.85), vec3<f32>(0.04), vec3<f32>(0.99));
        }
    } else if (mode >= 5.5) {
        // Modal Eigenmode Displacement mode:
        // Diverging Cobalt (-) -> Neutral Silver (0) -> Coral Red (+) across normalized [0, 1]
        // where t = 0.5 is the nodal zero-displacement line, with a crisp nodal-line highlight
        // and subtle iso-amplitude contours.
        let t = clamp(overhang_deg, 0.0, 1.0);
        let c0 = vec3<f32>(0.114, 0.306, 0.847); // 0.00 (-1.0) deep cobalt   #1d4ed8
        let c1 = vec3<f32>(0.376, 0.647, 0.980); // 0.25 (-0.5) sky cobalt    #60a5fa
        let c2 = vec3<f32>(0.765, 0.796, 0.843); // 0.50 ( 0.0) neutral silver #c3cbd7
        let c3 = vec3<f32>(0.984, 0.443, 0.522); // 0.75 (+0.5) warm coral    #fb7185
        let c4 = vec3<f32>(0.918, 0.176, 0.278); // 1.00 (+1.0) vivid coral   #ea2d47
        var ramp = c0;
        if (t < 0.25) {
            ramp = mix(c0, c1, t * 4.0);
        } else if (t < 0.50) {
            ramp = mix(c1, c2, (t - 0.25) * 4.0);
        } else if (t < 0.75) {
            ramp = mix(c2, c3, (t - 0.50) * 4.0);
        } else {
            ramp = mix(c3, c4, (t - 0.75) * 4.0);
        }
        // Subtle amplitude contours every 0.125 away from the nodal line.
        let dist_node = abs(t - 0.5);
        let contour_raw = smoothstep(0.44, 0.47, abs(fract(t * 8.0) - 0.5));
        let away_from_node = smoothstep(0.035, 0.065, dist_node);
        let interior = smoothstep(0.0, 0.015, t) * (1.0 - smoothstep(0.985, 1.0, t));
        var col = ramp * (1.0 - 0.12 * contour_raw * interior * away_from_node);
        // Clean nodal zero-displacement highlight right at t = 0.5.
        let nodal = 1.0 - smoothstep(0.010, 0.028, dist_node);
        let nodal_col = select(vec3<f32>(0.94, 0.96, 0.98), vec3<f32>(0.24, 0.27, 0.32), is_light);
        albedo_srgb = mix(col, nodal_col, nodal * 0.55);
    } else if (mode >= 4.5) {
        // Aerodynamic Flow Velocity mode:
        // Crisp 4-stop Cobalt -> Cyan -> Mint -> White velocity colormap with subtle
        // streamline / flow-band contour modulation.
        let t = clamp(overhang_deg, 0.0, 1.0);
        let c0 = vec3<f32>(0.063, 0.204, 0.651); // 0.00 deep cobalt #1034a6
        let c1 = vec3<f32>(0.024, 0.714, 0.831); // 0.33 vivid cyan  #06b6d4
        let c2 = vec3<f32>(0.369, 0.918, 0.831); // 0.67 bright mint #5eead4
        let c3 = vec3<f32>(0.973, 0.980, 0.988); // 1.00 aero white  #f8fafc
        var ramp = c0;
        if (t < 0.3333333) {
            ramp = mix(c0, c1, t * 3.0);
        } else if (t < 0.6666667) {
            ramp = mix(c1, c2, (t - 0.3333333) * 3.0);
        } else {
            ramp = mix(c2, c3, (t - 0.6666667) * 3.0);
        }
        // Iso-velocity contour bands + gentle streamline ribbon modulation in active flow.
        let band_raw = smoothstep(0.43, 0.47, abs(fract(t * 8.0) - 0.5));
        let interior = smoothstep(0.0, 0.015, t) * (1.0 - smoothstep(0.985, 1.0, t));
        let stream_phase = (in.world_pos.y * 0.38 + in.world_pos.z * 0.22) + t * 3.14159265;
        let stream_wave = 0.5 + 0.5 * sin(stream_phase * 2.0);
        let active_flow = smoothstep(0.06, 0.22, t) * (1.0 - smoothstep(0.90, 0.99, t));
        let mod_factor = (1.0 - 0.13 * band_raw * interior) * (0.96 + 0.08 * stream_wave * active_flow);
        albedo_srgb = clamp(ramp * mod_factor, vec3<f32>(0.02), vec3<f32>(0.99));
    } else if (mode >= 3.5) {
        // Thermal Distribution mode:
        // Perceptual 5-stop Inferno / Blackbody colormap (#0d0829 -> #6a176e -> #cc4778 ->
        // #f89540 -> #fcffa4) with crisp isotherm contour lines.
        let t = clamp(overhang_deg, 0.0, 1.0);
        let c0 = vec3<f32>(0.051, 0.031, 0.161); // 0.00 deep indigo        #0d0829
        let c1 = vec3<f32>(0.416, 0.090, 0.431); // 0.25 purple             #6a176e
        let c2 = vec3<f32>(0.800, 0.278, 0.471); // 0.50 crimson            #cc4778
        let c3 = vec3<f32>(0.973, 0.584, 0.251); // 0.75 orange             #f89540
        let c4 = vec3<f32>(0.988, 1.000, 0.643); // 1.00 incandescent yellow #fcffa4
        var ramp = c0;
        if (t < 0.25) {
            ramp = mix(c0, c1, t * 4.0);
        } else if (t < 0.50) {
            ramp = mix(c1, c2, (t - 0.25) * 4.0);
        } else if (t < 0.75) {
            ramp = mix(c2, c3, (t - 0.50) * 4.0);
        } else {
            ramp = mix(c3, c4, (t - 0.75) * 4.0);
        }
        // Crisp isotherm contour lines every 0.125.
        let iso_raw = smoothstep(0.44, 0.47, abs(fract(t * 8.0) - 0.5));
        let interior = smoothstep(0.0, 0.015, t) * (1.0 - smoothstep(0.985, 1.0, t));
        let dark_zone = 1.0 - smoothstep(0.18, 0.35, t);
        let iso_col = mix(ramp * 0.78, ramp + vec3<f32>(0.16, 0.12, 0.22), dark_zone);
        albedo_srgb = clamp(mix(ramp, iso_col, iso_raw * interior * 0.85), vec3<f32>(0.02), vec3<f32>(0.99));
    } else if (mode >= 2.5) {
        // Live 3D FEA Stress Heatmap mode:
        // - Bought hardware: calm neutral brushed titanium so structural stress stands out clearly.
        // - Printed parts: 5-stop engineering Turbo/Viridis-inspired palette with crisp iso-stress
        //   contour lines every 0.125 (ANSYS/Abaqus style).
        if (is_bought) {
            albedo_srgb = select(vec3<f32>(0.50, 0.52, 0.55), vec3<f32>(0.72, 0.74, 0.77), is_light);
        } else {
            let t = clamp(overhang_deg, 0.0, 1.0);
            let c0 = vec3<f32>(0.145, 0.388, 0.922); // 0.00 deep cobalt  #2563eb
            let c1 = vec3<f32>(0.024, 0.714, 0.831); // 0.25 crisp cyan   #06b6d4
            let c2 = vec3<f32>(0.518, 0.800, 0.086); // 0.50 lime-emerald #84cc16
            let c3 = vec3<f32>(0.961, 0.620, 0.043); // 0.75 warm amber   #f59e0b
            let c4 = vec3<f32>(0.937, 0.267, 0.267); // 1.00 vivid crimson #ef4444
            var ramp = c0;
            if (t < 0.25) {
                ramp = mix(c0, c1, t * 4.0);
            } else if (t < 0.50) {
                ramp = mix(c1, c2, (t - 0.25) * 4.0);
            } else if (t < 0.75) {
                ramp = mix(c2, c3, (t - 0.50) * 4.0);
            } else {
                ramp = mix(c3, c4, (t - 0.75) * 4.0);
            }
            // Subtle crisp iso-stress contour lines every 0.125 (valid monotonic smoothstep bounds).
            let contour_raw = smoothstep(0.44, 0.47, abs(fract(t * 8.0) - 0.5));
            let interior = smoothstep(0.0, 0.015, t) * (1.0 - smoothstep(0.985, 1.0, t));
            albedo_srgb = ramp * (1.0 - 0.14 * contour_raw * interior);
        }
    } else if (mode >= 1.5) {
        // Spatial Diff mode (`parts_geom::DiffTag::as_f32()`):
        //  0.0 (Unchanged)        -> calm neutral cool slate/gray
        //  1.0 (> 0.5 && < 1.5)   -> crisp studio emerald green (#22c55e)
        // -1.0 (< -0.5)           -> crisp studio coral crimson (#ef4444)
        //  2.0 (> 1.5)            -> vivid warm amber (#f59e0b) for shifted bores/features
        let neutral = select(vec3<f32>(0.52, 0.53, 0.54), vec3<f32>(0.72, 0.73, 0.75), is_light);
        if (diff_tag > 1.5) {
            albedo_srgb = vec3<f32>(0.961, 0.620, 0.043);
        } else if (diff_tag > 0.5) {
            albedo_srgb = vec3<f32>(0.133, 0.773, 0.369);
        } else if (diff_tag < -0.5) {
            albedo_srgb = vec3<f32>(0.937, 0.267, 0.267);
        } else {
            albedo_srgb = neutral;
        }
    } else if (mode >= 0.5) {
        // DFM Overhang analysis mode:
        // < 30 deg: neutral engineering slate
        // 30..48 deg: warm amber ramp
        // > 48 deg: coral-red with diagonal warning stripe modulation
        let safe_slate = select(vec3<f32>(0.50, 0.51, 0.52), vec3<f32>(0.70, 0.71, 0.73), is_light);
        let amber_lo = vec3<f32>(0.90, 0.72, 0.34);
        let amber_hi = vec3<f32>(0.92, 0.56, 0.20);
        let danger_hi = vec3<f32>(0.90, 0.34, 0.30);
        let danger_lo = vec3<f32>(0.74, 0.22, 0.21);
        if (overhang_deg < 30.0) {
            albedo_srgb = safe_slate;
        } else if (overhang_deg <= 48.0) {
            let t = clamp((overhang_deg - 30.0) / 18.0, 0.0, 1.0);
            let warm = mix(amber_lo, amber_hi, t);
            albedo_srgb = mix(safe_slate, warm, smoothstep(0.0, 0.25, t));
        } else {
            let stripe_coord = (in.world_pos.x + in.world_pos.y - in.world_pos.z) * 0.22;
            let stripe = smoothstep(0.42, 0.58, abs(fract(stripe_coord) - 0.5) * 2.0);
            albedo_srgb = mix(danger_lo, danger_hi, 0.45 + 0.55 * stripe);
        }
    }

    let is_section_interior = section_active && !front_facing;
    let shaded_mode = mode < 0.5;
    let cam_stock_mode = mode >= 7.5 && mode < 8.5;
    if (is_section_interior && !shaded_mode && !cam_stock_mode) {
        // A cut face is no printed surface, so it must not inherit a verdict from whatever lies
        // behind it.
        albedo_srgb = select(vec3<f32>(0.52, 0.53, 0.54), vec3<f32>(0.70, 0.71, 0.73), is_light);
    }
    // Bright bought hardware is metal; in CamStock mode low-chroma aluminum is brushed metal
    // while high-chroma amber rest material and red gouges stay crisp satin colors.
    let chroma = max(albedo_srgb.r, max(albedo_srgb.g, albedo_srgb.b))
        - min(albedo_srgb.r, min(albedo_srgb.g, albedo_srgb.b));
    let cam_metal = select(
        0.0,
        smoothstep(0.30, 0.58, luma(albedo_srgb)),
        cam_stock_mode && chroma < 0.22,
    );
    let metal = max(
        cam_metal,
        select(
            0.0,
            smoothstep(0.34, 0.58, luma(albedo_srgb)),
            is_bought && (shaded_mode || (mode >= 2.5 && mode < 3.5) || (mode >= 6.5 && mode < 7.5)),
        ),
    );
    if (shaded_mode && !is_bought) {
        // Real PETG is a little chalkier than its swatch colour.
        albedo_srgb = mix(vec3<f32>(luma(albedo_srgb)), albedo_srgb, 0.90);
    }
    let albedo = srgb_to_linear(albedo_srgb);

    // Faint 0.2 mm print layers on upright walls; fades out before it can alias.
    if (shaded_mode && !is_bought) {
        let vertical = 1.0 - smoothstep(0.55, 0.95, abs(n.z));
        let visible = 1.0 - smoothstep(0.16, 0.46, layer_px);
        let ridge = cos(in.world_pos.z / 0.2 * 6.2831853);
        n = normalize(n + vec3<f32>(0.0, 0.0, ridge * 0.045 * vertical * visible));
    }

    // Large warm key softbox, cool fill from the opposite side, thin back rim. Z-up right-handed.
    let l_key = normalize(vec3<f32>(0.58, -0.50, 0.92));
    let l_fill = normalize(vec3<f32>(-0.78, -0.30, 0.42));
    let l_rim = normalize(vec3<f32>(-0.26, 0.88, 0.38));
    let key_color = vec3<f32>(1.00, 0.975, 0.94);
    let fill_color = vec3<f32>(0.95, 0.97, 1.00);
    let rim_color = vec3<f32>(0.93, 0.96, 1.00);

    // A wide source wraps light well past the terminator.
    let wrap = 0.22;
    let diff_key = clamp((dot(n, l_key) + wrap) / (1.0 + wrap), 0.0, 1.0);
    let diff_fill = clamp((dot(n, l_fill) + 0.30) / 1.30, 0.0, 1.0);
    let diff_rim = max(dot(n, l_rim), 0.0);

    let hemi_t = clamp(n.z * 0.5 + 0.5, 0.0, 1.0);
    let ground_amb = select(vec3<f32>(0.075, 0.074, 0.076), vec3<f32>(0.18, 0.18, 0.19), is_light);
    let sky_amb = select(vec3<f32>(0.150, 0.155, 0.168), vec3<f32>(0.30, 0.31, 0.33), is_light);
    let ambient_boost = 1.0 + u.select_and_hover.z * 0.32;
    // Contact darkening near the plate seats the part on it.
    let z_ao = mix(0.62, 1.0, smoothstep(0.0, 11.0, max(in.world_pos.z, 0.0)));
    let ambient = mix(ground_amb, sky_amb, hemi_t) * ambient_boost * z_ao;

    let ndv = clamp(dot(n, v), 0.0, 1.0);
    let fresnel = pow(1.0 - ndv, 4.0);
    let r = reflect(-v, n);

    // Satin plastic: diffuse body, one broad soft highlight, slight grazing sheen.
    let h_key = normalize(l_key + v);
    let sheen = pow(max(dot(n, h_key), 0.0), 18.0) * 0.105
        + pow(max(dot(n, h_key), 0.0), 90.0) * 0.045;
    let plastic = albedo
        * (ambient
            + key_color * pow(diff_key, 1.6) * 0.80
            + fill_color * diff_fill * 0.38 * z_ao
            + rim_color * diff_rim * 0.16)
        + key_color * sheen
        + studio(r, 1.0) * fresnel * select(0.10, 0.05, is_light);

    // Metal: tinted reflection of the light tent, over a little diffuse so it never goes black.
    let brushed = albedo * studio(r, 0.45) * mix(1.12, 1.30, fresnel)
        + albedo * (ambient * 0.8 + key_color * diff_key * 0.26);
    var lit = mix(plastic, brushed, metal);

    // An analysis colour is data: keep it legible on the downward faces it usually lands on.
    let flagged = (mode >= 0.5 && mode < 1.5 && overhang_deg > 30.0)
        || (mode >= 1.5 && mode < 2.5 && abs(diff_tag) > 0.5)
        || (mode >= 2.5 && mode < 3.5 && !is_bought)
        || (mode >= 3.5 && mode < 6.5)
        || (mode >= 6.5 && mode < 7.5 && !is_bought)
        || (mode >= 8.5 && overhang_deg >= -0.5)
        || (cam_stock_mode && chroma >= 0.22);
    if (flagged) {
        lit = max(lit, mix(lit, albedo * 0.82, 0.72));
    }

    if (is_section_interior) {
        // Draw the cut as drafting would: project onto the section plane along the view ray and
        // hatch there, flat and unlit, in the colour of the part that was cut.
        let ray = in.world_pos - u.eye_and_mode.xyz;
        let denom = dot(ray, u.section_plane.xyz);
        let numer = -(dot(u.eye_and_mode.xyz, u.section_plane.xyz) + u.section_plane.w);
        let t_cut = select(1.0, numer / denom, abs(denom) > 1e-5);
        let cut = u.eye_and_mode.xyz + ray * t_cut;
        let dir = select(1.0, -1.0, is_bought);
        let across = select(cut.x, cut.y, abs(u.section_plane.x) > 0.5);
        let up = select(cut.z, cut.y, abs(u.section_plane.z) > 0.5);
        let period = select(0.36, 0.56, is_bought);
        let line_d = abs(fract((across * dir + up) * period) - 0.5);
        let aa = 0.09;
        let hatch = 1.0 - smoothstep(0.075, 0.075 + aa, line_d);
        let paper = select(vec3<f32>(0.105, 0.107, 0.110), vec3<f32>(0.93, 0.935, 0.945), is_light);
        let body = mix(srgb_to_linear(paper), albedo, select(0.20, 0.26, is_light));
        let ink = mix(albedo, srgb_to_linear(paper), select(0.12, 0.05, is_light));
        lit = mix(body, ink, hatch * 0.82);
    }

    // Fine seam right along an active section cut.
    if (section_active && !is_section_interior && abs(section_dist) < 0.22) {
        let seam = 1.0 - smoothstep(0.0, 0.22, abs(section_dist));
        lit = mix(lit, albedo * 1.35, seam * 0.5);
    }

    // Face selection & hover: tint toward the accent, or toward white when the part is already
    // close to the accent colour and a tint would not be seen.
    let sel_id = u.select_and_hover.x;
    let hov_id = u.select_and_hover.y;
    let is_selected = sel_id > 0.5 && abs(face_id - sel_id) < 0.5;
    let is_hovered = !is_selected && hov_id > 0.5 && abs(face_id - hov_id) < 0.5;
    if ((is_selected || is_hovered) && !is_section_interior) {
        let near = 1.0 - smoothstep(0.10, 0.34, distance(albedo_srgb, u.accent_and_bg.xyz));
        let tint = mix(u.accent_and_bg.xyz, vec3<f32>(1.0, 0.93, 0.85), near * 0.62);
        let glow = srgb_to_linear(tint) * (0.40 + 0.62 * diff_key + 0.18 * diff_fill);
        lit = mix(lit, glow, select(0.24, 0.74, is_selected));
    }

    // Soft highlight shoulder: speculars roll off instead of clipping.
    let over = max(lit - vec3<f32>(0.74), vec3<f32>(0.0));
    let mapped = min(lit, vec3<f32>(0.74)) + over / (vec3<f32>(1.0) + over * 3.0);

    return vec4<f32>(linear_to_srgb(mapped), 1.0);
}
"#;

/// Crisp 3D CAD feature edge & Z=0 build-plate ground grid shader (`LineList`).
/// Depth-tested (`LessEqual`, depth write disabled) with subtle clip-space Z bias on CAD edges
/// so edges never z-fight with solid faces.
pub const LINE_WGSL: &str = r#"
struct Uniforms {
    view_proj: mat4x4<f32>,
    eye_and_mode: vec4<f32>,
    section_plane: vec4<f32>,
    accent_and_bg: vec4<f32>,
    select_and_hover: vec4<f32>,
}

@group(0) @binding(0) var<uniform> u: Uniforms;

struct VsIn {
    @location(0) pos: vec3<f32>,
    @location(1) color: vec4<f32>,
    @location(2) vertex_data: vec2<f32>, // x: 0=grid, 1=axis, 2=cad_edge; y: face_id
}

struct VsOut {
    @builtin(position) clip_pos: vec4<f32>,
    @location(0) world_pos: vec3<f32>,
    @location(1) color: vec4<f32>,
    @location(2) vertex_data: vec2<f32>,
}

@vertex
fn vs(in: VsIn) -> VsOut {
    var clip = u.view_proj * vec4<f32>(in.pos, 1.0);
    // Tight clip-space Z nudge (~0.25 mm at typical CAD distance): prevents coplanar z-fighting
    // without letting hidden back edges bleed through thin ribs, gussets, or fasteners.
    if (in.vertex_data.x >= 1.5) {
        clip.z = max(clip.z - 0.000025 * clip.w, 0.0);
    } else if (in.vertex_data.x >= 0.5) {
        // Slightly lift build-plate X/Y center axes above minor grid lines.
        clip.z = max(clip.z - 0.000008 * clip.w, 0.0);
    }
    var out: VsOut;
    out.clip_pos = clip;
    out.world_pos = in.pos;
    out.color = in.color;
    out.vertex_data = in.vertex_data;
    return out;
}

@fragment
fn fs(in: VsOut) -> @location(0) vec4<f32> {
    var col = in.color;

    if (in.vertex_data.x >= 1.5) {
        // CAD feature edges honor section clipping.
        let section_active = dot(u.section_plane.xyz, u.section_plane.xyz) > 0.5;
        if (section_active) {
            let dist = dot(in.world_pos, u.section_plane.xyz) + u.section_plane.w;
            if (dist > 0.005) {
                discard;
            }
            // Drafting omits the lines behind a cut. Keep the cut's own outline and let the rest
            // recede, so far-side edges never read as features of the hatched face.
            col.a = col.a * mix(1.0, 0.16, smoothstep(0.05, 0.60, -dist));
        }
        // Boundary of the selected face: a crisp light outline that reads on any material.
        let sel_id = u.select_and_hover.x;
        if (sel_id > 0.5 && abs(in.vertex_data.y - sel_id) < 0.5) {
            let is_light = u.accent_and_bg.w > 0.5;
            let mark = select(mix(u.accent_and_bg.xyz, vec3<f32>(1.0), 0.45), u.accent_and_bg.xyz, is_light);
            col = vec4<f32>(mark, 0.95);
        }
    } else {
        // The plate grid is a whisper that dissolves into the floor; its axes only hint at X/Y.
        let fade_r = max(u.select_and_hover.w, 60.0);
        let r = length(in.world_pos.xy);
        let fade = 1.0 - smoothstep(fade_r * 0.22, fade_r * 0.96, r);
        let quiet = select(1.0, 0.55, in.vertex_data.x >= 0.5);
        col.a = col.a * fade * quiet;
        if (col.a < 0.005) {
            discard;
        }
    }

    return col;
}
"#;

/// Compact screen-corner NDC XYZ orientation triad shader (`TriangleList`, alpha-blended).
pub const TRIAD_WGSL: &str = r#"
struct VsIn {
    @location(0) ndc: vec2<f32>,
    @location(1) color: vec4<f32>,
}

struct VsOut {
    @builtin(position) pos: vec4<f32>,
    @location(0) color: vec4<f32>,
}

@vertex
fn vs(in: VsIn) -> VsOut {
    return VsOut(vec4<f32>(in.ndc, 0.0, 1.0), in.color);
}

@fragment
fn fs(in: VsOut) -> @location(0) vec4<f32> {
    // Muted enamel axis colours; the gizmo should not outshine the part.
    let grey = dot(in.color.rgb, vec3<f32>(0.2126, 0.7152, 0.0722));
    return vec4<f32>(mix(vec3<f32>(grey), in.color.rgb, 0.70), in.color.a * 0.94);
}
"#;

/// Always-on-top 3D digital caliper dimension-line overlay shader (`TriangleList`, screen-space
/// thickness extrusion with anti-aliased edges and `CompareFunction::Always` depth test).
pub const CALIPER_OVERLAY_WGSL: &str = r#"
struct Uniforms {
    view_proj: mat4x4<f32>,
    eye_and_mode: vec4<f32>,
    section_plane: vec4<f32>,
    accent_and_bg: vec4<f32>,
    select_and_hover: vec4<f32>,
}

struct OverlayParams {
    viewport: vec2<f32>,
    pad: vec2<f32>,
}

@group(0) @binding(0) var<uniform> u: Uniforms;
var<immediate> overlay: OverlayParams;

struct VsIn {
    @location(0) pos: vec3<f32>,
    @location(1) other: vec3<f32>,
    @location(2) color: vec4<f32>,
    @location(3) width_side: vec2<f32>, // x: signed half-width in px (+start / -end), y: -1.0 or +1.0
}

struct VsOut {
    @builtin(position) clip_pos: vec4<f32>,
    @location(0) color: vec4<f32>,
    @location(1) side: f32,
}

@vertex
fn vs(in: VsIn) -> VsOut {
    let vp = max(overlay.viewport, vec2<f32>(1.0, 1.0));
    var clip_a = u.view_proj * vec4<f32>(in.pos, 1.0);
    let clip_b = u.view_proj * vec4<f32>(in.other, 1.0);
    let wa = max(clip_a.w, 1e-4);
    let wb = max(clip_b.w, 1e-4);
    let ndc_a = clip_a.xy / wa;
    let ndc_b = clip_b.xy / wb;
    let delta_px = (ndc_b - ndc_a) * (vp * 0.5);
    let d_len = length(delta_px);
    let dir_px = select(vec2<f32>(1.0, 0.0), delta_px / d_len, d_len > 1e-4);
    let perp_px = vec2<f32>(-dir_px.y, dir_px.x);
    let half_w = in.width_side.x;
    let cap_px = -dir_px * (abs(half_w) * 0.45);
    let shift_px = perp_px * (half_w * in.width_side.y) + cap_px;
    let offset_ndc = shift_px * (2.0 / vp);
    clip_a.x = clip_a.x + offset_ndc.x * wa;
    clip_a.y = clip_a.y + offset_ndc.y * wa;
    clip_a.z = 0.0;
    return VsOut(clip_a, in.color, in.width_side.y);
}

@fragment
fn fs(in: VsOut) -> @location(0) vec4<f32> {
    let aa = 1.0 - smoothstep(0.76, 1.0, abs(in.side));
    let alpha = in.color.a * aa;
    if (alpha < 0.01) {
        discard;
    }
    return vec4<f32>(in.color.rgb, alpha);
}
"#;

/// Zero-copy linear-filtered blit shader painting the supersampled 3D offscreen texture
/// into Rune's `El::effect` slot or headless `Offscreen` output.
pub const PAINT_WGSL: &str = r#"
struct Place {
    rect: vec4<f32>,
    viewport: vec2<f32>,
    encoded: f32,
    pad: f32,
}
var<immediate> place: Place;

@group(0) @binding(0) var image: texture_2d<f32>;
@group(0) @binding(1) var filtering: sampler;

struct Out {
    @builtin(position) position: vec4<f32>,
    @location(0) uv: vec2<f32>,
}

@vertex
fn vs(@builtin(vertex_index) i: u32) -> Out {
    let corner = vec2<f32>(f32(i & 1u), f32(i >> 1u));
    let at = (place.rect.xy + corner * place.rect.zw) / place.viewport * 2.0 - 1.0;
    return Out(vec4<f32>(at.x, -at.y, 0.0, 1.0), corner);
}

@fragment
fn fs(in: Out) -> @location(0) vec4<f32> {
    let c = textureSample(image, filtering, in.uv).rgb;
    return vec4<f32>(select(pow(c, vec3<f32>(2.2)), c, place.encoded > 0.5), 1.0);
}
"#;

/// Shared pass construction for desktop and offscreen rendering.
pub(crate) fn scene_pipelines(
    device: &rune_gpu::Device,
    cache: Option<&rune_gpu::PipelineCache>,
    uniform: &rune_gpu::BindGroupLayout,
) -> [rune_gpu::RenderPipeline; 5] {
    use crate::geometry::{
        CALIPER_VERTEX_STRIDE, LINE_VERTEX_STRIDE, SOLID_VERTEX_STRIDE, TRIAD_VERTEX_STRIDE,
    };
    use rune_gpu::*;
    let build = |label: &'static str,
                 src: &'static str,
                 stride: u64,
                 attrs: &[(VertexFormat, u64)],
                 uses_uniform: bool,
                 immediate_size,
                 depth,
                 alpha: bool,
                 topology| {
        let module = device.create_shader_module(ShaderModuleDescriptor {
            label: Some(label),
            source: ShaderSource::Wgsl(src.into()),
        });
        let bindings = [Some(uniform)];
        let layout = device.create_pipeline_layout(&PipelineLayoutDescriptor {
            label: Some(label),
            bind_group_layouts: if uses_uniform { &bindings } else { &[] },
            immediate_size,
        });
        let attributes: Vec<_> = attrs
            .iter()
            .enumerate()
            .map(|(i, &(format, offset))| VertexAttribute {
                format,
                offset,
                shader_location: i as u32,
            })
            .collect();
        let buffers = [Some(VertexBufferLayout {
            array_stride: stride,
            step_mode: VertexStepMode::Vertex,
            attributes: &attributes,
        })];
        device.create_render_pipeline(&RenderPipelineDescriptor {
            label: Some(label),
            layout: Some(&layout),
            vertex: VertexState {
                module: &module,
                entry_point: Some("vs"),
                compilation_options: Default::default(),
                buffers: if stride == 0 { &[] } else { &buffers },
            },
            fragment: Some(FragmentState {
                module: &module,
                entry_point: Some("fs"),
                compilation_options: Default::default(),
                targets: &[Some(ColorTargetState {
                    format: TextureFormat::Rgba8Unorm,
                    blend: alpha.then_some(BlendState::ALPHA_BLENDING),
                    write_mask: ColorWrites::ALL,
                })],
            }),
            primitive: PrimitiveState {
                topology,
                cull_mode: None,
                ..Default::default()
            },
            depth_stencil: Some(DepthStencilState {
                format: TextureFormat::Depth32Float,
                depth_write_enabled: Some(depth == CompareFunction::Less),
                depth_compare: Some(depth),
                stencil: Default::default(),
                bias: Default::default(),
            }),
            multisample: Default::default(),
            multiview_mask: None,
            cache,
        })
    };
    use CompareFunction::{Always, Less, LessEqual};
    use PrimitiveTopology::{LineList, TriangleList};
    use VertexFormat::{Float32x2 as V2, Float32x3 as V3, Float32x4 as V4};
    [
        build(
            "parts_bg",
            BG_WGSL,
            0,
            &[],
            false,
            16,
            Always,
            false,
            TriangleList,
        ),
        build(
            "parts_solid",
            SOLID_WGSL,
            SOLID_VERTEX_STRIDE,
            &[(V3, 0), (V3, 12), (V3, 24), (V4, 36)],
            true,
            0,
            Less,
            false,
            TriangleList,
        ),
        build(
            "parts_line",
            LINE_WGSL,
            LINE_VERTEX_STRIDE,
            &[(V3, 0), (V4, 12), (V2, 28)],
            true,
            0,
            LessEqual,
            true,
            LineList,
        ),
        build(
            "parts_caliper",
            CALIPER_OVERLAY_WGSL,
            CALIPER_VERTEX_STRIDE,
            &[(V3, 0), (V3, 12), (V4, 24), (V2, 40)],
            true,
            16,
            Always,
            true,
            TriangleList,
        ),
        build(
            "parts_triad",
            TRIAD_WGSL,
            TRIAD_VERTEX_STRIDE,
            &[(V2, 0), (V4, 8)],
            false,
            0,
            Always,
            true,
            TriangleList,
        ),
    ]
}
