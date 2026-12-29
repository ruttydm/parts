use rune::Color;
use rune::color::{srgb_decode, srgb_encode};
use std::path::PathBuf;
use std::process::Command;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ThemePreset {
    Omarchy,
    Graphite,
    Gruvbox,
    Latte,
    RosePine,
}

impl ThemePreset {
    pub fn from_str_name(s: &str) -> Option<Self> {
        match s.trim().to_ascii_lowercase().as_str() {
            "omarchy" | "auto" => Some(Self::Omarchy),
            "graphite" | "dark" => Some(Self::Graphite),
            "gruvbox" => Some(Self::Gruvbox),
            "latte" | "light" | "catppuccin-latte" => Some(Self::Latte),
            "rose-pine" | "rosepine" | "rose" => Some(Self::RosePine),
            _ => None,
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            Self::Omarchy => "Omarchy",
            Self::Graphite => "Graphite",
            Self::Gruvbox => "Gruvbox",
            Self::Latte => "Latte",
            Self::RosePine => "Rosé Pine",
        }
    }

    pub fn next(self) -> Self {
        let has_omarchy = omarchy_colors_path().is_some();
        match self {
            Self::Omarchy => Self::Graphite,
            Self::Graphite => Self::Gruvbox,
            Self::Gruvbox => Self::Latte,
            Self::Latte => Self::RosePine,
            Self::RosePine => {
                if has_omarchy {
                    Self::Omarchy
                } else {
                    Self::Graphite
                }
            }
        }
    }

    pub fn resolve(self) -> Palette {
        match self {
            Self::Omarchy => load_omarchy_palette().unwrap_or_else(Palette::graphite),
            Self::Graphite => Palette::graphite(),
            Self::Gruvbox => Palette::gruvbox(),
            Self::Latte => Palette::latte(),
            Self::RosePine => Palette::rose_pine(),
        }
    }
}

/// Resolved UI colour roles for one theme.
///
/// Surfaces form a short tonal ladder (`sidebar` < `bg` < `surface` < `panel`/`raised`), so regions
/// separate by value instead of by outlines. `accent` is kept for previewed values and
/// the button that hands them to the agent (`Copy edit`); `pass`/`warn`/`fail` are only ever used for real proof state.
#[derive(Debug, Clone)]
pub struct Palette {
    /// Content canvas: code, tables, benches.
    pub bg: Color,
    /// Recessed window shell: top bar, sidebar, parameter rail, status bar.
    pub sidebar: Color,
    /// Floating sheets and HUD capsules above the viewport.
    pub panel: Color,
    /// Quiet resting fill: slider tracks, segmented-control wells, selected rows.
    pub surface: Color,
    pub surface_hover: Color,
    /// Elevated active pill inside a well, and secondary buttons.
    pub raised: Color,
    pub border: Color,
    pub border_strong: Color,
    pub text: Color,
    pub text_muted: Color,
    pub text_dim: Color,
    pub accent: Color,
    pub accent_soft: Color,
    pub accent_ink: Color,
    /// Readable ink on top of a solid `accent` fill.
    pub on_accent: Color,
    pub pass: Color,
    pub pass_soft: Color,
    pub warn: Color,
    pub warn_soft: Color,
    pub fail: Color,
    pub fail_soft: Color,
    pub info: Color,
    /// Drop-shadow colour (alpha included) for floating surfaces.
    pub shadow: Color,
    pub radius: f32,
    pub is_dark: bool,
    pub name: String,
    pub mono_font: Option<String>,
}

/// One ink per toolpath kind; see [`Palette::toolpath_inks`].
#[derive(Debug, Clone, Copy)]
pub struct ToolpathInks {
    pub outer: Color,
    pub arc: Color,
    pub inner: Color,
    pub infill: Color,
    pub support: Color,
    /// Moves the stress field asked for, drawn over whatever kind they are.
    pub reinforced: Color,
    pub travel: Color,
}

/// OKLab distance (×100) below which two thin lines side by side read as the same colour.
const DISTINCT_INK: f32 = 15.0;

fn ink_distance(a: Color, b: Color) -> f32 {
    let ([l0, a0, b0, _], [l1, a1, b1, _]) = (a.to_oklab(), b.to_oklab());
    ((l0 - l1).powi(2) + (a0 - a1).powi(2) + (b0 - b1).powi(2)).sqrt() * 100.0
}

/// The first candidate that stands clear of every ink in `taken`, or else the one that comes
/// closest to doing so.
fn pick_distinct(candidates: &[Color], taken: &[Color]) -> Color {
    let clearance = |c: Color| {
        taken
            .iter()
            .map(|&t| ink_distance(c, t))
            .fold(f32::MAX, f32::min)
    };
    candidates
        .iter()
        .copied()
        .find(|&c| clearance(c) >= DISTINCT_INK)
        .or_else(|| {
            candidates
                .iter()
                .copied()
                .max_by(|&a, &b| clearance(a).total_cmp(&clearance(b)))
        })
        .unwrap_or(Color::WHITE)
}

/// The few colours a theme really decides; every other role is derived from these.
struct Seed {
    name: &'static str,
    is_dark: bool,
    bg: Color,
    shell: Option<Color>,
    fg: Color,
    accent: Color,
    pass: Color,
    warn: Color,
    fail: Color,
    info: Color,
    radius: f32,
    mono_font: Option<String>,
}

impl Seed {
    fn compose(self) -> Palette {
        let Self {
            is_dark, bg, fg, ..
        } = self;
        let step = |t: f32| blend(bg, fg, t);

        let sidebar = self.shell.unwrap_or_else(|| {
            if is_dark {
                blend(bg, Color::BLACK, 0.16)
            } else {
                blend(bg, fg, 0.045)
            }
        });
        let (panel, surface, surface_hover, raised, border, border_strong) = if is_dark {
            (
                step(0.055),
                step(0.055),
                step(0.09),
                step(0.145),
                step(0.095),
                step(0.19),
            )
        } else {
            let paper = blend(bg, Color::WHITE, 0.72);
            (
                paper,
                step(0.075),
                step(0.11),
                Color::WHITE,
                step(0.12),
                step(0.22),
            )
        };

        // Every ink is checked against the least favourable surface it can land on.
        let grounds = [bg, sidebar, panel, surface];
        let ink = |c: Color, min: f32| {
            grounds
                .iter()
                .fold(c, |c, &g| ensure_contrast(c, g, min, is_dark))
        };
        let text = ink(fg, 8.0);
        let text_muted = ink(blend(bg, fg, 0.70), 5.6);
        let text_dim = ink(blend(bg, fg, 0.54), 4.5);

        let soft = |c: Color| blend(bg, c, if is_dark { 0.15 } else { 0.11 });
        // Proof inks also sit on their own tint: result pills, diff rows, the error banner.
        let proof = |c: Color| {
            let c = ink(c, 4.6);
            ensure_contrast(c, soft(c), 4.7, is_dark)
        };
        let pass = proof(self.pass);
        let warn = proof(self.warn);
        let fail = proof(self.fail);
        let info = ink(self.info, 4.6);
        let accent_ink = ink(self.accent, 4.6);

        let dark_ink = blend(self.accent, Color::BLACK, 0.86);
        let on_accent = if contrast_ratio(Color::WHITE, self.accent) >= 4.5 {
            Color::WHITE
        } else {
            dark_ink
        };

        Palette {
            bg,
            sidebar,
            panel,
            surface,
            surface_hover,
            raised,
            border,
            border_strong,
            text,
            text_muted,
            text_dim,
            accent: self.accent,
            accent_soft: soft(self.accent),
            accent_ink,
            on_accent,
            pass,
            pass_soft: soft(pass),
            warn,
            warn_soft: soft(warn),
            fail,
            fail_soft: soft(fail),
            info,
            shadow: if is_dark {
                Color::BLACK.alpha(0.42)
            } else {
                blend(fg, Color::BLACK, 0.4).alpha(0.16)
            },
            radius: self.radius,
            is_dark,
            name: self.name.into(),
            mono_font: self.mono_font,
        }
    }
}

impl Palette {
    /// Neutral warm-grey instrument housing with a single signal-orange control.
    pub fn graphite() -> Self {
        Seed {
            name: "Graphite",
            is_dark: true,
            bg: hex_u32(0x1b1c1d),
            shell: Some(hex_u32(0x151617)),
            fg: hex_u32(0xecebe7),
            accent: hex_u32(0xf5813f),
            pass: hex_u32(0x6fbf8f),
            warn: hex_u32(0xe2b45c),
            fail: hex_u32(0xf0716a),
            info: hex_u32(0x86aedb),
            radius: 6.0,
            mono_font: None,
        }
        .compose()
    }

    pub fn gruvbox() -> Self {
        Seed {
            name: "Gruvbox",
            is_dark: true,
            bg: hex_u32(0x282828),
            shell: Some(hex_u32(0x1f1f1e)),
            fg: hex_u32(0xebdbb2),
            accent: hex_u32(0x7daea3),
            pass: hex_u32(0xa9b665),
            warn: hex_u32(0xd8a657),
            fail: hex_u32(0xea6962),
            info: hex_u32(0x83a598),
            radius: 5.0,
            mono_font: None,
        }
        .compose()
    }

    pub fn latte() -> Self {
        Seed {
            name: "Latte",
            is_dark: false,
            bg: hex_u32(0xf4f5f8),
            shell: Some(hex_u32(0xe8eaf0)),
            fg: hex_u32(0x2f3346),
            accent: hex_u32(0x1e66f5),
            pass: hex_u32(0x2f8a45),
            warn: hex_u32(0xb26a08),
            fail: hex_u32(0xcf2743),
            info: hex_u32(0x04769c),
            radius: 6.0,
            mono_font: None,
        }
        .compose()
    }

    pub fn rose_pine() -> Self {
        Seed {
            name: "Rosé Pine",
            is_dark: true,
            bg: hex_u32(0x1f1d2e),
            shell: Some(hex_u32(0x181622)),
            fg: hex_u32(0xe0def4),
            accent: hex_u32(0xebbcba),
            pass: hex_u32(0x9ccfd8),
            warn: hex_u32(0xf6c177),
            fail: hex_u32(0xeb6f92),
            info: hex_u32(0xc4a7e7),
            radius: 6.0,
            mono_font: None,
        }
        .compose()
    }

    /// Corner radius for a control scaled from the desktop's rounding, so a square Omarchy setup
    /// (`decoration:rounding = 0`) stays square everywhere.
    pub fn rounded(&self, scale: f32) -> f32 {
        self.radius * scale
    }

    /// Line colours for the G-code preview. Toolpath kinds sit fractions of a millimetre apart, so
    /// they have to stay distinct from each other in every theme, a live Omarchy one included. An
    /// arc is always cyan; every other colour gives way when it comes too close to one before it.
    pub fn toolpath_inks(&self) -> ToolpathInks {
        let hues = |list: &[u32]| list.iter().map(|&h| hex_u32(h)).collect::<Vec<_>>();
        let arc = hex_u32(if self.is_dark { 0x22d3ee } else { 0x0891b2 });
        let inner = blend(self.bg, self.text, if self.is_dark { 0.46 } else { 0.38 });
        let outer = pick_distinct(&[self.accent_ink, self.text], &[arc]);
        // Never `warn` itself: status colours are for proof results.
        let warm = if self.is_dark {
            hues(&[0xf0d274, 0xdca03f, 0xc08af0])
        } else {
            hues(&[0xc2700a, 0xb04a9c, 0x4d8f1f])
        };
        let infill = pick_distinct(&warm, &[arc, outer, inner]);
        let spare = if self.is_dark {
            hues(&[0xc08af0, 0x9ad06a, 0xf0d274])
        } else {
            hues(&[0xa03fc4, 0x4d8f1f, 0xc2700a])
        };
        let support = pick_distinct(&spare, &[arc, outer, inner, infill]);
        let vivid = if self.is_dark {
            hues(&[0xe848a8, 0x6f9bff, 0x9ad06a])
        } else {
            hues(&[0xe0267a, 0x2f5fd0, 0x4d8f1f])
        };
        ToolpathInks {
            outer,
            arc,
            inner,
            infill,
            support,
            reinforced: pick_distinct(&vivid, &[arc, outer, inner, infill, support]),
            travel: self.text_dim.alpha(0.42),
        }
    }

    /// The amber of the 3D dimension line, for the glyph that stands for it on a floating pill. The
    /// line itself has a dark casing; on light paper the glyph darkens instead.
    pub fn caliper_ink(&self) -> Color {
        ensure_contrast(hex_u32(0xffb347), self.panel, 3.2, self.is_dark)
    }

    /// Resting fill of a button on a floating panel, where `raised` can be as light as the panel.
    pub fn on_panel(&self) -> Color {
        self.text.alpha(if self.is_dark { 0.12 } else { 0.09 })
    }

    /// Converts theme tokens to sRGB `[0..1]` colors for the 3D `wgpu` viewport:
    /// `(bg, grid, edge, accent)`.
    pub fn to_viewport_colors(&self) -> ([f32; 4], [f32; 4], [f32; 4], [f32; 3]) {
        // A lit seamless backdrop: lighter than the shell that frames it, tinted by the theme.
        let canvas = if self.is_dark {
            blend(self.bg, self.text, 0.045)
        } else {
            blend(self.bg, self.sidebar, 0.30)
        };
        let grid = blend(canvas, self.text, if self.is_dark { 0.30 } else { 0.42 });
        let edge = if self.is_dark {
            blend(self.bg, Color::BLACK, 0.72)
        } else {
            blend(self.text, Color::BLACK, 0.35)
        };
        let to_srgb4 = |c: Color, alpha: f32| {
            [
                srgb_encode(c.r.clamp(0.0, 1.0)),
                srgb_encode(c.g.clamp(0.0, 1.0)),
                srgb_encode(c.b.clamp(0.0, 1.0)),
                alpha,
            ]
        };
        let acc = [
            srgb_encode(self.accent.r.clamp(0.0, 1.0)),
            srgb_encode(self.accent.g.clamp(0.0, 1.0)),
            srgb_encode(self.accent.b.clamp(0.0, 1.0)),
        ];
        (
            to_srgb4(canvas, 1.0),
            to_srgb4(grid, if self.is_dark { 0.46 } else { 0.40 }),
            to_srgb4(edge, if self.is_dark { 0.62 } else { 0.50 }),
            acc,
        )
    }
}

#[inline]
fn hex_u32(rgb: u32) -> Color {
    Color::srgb(rgb)
}

/// `t` of the way from `a` to `b` in gamma-encoded sRGB, where equal steps look equal. (Rune's
/// `Color::mix` works in linear light, which makes small tints over dark surfaces far too bright.)
pub fn blend(a: Color, b: Color, t: f32) -> Color {
    let ch = |x: f32, y: f32| {
        let (x, y) = (
            srgb_encode(x.clamp(0.0, 1.0)),
            srgb_encode(y.clamp(0.0, 1.0)),
        );
        srgb_decode((x + (y - x) * t).clamp(0.0, 1.0))
    };
    Color {
        r: ch(a.r, b.r),
        g: ch(a.g, b.g),
        b: ch(a.b, b.b),
        a: a.a + (b.a - a.a) * t,
    }
}

pub fn parse_hex_color(raw: &str) -> Option<Color> {
    let s = raw.trim().trim_start_matches('#');
    if s.len() != 6 {
        return None;
    }
    let r = u8::from_str_radix(&s[0..2], 16).ok()?;
    let g = u8::from_str_radix(&s[2..4], 16).ok()?;
    let b = u8::from_str_radix(&s[4..6], 16).ok()?;
    Some(Color::srgb_u8(r, g, b))
}

pub fn contrast_ratio(a: Color, b: Color) -> f32 {
    let la = a.luminance().max(0.0);
    let lb = b.luminance().max(0.0);
    let (hi, lo) = if la >= lb { (la, lb) } else { (lb, la) };
    (hi + 0.05) / (lo + 0.05)
}

fn ensure_contrast(fg: Color, bg: Color, min_ratio: f32, toward_white: bool) -> Color {
    let target = if toward_white {
        Color::WHITE
    } else {
        Color::BLACK
    };
    for step in 0..=48 {
        let t = step as f32 / 48.0;
        let candidate = blend(fg, target, t);
        if contrast_ratio(candidate, bg) >= min_ratio {
            return candidate;
        }
    }
    target
}

/// Returns the active Omarchy `colors.toml` path if present on this system.
pub fn omarchy_colors_path() -> Option<PathBuf> {
    let home = std::env::var_os("HOME").map(PathBuf::from)?;
    let candidates = [
        home.join(".local/state/omarchy/current/theme/colors.toml"),
        home.join(".config/omarchy/current/theme/colors.toml"),
    ];
    candidates.into_iter().find(|p| p.is_file())
}

fn detect_mono_font() -> Option<String> {
    let out = Command::new("fc-match")
        .args(["-f", "%{family[0]}", "monospace"])
        .output()
        .ok()?;
    if !out.status.success() {
        return None;
    }
    let family = String::from_utf8_lossy(&out.stdout).trim().to_string();
    if family.is_empty() {
        None
    } else {
        Some(family)
    }
}

fn detect_hyprland_rounding() -> Option<f32> {
    let out = Command::new("hyprctl")
        .args(["-j", "getoption", "decoration:rounding"])
        .output()
        .ok()?;
    if !out.status.success() {
        return None;
    }
    let val: serde_json::Value = serde_json::from_slice(&out.stdout).ok()?;
    let int_val = val.get("int")?.as_i64()?;
    Some((int_val as f32).clamp(0.0, 10.0))
}

pub fn load_omarchy_palette() -> Option<Palette> {
    let path = omarchy_colors_path()?;
    let contents = std::fs::read_to_string(&path).ok()?;
    let radius = detect_hyprland_rounding().unwrap_or(6.0);
    let mono_font = detect_mono_font();
    parse_omarchy_toml(&contents, radius, mono_font)
}

/// Clean-room parser for Omarchy `colors.toml` into a calibrated `Palette`.
pub fn parse_omarchy_toml(
    contents: &str,
    radius: f32,
    mono_font: Option<String>,
) -> Option<Palette> {
    let doc: toml_edit::DocumentMut = contents.parse().ok()?;
    let lookup = |key: &str| -> Option<Color> {
        if let Some(s) = doc.get(key).and_then(|v| v.as_str()) {
            return parse_hex_color(s);
        }
        if let Some(tbl) = doc.get("colors").and_then(|v| v.as_table_like())
            && let Some(s) = tbl.get(key).and_then(|v| v.as_str())
        {
            return parse_hex_color(s);
        }
        None
    };

    let bg = lookup("background")?;
    let fg = lookup("foreground")?;
    let is_dark = bg.luminance() < 0.22;

    let accent = lookup("accent")
        .or_else(|| lookup("color4"))
        .or_else(|| lookup("color6"))
        .unwrap_or_else(|| {
            if is_dark {
                hex_u32(0xf08844)
            } else {
                hex_u32(0x1e66f5)
            }
        });

    let red_raw = lookup("color1")
        .or_else(|| lookup("color9"))
        .unwrap_or_else(|| {
            if is_dark {
                hex_u32(0xf06d69)
            } else {
                hex_u32(0xc9203d)
            }
        });
    let green_raw = lookup("color2")
        .or_else(|| lookup("color10"))
        .unwrap_or_else(|| {
            if is_dark {
                hex_u32(0x4cc38a)
            } else {
                hex_u32(0x267c3f)
            }
        });
    let yellow_raw = lookup("color3")
        .or_else(|| lookup("color11"))
        .unwrap_or_else(|| {
            if is_dark {
                hex_u32(0xe6b655)
            } else {
                hex_u32(0xaf6500)
            }
        });
    let blue_raw = lookup("color4")
        .or_else(|| lookup("color12"))
        .unwrap_or(accent);

    Some(
        Seed {
            name: "Omarchy",
            is_dark,
            bg,
            shell: None,
            fg,
            accent,
            pass: green_raw,
            warn: yellow_raw,
            fail: red_raw,
            info: blue_raw,
            radius: radius.clamp(0.0, 10.0),
            mono_font,
        }
        .compose(),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_ink_is_readable_on_every_surface_it_lands_on() {
        for preset in [
            ThemePreset::Graphite,
            ThemePreset::Gruvbox,
            ThemePreset::Latte,
            ThemePreset::RosePine,
        ] {
            let p = preset.resolve();
            for (ground_name, ground) in [
                ("bg", p.bg),
                ("sidebar", p.sidebar),
                ("panel", p.panel),
                ("surface", p.surface),
            ] {
                for (ink_name, ink) in [
                    ("text", p.text),
                    ("text_muted", p.text_muted),
                    ("text_dim", p.text_dim),
                    ("accent_ink", p.accent_ink),
                    ("pass", p.pass),
                    ("warn", p.warn),
                    ("fail", p.fail),
                ] {
                    let ratio = contrast_ratio(ink, ground);
                    assert!(
                        ratio >= 4.45,
                        "{}: {ink_name} on {ground_name} is only {ratio:.2}:1",
                        p.name
                    );
                }
            }
            for (name, soft, ink) in [
                ("pass", p.pass_soft, p.pass),
                ("warn", p.warn_soft, p.warn),
                ("fail", p.fail_soft, p.fail),
            ] {
                for (ink_name, ink) in [(name, ink), ("text", p.text), ("text_muted", p.text_muted)]
                {
                    let ratio = contrast_ratio(ink, soft);
                    assert!(
                        ratio >= 4.5,
                        "{}: {ink_name} on the {name} tint is only {ratio:.2}:1",
                        p.name
                    );
                }
            }
            assert!(
                contrast_ratio(p.text, p.raised) >= 4.5,
                "{}: the active pill is unreadable",
                p.name
            );
            assert!(
                contrast_ratio(p.on_accent, p.accent) >= 4.5,
                "{}: Keep label is unreadable on the accent fill",
                p.name
            );
        }
    }

    #[test]
    fn floating_pills_are_readable_in_every_theme() {
        for p in [
            Palette::graphite(),
            Palette::gruvbox(),
            Palette::latte(),
            Palette::rose_pine(),
        ] {
            let amber = contrast_ratio(p.caliper_ink(), p.panel);
            assert!(amber >= 3.0, "{}: caliper glyph {amber:.2}:1", p.name);
            let fill = p.on_panel();
            let button = blend(p.panel, Color { a: 1.0, ..fill }, fill.a);
            let label = contrast_ratio(p.text, button);
            assert!(label >= 4.5, "{}: button label {label:.2}:1", p.name);
            let edge = contrast_ratio(button, p.panel);
            assert!(
                edge >= 1.12,
                "{}: the button melts away {edge:.2}:1",
                p.name
            );
        }
    }

    #[test]
    fn square_desktops_stay_square() {
        let toml = "background = \"#1a1b26\"\nforeground = \"#c0caf5\"\n";
        let p = parse_omarchy_toml(toml, 0.0, None).expect("minimal colors.toml parses");
        assert_eq!(p.rounded(1.6), 0.0);
    }

    #[test]
    fn toolpath_kinds_stay_apart_in_every_theme() {
        for p in [
            Palette::graphite(),
            Palette::gruvbox(),
            Palette::latte(),
            Palette::rose_pine(),
        ] {
            let inks = p.toolpath_inks();
            let kinds = [
                ("outer", inks.outer, 3.0),
                ("arc", inks.arc, 3.0),
                ("infill", inks.infill, 3.0),
                ("support", inks.support, 3.0),
                ("reinforced", inks.reinforced, 3.0),
                // Inner walls recede on purpose.
                ("inner", inks.inner, 2.0),
            ];
            for (i, (a, ink, min)) in kinds.iter().enumerate() {
                for ground in [p.bg, p.panel] {
                    let ratio = contrast_ratio(*ink, ground);
                    assert!(ratio >= *min, "{}: {a} is only {ratio:.2}:1", p.name);
                }
                for (b, other, _) in &kinds[i + 1..] {
                    let apart = ink_distance(*ink, *other);
                    assert!(
                        apart >= DISTINCT_INK,
                        "{}: {a} and {b} are only {apart:.1} apart",
                        p.name
                    );
                }
            }
        }
    }
}
