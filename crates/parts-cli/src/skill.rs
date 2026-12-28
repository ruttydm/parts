#![forbid(unsafe_code)]

//! BYO-harness agent skill (`parts skill --install`) teaching coding agents
//! to author, check, render, diff, and iterate on `.parts` CAD files in <2,000 tokens.

use std::fs;
use std::path::{Path, PathBuf};

/// Compact, zero-fluff `.parts` authoring & verification skill (<2,000 tokens).
pub const SKILL_MD: &str = r##"---
name: parts
description: Author, check, render, diff, and iterate on declarative `.parts` CAD files with the `parts` CLI and MCP server.
---

# `parts` — Declarative Pure-Rust CAD Skill

`parts` compiles single-file `.parts` models into watertight solids, proves calibrated hardware fits, renders headless `wgpu` PNGs, and exports STEP/3MF/STL.

## Hard Rules

1. **Mandatory units (`#UNIT!`):** Every dimension, angle, force, stress, or ratio MUST carry a unit (`mm`, `cm`, `in`, `deg`, `rad`, `N`, `MPa`, `%`). Bare numbers are dimensionless scalars only and fail `#UNIT!`.
2. **Named faces only (`#REF!`):** Address geometry by semantic path (`housing.seat`, `bracket.mounts[left]`, `clamp.insert_bore`), never integer face/edge indices. Ambiguous splits raise `#REF!` with candidate names.
3. **Drawn ≠ Printed (`#FIT!`, `#CAL!`):** FDM holes shrink (~0.14 mm on PETG / 0.4 mm nozzle). Bores are checked against a dated printer × nozzle × material calibration coupon (`#CAL!` if missing; `#FIT!` if printed gap violates spec).
4. **Diagnostics & exit codes:** `#UNIT!`, `#REF!`, `#SOLID!`, `#FIT!`, `#CAL!`, `#CLASH!`, `#WALL!`, `#OVERHANG!`, `#RETAIN!`, `#STALE!`, `#APPROX!`. Exits: `0` pass, `1` proof fail, `2` syntax/usage error. Never weaken `must` rules.

## `.parts 1` Syntax Cheatsheet

- **Header:** `parts 1`
- **Params (live sliders; `Keep` edits one token):** `param bore_d = 22.20 mm in 21.80..23.00 step 0.02 "Seat Ø"`
- **Typed `buy` SKUs (exact solid + cutout + tolerance):** `skf/608-2rs` (bearing), `ruthex/rx-m3x5.7` (M3 insert), `ruthex/rx-m2.5x4` (M2.5 insert), `din912/m4x12`, `din912/m3x10`, `din912/m3x20` (SHCS), `din6325/d3x16-steel` (dowel pin).
- **Imports:** `use board = import("vendor/rpi5.step")` (exact B-rep; STL/3MF flags `#APPROX!`), `use f = import_2d("mount.dxf")`.

```parts
part housing {
  material "PETG"
  color "#5fa39c"
  made by print(walls: 4, infill: 40%, supports: false)

  # 2D profiles (+, -, &) piped via |>
  profile = rect(56 mm, 24 mm) + circle(28 mm) - slot(12 mm, 5 mm) |> round(1.5 mm)

  # 3D ops: extrude, revolve, box, cylinder, shell, bore, pocket, chamfer, fillet, pattern, gear, draft, thread, loft
  solid = extrude(profile, 18 mm)
    |> pocket(rect(16 mm, 10 mm), depth: 4 mm) as recess
    |> shell(wall, open: solid.bottom)
    |> fillet(solid.inner_edges, 1.2 mm)
    |> chamfer(solid.outer_edges, 0.6 mm)
  boss  = cylinder(d: 14 mm, h: 12 mm) + box(x: 10 mm, y: 10 mm, z: 6 mm)
  ring  = revolve(profile, 360 deg)
  seat  = bore(bearing.od, fit: press(0.04..0.24 mm)) in solid.front
  holes = pattern(linear, count: 2, pitch: 44 mm) { seat ins_m3 in solid.top }

  bed on solid.bottom
  seam away from solid.front
}

assembly unit {
  place housing at origin
  mate  bearing to housing.seat.axis, centered: true
  joint pivot = revolute(arm.bore.axis to pin.axis, range: 0..115 deg)
}

must watertight(housing)
must no_clash(unit)
must fit(bearing in housing.seat, gap: 0.04..0.24 mm)
must wall >= 1.6 mm
must hold 35 N radial on housing.seat, safety_factor: 2.0
must printable(housing, overhang_max: 45 deg)
```

## Agent Verification Loop

```bash
parts notes model.parts --json                                   # 1. Human 3D review pins
parts check model.parts --strict --json                          # 2. Calibrated proofs (exit 1 on fail)
parts inspect model.parts --json                                 # 3. Faces, bores, bounds, mass
parts render model.parts --views quad --changes --dfm -o out.png # 4. Visual quad/DFM/diff PNG
parts diff model.parts --against base.parts --json               # 5. Added=green, removed=red, shifted=amber
parts build model.parts --format step|3mf|stl|ap242|dxf|cut-pdf|urdf -o out  # 6. Export CAD/CAM
parts calibrate generate|record|show [-o cal.toml]               # 7. Coupon & dated cal TOML
parts check model.parts --cal cal.toml --require-exact --json    # 8. Calibrated & exact check
parts slice model.parts [--infill gyroid|grid] [--cal cal.toml] -o out.gcode  # 9. Native G-code
parts slice model.parts --support-style tree --seam-style scarf --reinforce-fea --auto-orient # 10. FEA/tree/scarf
parts try model.parts --test all --fea [--orientation compare] [-o fea.png] # 11. XPBD + H8 FEA
parts cnc model.parts [--mode 3plus2] [--material al6061] [--json]          # 12. CNC DFM + ISO 286
parts fit 20 H7/g6 [--hole 20.01] [--shaft 19.99] [--json]                  # 13. ISO 286-1/2 fits
parts unfold model.parts [--format dxf|pdf|both] [-o out] [--json]          # 14. Sheet DXF + 1:1 PDF
parts urdf model.parts [-o urdf_dir] [--json]                               # 15. ROS/Isaac URDF
parts guide|bom|bundle|dispatch|packs <file>                                # 16. Guide, BOM, LAN, SKUs
parts mcp # MCP: parts_check, parts_inspect, parts_render, parts_diff, parts_notes, parts_try, parts_cnc, parts_unfold
```

## Example (`bracket.parts`)

```parts
parts 1
param bore_d = 22.20 mm in 21.80..23.00 step 0.02 "Bearing seat Ø"
param pitch  = 48.0 mm  in 36.0..64.0   step 1.0  "Mount pitch"
param wall   = 4.0 mm   in 2.0..7.0     step 0.5  "Wall"

buy bearing = "skf/608-2rs"
buy insert  = "ruthex/rx-m3x5.7"
buy screw   = "din912/m3x10"

part bracket {
  material "PETG"
  color "#4e8a84"
  made by print(walls: 4, infill: 40%, supports: false)

  base   = rect(pitch + 18 mm, 16 mm) |> round(2 mm)
  solid  = extrude(base, 14 mm) |> chamfer(solid.outer_edges, 0.5 mm)
  seat   = bore(bore_d, fit: press(0.04..0.24 mm)) in solid.front
  mounts = pattern(linear, count: 2, pitch: pitch) { seat insert in solid.top }

  bed on solid.bottom
  seam away from solid.front
}

assembly bracket_asm {
  place bracket at origin
  mate  bearing to bracket.seat.axis, centered: true
  mate  insert  to bracket.mounts
  mate  screw   to insert.thread
}

must watertight(bracket)
must no_clash(bracket_asm)
must fit(bearing in bracket.seat, gap: 0.04..0.24 mm)
must wall >= 1.6 mm
must hold 25 N radial on bracket.seat, safety_factor: 2.0

build bracket_asm {
  step "Press inserts" install insert  into bracket.mounts tool: "soldering iron"
  step "Seat bearing"  install bearing into bracket.seat
  step "Fasten"        fasten  screw   into insert.thread  tool: "2.5 mm hex key"
}
```
"##;

const SKILL_HELP: &str = "\
parts skill — install or inspect the <2,000-token `.parts` coding-agent skill

USAGE:
  parts skill --install [--target repo|claude|codex|opencode|cursor|all] [--dir <path>] [--json]
  parts skill --print
  parts skill --tokens [--json]

TARGETS:
  repo       <dir>/.agents/skills/parts/SKILL.md
  claude     ~/.claude/skills/parts/SKILL.md
  codex      ~/.codex/skills/parts/SKILL.md
  opencode   ~/.config/opencode/skills/parts/SKILL.md
  cursor     <dir>/.cursor/rules/parts.mdc
  all        all of the above (default for --install)
";

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SkillTarget {
    Repo,
    Claude,
    Codex,
    OpenCode,
    Cursor,
    All,
}

impl SkillTarget {
    pub fn from_str_name(s: &str) -> Option<Self> {
        match s.trim().to_ascii_lowercase().as_str() {
            "repo" | "agents" | "local" => Some(Self::Repo),
            "claude" | "claude-code" => Some(Self::Claude),
            "codex" => Some(Self::Codex),
            "opencode" | "open-code" => Some(Self::OpenCode),
            "cursor" => Some(Self::Cursor),
            "all" => Some(Self::All),
            _ => None,
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            Self::Repo => "repo",
            Self::Claude => "claude",
            Self::Codex => "codex",
            Self::OpenCode => "opencode",
            Self::Cursor => "cursor",
            Self::All => "all",
        }
    }
}

/// Returns the canonical `<2,000`-token `SKILL.md` document.
pub fn skill_markdown() -> &'static str {
    SKILL_MD
}

/// Conservative upper-bound BPE token estimator: `max(ceil(words * 4 / 3), ceil(chars / 3.6))`.
pub fn estimate_token_count(text: &str) -> usize {
    if text.is_empty() {
        return 0;
    }
    let words = text.split_whitespace().count();
    let chars = text.chars().count();
    let word_est = (words.saturating_mul(4)).div_ceil(3);
    // chars / 3.6 == (chars * 5) / 18
    let char_est = (chars.saturating_mul(5)).div_ceil(18);
    word_est.max(char_est)
}

/// Renders the Cursor `.mdc` rule variant using the exact body of `SKILL_MD`.
fn cursor_rule_markdown() -> String {
    let body = strip_yaml_frontmatter(SKILL_MD);
    format!(
        "---\ndescription: Author, verify, render, diff, and iterate on declarative .parts CAD models using the parts CLI and MCP server.\nglobs: [\"**/*.parts\", \"**/*.view.toml\"]\nalwaysApply: false\n---\n\n{body}"
    )
}

fn strip_yaml_frontmatter(md: &str) -> &str {
    let Some(rest) = md.strip_prefix("---\n") else {
        return md;
    };
    let Some(end) = rest.find("\n---\n") else {
        return md;
    };
    rest[end + 5..].trim_start_matches('\n')
}

/// Installs the `parts` skill for `target` using `base_dir` for repo/Cursor targets and
/// the current process's `HOME` (`USERPROFILE` on Windows) for user-global targets.
pub fn install_skill(target: SkillTarget, base_dir: &Path) -> Result<Vec<PathBuf>, String> {
    let home = std::env::var_os("HOME")
        .or_else(|| std::env::var_os("USERPROFILE"))
        .map(PathBuf::from);
    install_skill_with_home(target, base_dir, home.as_deref())
}

/// Testable installer accepting an explicit optional `home_dir` override.
pub fn install_skill_with_home(
    target: SkillTarget,
    base_dir: &Path,
    home_dir: Option<&Path>,
) -> Result<Vec<PathBuf>, String> {
    let targets: &[SkillTarget] = match target {
        SkillTarget::All => &[
            SkillTarget::Repo,
            SkillTarget::Claude,
            SkillTarget::Codex,
            SkillTarget::OpenCode,
            SkillTarget::Cursor,
        ],
        single => std::slice::from_ref(match single {
            SkillTarget::Repo => &SkillTarget::Repo,
            SkillTarget::Claude => &SkillTarget::Claude,
            SkillTarget::Codex => &SkillTarget::Codex,
            SkillTarget::OpenCode => &SkillTarget::OpenCode,
            SkillTarget::Cursor => &SkillTarget::Cursor,
            SkillTarget::All => unreachable!(),
        }),
    };

    let mut written = Vec::with_capacity(targets.len());
    for &t in targets {
        let (dest, content): (PathBuf, String) = match t {
            SkillTarget::Repo => (
                base_dir.join(".agents/skills/parts/SKILL.md"),
                SKILL_MD.to_string(),
            ),
            SkillTarget::Claude => {
                let home = home_dir.ok_or_else(|| {
                    "cannot determine HOME directory for Claude skill install".to_string()
                })?;
                (
                    home.join(".claude/skills/parts/SKILL.md"),
                    SKILL_MD.to_string(),
                )
            }
            SkillTarget::Codex => {
                let home = home_dir.ok_or_else(|| {
                    "cannot determine HOME directory for Codex skill install".to_string()
                })?;
                (
                    home.join(".codex/skills/parts/SKILL.md"),
                    SKILL_MD.to_string(),
                )
            }
            SkillTarget::OpenCode => {
                let home = home_dir.ok_or_else(|| {
                    "cannot determine HOME directory for OpenCode skill install".to_string()
                })?;
                (
                    home.join(".config/opencode/skills/parts/SKILL.md"),
                    SKILL_MD.to_string(),
                )
            }
            SkillTarget::Cursor => (
                base_dir.join(".cursor/rules/parts.mdc"),
                cursor_rule_markdown(),
            ),
            SkillTarget::All => unreachable!(),
        };

        if let Some(parent) = dest.parent()
            && !parent.as_os_str().is_empty()
        {
            fs::create_dir_all(parent)
                .map_err(|e| format!("failed to create {}: {e}", parent.display()))?;
        }
        fs::write(&dest, content.as_bytes())
            .map_err(|e| format!("failed to write {}: {e}", dest.display()))?;
        written.push(dest);
    }

    Ok(written)
}

/// CLI handler for `parts skill --install [--target repo|claude|codex|opencode|cursor|all] [--print] [--tokens]`.
pub fn run_skill_command(args: &[String]) -> i32 {
    let mut do_install = false;
    let mut do_print = false;
    let mut do_tokens = false;
    let mut json = false;
    let mut target = SkillTarget::All;
    let mut base_dir: Option<PathBuf> = None;

    let mut i = 0;
    while i < args.len() {
        let arg = args[i].as_str();
        if let Some(val) = arg.strip_prefix("--target=") {
            let Some(parsed) = SkillTarget::from_str_name(val) else {
                eprintln!(
                    "error: unknown --target '{val}' (expected repo|claude|codex|opencode|cursor|all)"
                );
                return 2;
            };
            target = parsed;
            i += 1;
            continue;
        }
        if let Some(val) = arg.strip_prefix("--dir=") {
            base_dir = Some(PathBuf::from(val));
            i += 1;
            continue;
        }

        match arg {
            "-h" | "--help" => {
                print!("{SKILL_HELP}");
                return 0;
            }
            "--install" => {
                do_install = true;
                i += 1;
            }
            "--print" => {
                do_print = true;
                i += 1;
            }
            "--tokens" => {
                do_tokens = true;
                i += 1;
            }
            "--json" => {
                json = true;
                i += 1;
            }
            "--target" => {
                let Some(val) = args.get(i + 1) else {
                    eprintln!(
                        "error: --target requires a value (repo|claude|codex|opencode|cursor|all)"
                    );
                    return 2;
                };
                let Some(parsed) = SkillTarget::from_str_name(val) else {
                    eprintln!(
                        "error: unknown --target '{val}' (expected repo|claude|codex|opencode|cursor|all)"
                    );
                    return 2;
                };
                target = parsed;
                i += 2;
            }
            "--dir" | "-C" => {
                let Some(val) = args.get(i + 1) else {
                    eprintln!("error: {arg} requires a directory path");
                    return 2;
                };
                base_dir = Some(PathBuf::from(val));
                i += 2;
            }
            other => {
                eprintln!("error: unknown option '{other}' for skill");
                return 2;
            }
        }
    }

    if !do_install && !do_print && !do_tokens {
        print!("{SKILL_HELP}");
        return 2;
    }

    let md = skill_markdown();
    let tokens = estimate_token_count(md);
    let chars = md.chars().count();
    let words = md.split_whitespace().count();

    let mut installed_paths: Vec<PathBuf> = Vec::new();
    if do_install {
        let dir = match base_dir {
            Some(d) => d,
            None => match std::env::current_dir() {
                Ok(d) => d,
                Err(e) => {
                    eprintln!("error: failed to read current working directory: {e}");
                    return 2;
                }
            },
        };
        match install_skill(target, &dir) {
            Ok(paths) => installed_paths = paths,
            Err(e) => {
                eprintln!("error: {e}");
                return 2;
            }
        }
    }

    if json {
        let payload = serde_json::json!({
            "target": target.label(),
            "tokens_estimate": tokens,
            "budget_tokens": 2000,
            "within_budget": tokens < 2000,
            "chars": chars,
            "words": words,
            "installed": installed_paths
                .iter()
                .map(|p| p.display().to_string())
                .collect::<Vec<_>>(),
            "markdown": if do_print { serde_json::Value::String(md.to_string()) } else { serde_json::Value::Null },
        });
        match serde_json::to_string_pretty(&payload) {
            Ok(s) => println!("{s}"),
            Err(e) => {
                eprintln!("error: failed to serialize skill info: {e}");
                return 2;
            }
        }
        return 0;
    }

    if do_install {
        println!(
            "Installed `parts` skill ({tokens} est. tokens, {chars} chars) to {} location(s):",
            installed_paths.len()
        );
        for p in &installed_paths {
            println!("  {}", p.display());
        }
    }

    if do_tokens {
        println!(
            "parts SKILL.md: {tokens} est. tokens (budget <2000) · {words} words · {chars} chars"
        );
    }

    if do_print {
        print!("{md}");
    }

    0
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::{SystemTime, UNIX_EPOCH};

    fn temp_root(tag: &str) -> PathBuf {
        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        std::env::temp_dir().join(format!("parts_skill_test_{nanos}_{tag}"))
    }

    #[test]
    fn skill_markdown_is_under_2000_tokens_and_complete() {
        let md = skill_markdown();
        let tokens = estimate_token_count(md);
        let chars = md.chars().count();
        assert!(
            tokens < 2000,
            "SKILL_MD must stay strictly below 2,000 tokens; got {tokens} ({chars} chars)"
        );
        assert!(
            (1050..=1850).contains(&tokens),
            "expected compact ~1,100-1,850 token skill, got {tokens} ({chars} chars)"
        );

        let cursor = cursor_rule_markdown();
        assert!(
            estimate_token_count(&cursor) < 2000,
            "Cursor .mdc variant must stay under 2,000 tokens"
        );

        // Frontmatter & core language/CLI/SKU requirements
        assert!(md.starts_with("---\nname: parts\ndescription:"));
        for required in [
            "parts 1",
            "param ",
            "skf/608-2rs",
            "ruthex/rx-m3x5.7",
            "ruthex/rx-m2.5x4",
            "din912/m4x12",
            "din912/m3x10",
            "din912/m3x20",
            "din6325/d3x16-steel",
            "import(",
            "made by print(",
            "|>",
            "extrude(",
            "revolve(",
            "box(",
            "cylinder(",
            "shell(",
            "bore(",
            "pocket(",
            "chamfer(",
            "fillet(",
            "pattern(",
            "bed on",
            "seam away from",
            "assembly ",
            "place ",
            "mate ",
            "joint ",
            "must ",
            "build ",
            "#UNIT!",
            "#REF!",
            "#FIT!",
            "#CAL!",
            "mm",
            "cm",
            "in",
            "deg",
            "rad",
            "MPa",
            "housing.seat",
            "parts check ",
            "--strict --json",
            "parts inspect ",
            "parts render ",
            "--views quad --changes --dfm",
            "parts diff ",
            "--against",
            "parts notes ",
            "parts build ",
            "--format step|3mf|stl",
            "parts calibrate ",
            "--cal cal.toml",
            "parts slice ",
            "parts cnc ",
            "parts fit ",
            "parts unfold ",
            "parts urdf ",
            "parts guide|bom|bundle|dispatch|packs",
            "parts mcp",
            "parts_cnc",
            "parts_unfold",
            "bracket.parts",
        ] {
            assert!(
                md.contains(required),
                "SKILL_MD missing required content: {required}"
            );
        }
    }

    #[test]
    fn install_skill_with_home_writes_all_harness_paths() {
        let root = temp_root("all");
        let base = root.join("repo");
        let home = root.join("home");

        let paths = install_skill_with_home(SkillTarget::All, &base, Some(&home))
            .expect("install all targets");
        assert_eq!(paths.len(), 5);

        let expected = [
            base.join(".agents/skills/parts/SKILL.md"),
            home.join(".claude/skills/parts/SKILL.md"),
            home.join(".codex/skills/parts/SKILL.md"),
            home.join(".config/opencode/skills/parts/SKILL.md"),
            base.join(".cursor/rules/parts.mdc"),
        ];
        assert_eq!(paths, expected);

        for p in &paths {
            let body = fs::read_to_string(p).expect("installed skill readable");
            assert!(body.contains("parts 1"));
            assert!(body.contains("bracket.parts"));
            assert!(estimate_token_count(&body) < 2000);
        }
        let cursor_body = fs::read_to_string(&paths[4]).unwrap();
        assert!(cursor_body.contains("globs:"));

        // Individual target check without HOME still works for Repo and Cursor
        let repo_only =
            install_skill_with_home(SkillTarget::Repo, &base, None).expect("repo without home");
        assert_eq!(repo_only, vec![base.join(".agents/skills/parts/SKILL.md")]);

        let claude_err = install_skill_with_home(SkillTarget::Claude, &base, None);
        assert!(claude_err.is_err());

        let _ = fs::remove_dir_all(&root);
    }

    #[test]
    fn run_skill_command_flags_and_exit_codes() {
        let root = temp_root("cli");
        let args = |xs: &[&str]| xs.iter().map(|s| (*s).to_string()).collect::<Vec<_>>();

        assert_eq!(run_skill_command(&args(&["--help"])), 0);
        assert_eq!(run_skill_command(&args(&["--tokens"])), 0);
        assert_eq!(run_skill_command(&args(&["--print"])), 0);
        assert_eq!(run_skill_command(&args(&[])), 2);
        assert_eq!(run_skill_command(&args(&["--target", "bogus"])), 2);

        let dir_s = root.display().to_string();
        assert_eq!(
            run_skill_command(&args(&["--install", "--target", "repo", "--dir", &dir_s])),
            0
        );
        assert!(root.join(".agents/skills/parts/SKILL.md").is_file());

        let _ = fs::remove_dir_all(&root);
    }
}
