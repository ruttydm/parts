#![forbid(unsafe_code)]

//! BYO-harness agent skill (`parts skill --install`) teaching coding agents
//! to author, check, render, diff, and iterate on `.parts` CAD files in <2,000 tokens.

use std::fs;
use std::path::{Path, PathBuf};

/// Compact, zero-fluff `.parts` v2.2 declarative authoring & verification skill (<2,000 tokens).
pub const SKILL_MD: &str = r##"---
name: parts
description: Author, check, measure, render, draw, diff, and iterate on `.parts` CAD files and STEP assemblies with the `parts` CLI and MCP server.
---

# `parts` v2.2 — Declarative CAD Skill

Compiles `.parts 1` & STEP AP214/AP242 to watertight B-rep solids, proves calibrated fits & multi-physics, measures faces, renders PNGs, and exports STEP/3MF/STL/DXF/PDF/URDF/G-code.

## Hard Rules

1. **Units (`#UNIT!`):** Every dimension/angle/force/stress/thermal/flow/torque/freq needs a unit (`mm`, `cm`, `in`, `deg`, `rad`, `N`, `MPa`, `%`, `W`, `cfm`, `N*m`, `C`, `Hz`). Bare numbers are scalars.
2. **Named faces (`#REF!`):** Semantic paths only (`housing.seat`, `bracket.mounts[left]`, `clamp.insert_bore`), never indices.
3. **Drawn ≠ Printed (`#FIT!`, `#CAL!`):** FDM bores shrink (~0.14 mm PETG/0.4 mm); checked vs dated coupons.
4. **Codes & exits:** `#UNIT!`, `#REF!`, `#SOLID!`, `#FIT!`, `#CAL!`, `#CLASH!`, `#WALL!`, `#OVERHANG!`, `#RETAIN!`, `#STALE!`, `#APPROX!`. Exit `0` pass, `1` fail, `2` syntax. Never weaken `must`.

## `.parts 1` Declarative DSL

- **Header/Params/Math:** `parts 1`, `name = "..."`, `material = "PETG"|"PA12-CF"|"6061-T6"`, `param wall = 3.2 mm in 2..6 step 0.2 "Wall"`, `let d = hypot(w,h)` (`sin/cos/tan/atan2/sqrt/hypot/clamp/min/max/abs/floor/ceil/round`, `pi`).
- **Bought SKUs:** `skf/608-2rs`, `skf/623-2rs`, `ruthex/rx-m3x5.7`, `ruthex/rx-m2.5x4`, `din912/m4x12`, `din912/m3x10`, `din912/m3x20`, `din6325/d3x16-steel`, `magnet/n52-6x3` (`.od/.id/.length/.pilot_d/.clearance/.head_d/.head_h`).
- **Imports:** `use b = import("rpi5.step")` (analytic STEP passes `--require-exact`; STL/3MF flags `#APPROX!`), `use f = import_2d("mount.dxf")`.
- **Profiles:** `rect(w,h)`, `rounded_rect(w,h,r)`, `circle(d)`, `slot(l,w)`, `c_jaw(open,depth,wall)`, `arch(w,h,r)`, `polygon([(x,y),...])`, `gear(t,mod,bore)`. Ops: `+`/`-`/`&`, `|> round|chamfer|offset|translate|rotate`.
- **Solids:** `extrude(p,h)`, `draft(p,h,ang)`, `loft([(p,z,rot:,scale:),...])`, `revolve([(r,z),...],360 deg)`, `box(w,d,h)`, `cylinder(d,h)`, `cone(db,dt,h)`, `sphere(d)`, `torus(maj,min)`, `thread(d,pitch,l)`, `sweep_helix(radius:,pitch:,turns:,wire_d:)`, `nurbs_canopy(w:,d:,crown_h:,thickness:,port_d:)`, `sheet_bracket(w:,base_l:,flange_h:,thickness:,bend_r:,angle:,k_factor:,material:)`, `rib(w:,d:,h:,r_start:,r_end:)`.
- **Pipe ops (`|>`):** `translate`, `rotate`, `mirror(x|y|z)`, `shell(wall,floor)`, `chamfer(d)`, `fillet(r)`, `variable_fillet(r_start:,r_end:)`, `trim_hole(u:,v:,d:)`, `pattern_linear`, `pattern_radial`, `bore(d,at:(x,y),depth:through)`, `pocket(p,depth:)`, `boss(at:(x,y),od:,bore:,h:)`, `union`/`subtract`/`intersect`.
- **Part meta:** `process = "cnc"|"sheet"|"print"|"pcb"`, `material`, `color`, `made by print(walls: 4, infill: 40%, supports: false)`, `seat hw in p.top at (x,y)`, `bed on p.bottom`, `seam away from p.outer[0]`. Paths use **part name**; `shell()`→`.rim`/`.floor`.
- **Assembly & URDF joints (`revolute|prismatic|helical|fixed`):**
  ```parts
  assembly unit {
    place base at (0 mm, 0 mm, 0 mm)
    mate  lid.bottom to base.top gap: 0.2 mm
    joint hinge = revolute(base, lid, axis: x, origin: (0 mm, 0 mm, 10 mm), range: 0 deg..90 deg)
  }
  ```
- **Physics & proofs:** `heat 15 W on pcb.die` · `fan 4010 on pod.intake, flow: 6.5 cfm` · `magnet "N52 6x3" in lid.mag` · `motor "NEMA17" on pod.flange, torque: 0.45 N*m` · `must watertight(a)` · `must no_clash(unit)` · `must fit(b in housing.seat, gap: 0.04..0.24 mm)` · `must wall >= 1.6 mm` · `must hold 35 N radial on housing.seat, safety_factor: 2.0` · `must keep pcb.die below 75 C` · `must keep warp below 0.25 mm` · `must resonate above 180 Hz` · `must survive drop 1.5 m onto concrete` · `must pull 2.0 N on lid.mag` · `must assemble 99.5% across 15..55 C`.

## Verification Loop

```bash
parts notes m.parts --json
parts check m.parts --strict --json [--cal cal.toml --require-exact]
parts inspect m.parts [--features] --json
parts measure m.parts face_a face_b [-o meas.png] --json
parts drawing m.parts [--paper a3|a4 --projection third|first --rev A] -o sheet.pdf --json
parts render m.parts --views quad --changes --dfm [--fea|--thermal|--flow|--modal|--optimize|--toolpath-fea|--measure a b] -o out.png
parts diff m.parts --against base.parts --json
parts build m.parts --format step|3mf|stl|ap242|dxf|cut-pdf|drawing|urdf -o out
parts calibrate generate|record|show [-o cal.toml]
parts try m.parts --fea [--orientation compare --toolpath-exact --nonlinear --warp --gradients --thermal --cfd --magnet --modal --drop 1.5 --montecarlo 1000 --json]
parts optimize m.parts --vol-frac 0.45 [--overhang 45|--cnc-3axis|--free] --json
parts slice m.parts [--infill gyroid|grid --pre-warp --mouse-ears --support-style tree --seam-style scarf --reinforce-fea --auto-orient] -o out.gcode
parts cnc m.parts [--mode 3plus2 --material al6061] --json
parts fit 20 H7/g6 [--hole 20.01 --shaft 19.99] --json
parts unfold m.parts [--format dxf|pdf|both] -o out --json
parts urdf m.parts -o urdf_dir --json
parts guide|bom|bundle|dispatch|packs <file>
parts mcp # 12 tools: parts_check, parts_inspect, parts_render, parts_diff, parts_notes, parts_try, parts_cnc, parts_unfold, parts_optimize, parts_multiphysics, parts_measure, parts_drawing
```

## Example (`bracket.parts`)

```parts
parts 1
param bore_d = 22.20 mm in 21.80..23.00 step 0.02 "Seat Ø"
param pitch  = 48.0 mm  in 36.0..64.0   step 1.0  "Pitch"
param wall   = 4.0 mm   in 2.0..7.0     step 0.5  "Wall"
buy bearing = "skf/608-2rs"
buy insert  = "ruthex/rx-m3x5.7"
buy screw   = "din912/m3x10"

part bracket {
  process = "print"
  material = "PETG"
  made by print(walls: 4, infill: 40%, supports: false)
  base   = rect(pitch + 18 mm, 16 mm) |> round(2 mm)
  solid  = extrude(base, 14 mm) |> chamfer(0.5 mm)
  seat   = bore(bore_d, at: (0 mm, 0 mm), depth: through)
  mounts = pattern(linear, count: 2, pitch: pitch) { seat insert in bracket.top }
  bed on bracket.bottom
  seam away from bracket.outer[0]
}

assembly bracket_asm {
  place bracket at (0 mm, 0 mm, 0 mm)
  mate  bearing to bracket.seat.axis, centered: true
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
            "parts_measure",
            "parts_drawing",
            "parts drawing ",
            "parts measure ",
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
