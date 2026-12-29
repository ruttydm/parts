//! Resolve presentation styles and named or RGB colours.

use super::lexer::{StepEntity, StepVal};
use std::collections::{HashMap, HashSet};

fn parse_predefined_colour(name: &str) -> Option<[f32; 3]> {
    match name.trim().to_ascii_lowercase().as_str() {
        "red" => Some([0.85, 0.20, 0.20]),
        "green" => Some([0.20, 0.72, 0.30]),
        "blue" => Some([0.22, 0.45, 0.85]),
        "yellow" => Some([0.92, 0.82, 0.22]),
        "magenta" => Some([0.80, 0.28, 0.72]),
        "cyan" => Some([0.22, 0.78, 0.84]),
        "white" => Some([0.92, 0.92, 0.92]),
        "black" => Some([0.14, 0.14, 0.16]),
        _ => None,
    }
}

pub(super) fn resolve_entity_colors(
    entities: &HashMap<usize, StepEntity>,
    ordered_ids: &[usize],
) -> HashMap<usize, [f32; 3]> {
    let mut colour_map: HashMap<usize, [f32; 3]> = HashMap::new();
    for &id in ordered_ids {
        let Some(ent) = entities.get(&id) else {
            continue;
        };
        if let Some(args) = ent.sub_args("COLOUR_RGB")
            && args.len() >= 4
            && let (Some(r), Some(g), Some(b)) =
                (args[1].as_f64(), args[2].as_f64(), args[3].as_f64())
        {
            colour_map.insert(
                id,
                [
                    (r as f32).clamp(0.0, 1.0),
                    (g as f32).clamp(0.0, 1.0),
                    (b as f32).clamp(0.0, 1.0),
                ],
            );
        } else if let Some(args) = ent.sub_args("DRAUGHTING_PRE_DEFINED_COLOUR")
            && let Some(cname) = args.first().and_then(StepVal::as_str)
            && let Some(rgb) = parse_predefined_colour(cname)
        {
            colour_map.insert(id, rgb);
        }
    }

    let mut target_colors: HashMap<usize, [f32; 3]> = HashMap::new();
    for &id in ordered_ids {
        let Some(ent) = entities.get(&id) else {
            continue;
        };
        let styled_args = ent
            .sub_args("STYLED_ITEM")
            .or_else(|| ent.sub_args("OVER_RIDING_STYLED_ITEM"));
        let Some(args) = styled_args else {
            continue;
        };
        if args.len() < 3 {
            continue;
        }
        let Some(target_id) = args[2].as_ref() else {
            continue;
        };
        let mut queue = Vec::new();
        args[1].collect_refs(&mut queue);
        let mut visited: HashSet<usize> = HashSet::new();
        let mut found_rgb = None;
        while let Some(cur) = queue.pop() {
            if !visited.insert(cur) {
                continue;
            }
            if let Some(&rgb) = colour_map.get(&cur) {
                found_rgb = Some(rgb);
                break;
            }
            if let Some(cent) = entities.get(&cur) {
                for r in cent.all_refs() {
                    queue.push(r);
                }
            }
        }
        if let Some(rgb) = found_rgb {
            // OVER_RIDING_STYLED_ITEM overrides earlier STYLED_ITEM
            if ent.has_sub("OVER_RIDING_STYLED_ITEM") || !target_colors.contains_key(&target_id) {
                target_colors.insert(target_id, rgb);
            }
        }
    }

    target_colors
}
