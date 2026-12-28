# `core-metric` — Open Hardware Pack (`parts.hardware/v1`)

Offline-first, version-controlled metric hardware library for `parts` (`MIT OR Apache-2.0`).

Each `.toml` file defines one standard off-the-shelf component using `schema = "parts.hardware/v1"`, carrying:

- **Exact manufacturer tolerance bands** (`{ nominal, min, max }` in millimeters) under `[dimensions]` so `parts-proof` can run worst-case interval stackup (`#FIT!`) instead of nominal-only checks.
- **FDM mating recommendations** under `[mating.fdm_bore]`, including recommended printed bore window, minimum bore depth, lead-in chamfer, minimum surrounding printed wall (`#WALL!`), and tool/iron clearance (`#RETAIN!`).
- **Offline loading order:** `parts-lang::hardware::load_all_hardware_packs` loads the built-in starter pack, overlays `~/.config/parts/packs/`, and then overlays `./hardware-packs/` in the active project so local overrides work with zero network access.

## Schema Reference (`parts.hardware/v1`)

```toml
schema = "parts.hardware/v1"
sku = "vendor/part-id"
label = "Human-readable component name"
category = "insert | screw | magnet | bearing | pin"
material = "Engineering material"
density_g_cm3 = 7.85
unit_cost_eur = 0.14
color = [0.68, 0.72, 0.77]

[dimensions]
od_mm = { nominal = 4.60, min = 4.55, max = 4.65 }
id_mm = { nominal = 3.00, min = 2.95, max = 3.05 }
length_mm = { nominal = 5.70, min = 5.60, max = 5.80 }
head_d_mm = { nominal = 4.60, min = 4.55, max = 4.65 }
head_h_mm = { nominal = 5.70, min = 5.60, max = 5.80 }

[mating.fdm_bore]
fit_class = "heat_set | clearance | press_pocket | snug_press | transition_pin"
recommended_bore_mm = { nominal = 4.00, min = 3.85, max = 4.15 }
min_depth_mm = 6.7
lead_in_chamfer_mm = 0.5
min_surrounding_wall_mm = 1.8
tool_access_mm = 12.0
```

## Included SKUs (14)

| File | SKU | Category | Nominal OD × Length |
|---|---|---|---|
| `ruthex-rx-m2x4.toml` | `ruthex/rx-m2x4` | Heat-set insert | Ø3.6 × 4.0 mm (M2) |
| `ruthex-rx-m2.5x4.toml` | `ruthex/rx-m2.5x4` | Heat-set insert | Ø3.9 × 4.0 mm (M2.5) |
| `ruthex-rx-m3x5.7.toml` | `ruthex/rx-m3x5.7` | Heat-set insert | Ø4.6 × 5.7 mm (M3) |
| `ruthex-rx-m4x8.1.toml` | `ruthex/rx-m4x8.1` | Heat-set insert | Ø6.3 × 8.1 mm (M4) |
| `ruthex-rx-m5x9.5.toml` | `ruthex/rx-m5x9.5` | Heat-set insert | Ø7.1 × 9.5 mm (M5) |
| `din912-m3x10.toml` | `din912/m3x10` | Socket cap screw | M3 × 10 mm |
| `din912-m3x20.toml` | `din912/m3x20` | Socket cap screw | M3 × 20 mm |
| `din912-m4x12.toml` | `din912/m4x12` | Socket cap screw | M4 × 12 mm |
| `din912-m5x16.toml` | `din912/m5x16` | Socket cap screw | M5 × 16 mm |
| `n52-d6x3.toml` | `magnet/n52-6x3` | N52 disc magnet | Ø6.0 × 3.0 mm |
| `n52-d8x3.toml` | `magnet/n52-8x3` | N52 disc magnet | Ø8.0 × 3.0 mm |
| `skf-608-2rs.toml` | `skf/608-2rs` | Ball bearing | Ø22 × Ø8 × 7 mm |
| `skf-623-2rs.toml` | `skf/623-2rs` | Ball bearing | Ø10 × Ø3 × 4 mm |
| `din6325-d3x16-steel.toml` | `din6325/d3x16-steel` | Dowel pin | Ø3.0 m6 × 16 mm |
