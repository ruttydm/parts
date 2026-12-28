#!/usr/bin/env python3
"""
CalculiX (ccx) & Analytical Linear-Elastic Orthotropic FEA CI Oracle (GIN-5840).

Validates CalculiX `.inp` decks exported by `parts-sim` against a JSON manifest
of 20 varied structural benchmark cases (uniaxial bars, slender/medium orthotropic
cantilevers, enclosure/bracket ribs, and hollow box-beams).

Backends (in priority order):
  1. `calculix`            -> runs real `ccx` on every `.inp` deck and compares
                              tip deflection & peak von Mises stress <= 5%.
  2. `analytical-structural` -> validates every `.inp` deck's full C3D8 topology,
                              positive hexahedral Jacobians, SPD orthotropic
                              constitutive constants, boundary/load integrity,
                              AND cross-checks every case against exact analytical
                              uniaxial / Timoshenko / hollow-tube theory <= 5%
                              (disabled when `--require-ccx` is supplied).
"""

from __future__ import annotations

import argparse
import json
import math
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple


# ============================================================================
# Strict CalculiX .inp Parser & Structural Deck Validator
# ============================================================================

def check_spd_3x3(m: List[List[float]]) -> bool:
    """Cholesky SPD check for a 3x3 symmetric compliance matrix."""
    l = [[0.0] * 3 for _ in range(3)]
    for i in range(3):
        for j in range(i + 1):
            if abs(m[i][j] - m[j][i]) > 1e-9 * max(abs(m[i][i]), 1.0):
                return False
            s = m[i][j] - sum(l[i][k] * l[j][k] for k in range(j))
            if i == j:
                if s <= 0.0 or not math.isfinite(s):
                    return False
                l[i][j] = math.sqrt(s)
            else:
                l[i][j] = s / l[j][j]
    return True


def parse_and_validate_inp(inp_path: Path, expected_load_n: float) -> Dict[str, Any]:
    """Parse a CalculiX .inp deck and verify full C3D8 mesh, material, BC, and load integrity."""
    errors: List[str] = []
    if not inp_path.is_file():
        return {"ok": False, "errors": [f"missing deck file: {inp_path}"]}

    lines = inp_path.read_text(encoding="utf-8").splitlines()
    section = ""
    section_opts: Dict[str, str] = {}

    nodes: Dict[int, Tuple[float, float, float]] = {}
    elements: Dict[int, List[int]] = {}
    nsets: Dict[str, List[int]] = {}
    elastic_vals: List[float] = []
    boundaries: List[Tuple[str, int, int]] = []
    cloads: List[Tuple[int, int, float]] = []

    saw_keywords = set()
    active_nset: Optional[str] = None

    for raw in lines:
        line = raw.strip()
        if not line or line.startswith("**"):
            continue
        if line.startswith("*"):
            parts = [p.strip() for p in line.split(",")]
            kw = parts[0].upper()
            saw_keywords.add(kw)
            section = kw
            section_opts = {}
            for opt in parts[1:]:
                if "=" in opt:
                    k, v = opt.split("=", 1)
                    section_opts[k.strip().upper()] = v.strip().upper()
            if kw == "*NSET":
                active_nset = section_opts.get("NSET", "")
                nsets.setdefault(active_nset, [])
            elif kw == "*NODE" and "NSET" in section_opts:
                active_nset = section_opts["NSET"]
                nsets.setdefault(active_nset, [])
            else:
                active_nset = None
            continue

        if section == "*NODE":
            toks = [t.strip() for t in line.split(",") if t.strip()]
            if len(toks) < 4:
                errors.append(f"malformed *NODE line: {line}")
                continue
            nid = int(toks[0])
            coords = (float(toks[1]), float(toks[2]), float(toks[3]))
            if nid <= 0 or nid in nodes:
                errors.append(f"invalid/duplicate node ID {nid}")
            nodes[nid] = coords
            if active_nset:
                nsets[active_nset].append(nid)
        elif section == "*ELEMENT":
            if section_opts.get("TYPE") != "C3D8":
                errors.append(f"expected TYPE=C3D8, got {section_opts.get('TYPE')}")
            toks = [t.strip() for t in line.split(",") if t.strip()]
            if len(toks) != 9:
                errors.append(f"expected 9 tokens in C3D8 element line, got {len(toks)}")
                continue
            eid = int(toks[0])
            conn = [int(t) for t in toks[1:]]
            if eid <= 0 or eid in elements:
                errors.append(f"invalid/duplicate element ID {eid}")
            elements[eid] = conn
        elif section == "*ELASTIC":
            toks = [t.strip() for t in line.split(",") if t.strip()]
            for t in toks:
                elastic_vals.append(float(t))
        elif section == "*NSET" and active_nset:
            toks = [t.strip() for t in line.split(",") if t.strip()]
            for t in toks:
                nsets[active_nset].append(int(t))
        elif section == "*BOUNDARY":
            toks = [t.strip() for t in line.split(",") if t.strip()]
            if len(toks) >= 3:
                boundaries.append((toks[0].upper(), int(toks[1]), int(toks[2])))
        elif section == "*CLOAD":
            toks = [t.strip() for t in line.split(",") if t.strip()]
            if len(toks) >= 3:
                cloads.append((int(toks[0]), int(toks[1]), float(toks[2])))

    required = {
        "*NODE",
        "*ELEMENT",
        "*MATERIAL",
        "*ELASTIC",
        "*SOLID SECTION",
        "*STEP",
        "*STATIC",
        "*BOUNDARY",
        "*CLOAD",
        "*END STEP",
    }
    missing = sorted(required - saw_keywords)
    if missing:
        errors.append(f"missing required CalculiX keywords: {missing}")

    if not nodes:
        errors.append("no nodes found in *NODE")
    if not elements:
        errors.append("no elements found in *ELEMENT")

    # Verify element connectivity and positive right-handed C3D8 Jacobians
    bad_conn = 0
    bad_jac = 0
    for eid, conn in elements.items():
        if len(set(conn)) != 8 or any(nid not in nodes for nid in conn):
            bad_conn += 1
            continue
        p0, p1, p3, p4 = nodes[conn[0]], nodes[conn[1]], nodes[conn[3]], nodes[conn[4]]
        e1 = (p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2])
        e2 = (p3[0] - p0[0], p3[1] - p0[1], p3[2] - p0[2])
        e3 = (p4[0] - p0[0], p4[1] - p0[1], p4[2] - p0[2])
        vol_corner = (
            e1[0] * (e2[1] * e3[2] - e2[2] * e3[1])
            - e1[1] * (e2[0] * e3[2] - e2[2] * e3[0])
            + e1[2] * (e2[0] * e3[1] - e2[1] * e3[0])
        )
        if vol_corner <= 0.0:
            bad_jac += 1
    if bad_conn:
        errors.append(f"{bad_conn} C3D8 elements have invalid node references")
    if bad_jac:
        errors.append(f"{bad_jac} C3D8 elements have non-positive Jacobian volume")

    # Verify orthotropic engineering constants (E1, E2, E3, nu12, nu13, nu23, G12, G13, G23)
    eng_const: Dict[str, float] = {}
    if len(elastic_vals) < 9:
        errors.append(f"expected >= 9 engineering constants, found {len(elastic_vals)}")
    else:
        e1, e2, e3, nu12, nu13, nu23, g12, g13, g23 = elastic_vals[:9]
        eng_const = {
            "E1": e1,
            "E2": e2,
            "E3": e3,
            "nu12": nu12,
            "nu13": nu13,
            "nu23": nu23,
            "G12": g12,
            "G13": g13,
            "G23": g23,
        }
        if min(e1, e2, e3, g12, g13, g23) <= 0.0:
            errors.append("non-positive elastic/shear modulus in *ELASTIC")
        else:
            s_mat = [
                [1.0 / e1, -nu12 / e1, -nu13 / e1],
                [-nu12 / e1, 1.0 / e2, -nu23 / e2],
                [-nu13 / e1, -nu23 / e2, 1.0 / e3],
            ]
            if not check_spd_3x3(s_mat):
                errors.append("orthotropic compliance matrix S is not positive definite")

    # Verify boundary DOFs cover 1, 2, 3
    fixed_dofs = set()
    for target, d1, d2 in boundaries:
        if target.isdigit():
            if int(target) not in nodes:
                errors.append(f"*BOUNDARY references missing node {target}")
        elif target not in nsets or not nsets[target]:
            errors.append(f"*BOUNDARY references missing/empty NSET {target}")
        for d in range(d1, d2 + 1):
            fixed_dofs.add(d)
    if not {1, 2, 3}.issubset(fixed_dofs):
        errors.append(f"*BOUNDARY does not constrain all 3 translational DOFs: {sorted(fixed_dofs)}")

    # Verify *CLOAD total force magnitude
    if not cloads:
        errors.append("no *CLOAD entries found")
    else:
        bad_load_nodes = [nid for nid, _, _ in cloads if nid not in nodes]
        if bad_load_nodes:
            errors.append(f"*CLOAD references missing nodes (count={len(bad_load_nodes)})")
        sum_force = abs(sum(val for _, _, val in cloads))
        if abs(sum_force - expected_load_n) > max(1e-2, 1e-3 * expected_load_n):
            errors.append(
                f"*CLOAD total {sum_force:.4f} N != expected {expected_load_n:.4f} N"
            )

    return {
        "ok": len(errors) == 0,
        "node_count": len(nodes),
        "element_count": len(elements),
        "engineering_constants": eng_const,
        "errors": errors,
    }


# ============================================================================
# CalculiX (ccx) Live Solver Backend
# ============================================================================

def run_ccx_case(inp_path: Path, ccx_bin: str) -> Tuple[Optional[float], Optional[float], List[str]]:
    """Run real CalculiX `ccx` on `inp_path` and parse tip deflection & peak von Mises stress."""
    errors: List[str] = []
    with tempfile.TemporaryDirectory(prefix="parts_ccx_") as tmpdir:
        tmp = Path(tmpdir)
        job = tmp / "job"
        shutil.copyfile(inp_path, tmp / "job.inp")
        proc = subprocess.run(
            [ccx_bin, "-i", str(job)],
            cwd=str(tmp),
            capture_output=True,
            text=True,
            timeout=120,
        )
        if proc.returncode != 0:
            errors.append(f"ccx exited with code {proc.returncode}: {proc.stderr[-300:]}")
            return None, None, errors

        dat_path = tmp / "job.dat"
        if not dat_path.is_file():
            errors.append("ccx produced no .dat output file")
            return None, None, errors

        disp_vals: List[float] = []
        stress_vms: List[float] = []
        mode = ""
        for raw in dat_path.read_text(encoding="utf-8", errors="replace").splitlines():
            low = raw.lower()
            if "displacements" in low:
                mode = "u"
                continue
            if "stresses" in low:
                mode = "s"
                continue
            toks = raw.split()
            if mode == "u" and len(toks) >= 4:
                try:
                    int(toks[0])
                    ux, uy, uz = float(toks[1]), float(toks[2]), float(toks[3])
                    disp_vals.append(math.sqrt(ux * ux + uy * uy + uz * uz))
                except ValueError:
                    pass
            elif mode == "s" and len(toks) >= 8:
                try:
                    int(toks[0])
                    int(toks[1])
                    sxx, syy, szz = float(toks[2]), float(toks[3]), float(toks[4])
                    sxy, sxz, syz = float(toks[5]), float(toks[6]), float(toks[7])
                    vm = math.sqrt(
                        0.5 * ((sxx - syy) ** 2 + (syy - szz) ** 2 + (szz - sxx) ** 2)
                        + 3.0 * (sxy * sxy + sxz * sxz + syz * syz)
                    )
                    stress_vms.append(vm)
                except ValueError:
                    pass

        if not disp_vals or not stress_vms:
            errors.append("failed to parse displacements/stresses from ccx .dat file")
            return None, None, errors

        mean_tip_disp = sum(disp_vals) / len(disp_vals)
        peak_vm = max(stress_vms)
        return mean_tip_disp, peak_vm, errors


# ============================================================================
# Analytical Reference Equations (Uniaxial, Orthotropic Timoshenko, Hollow Box)
# ============================================================================

def compute_analytical_reference(
    case: Dict[str, Any], ec: Dict[str, float]
) -> Tuple[float, float]:
    """Compute exact closed-form deflection (mm) and peak stress (MPa) from deck constants."""
    kind = case["kind"]
    l = float(case["length_mm"])
    w = float(case["width_mm"])
    h = float(case["height_mm"])
    f = float(case["load_n"])
    e_axis = ec["E1"]
    g_xz = ec["G13"]

    if kind == "uniaxial_bar":
        area = w * h
        defl = (f * l) / (e_axis * area)
        stress = f / area
        return defl, stress

    if kind == "hollow_box_beam":
        wall = float(case["wall_mm"])
        w_in = max(w - 2.0 * wall, 0.0)
        h_in = max(h - 2.0 * wall, 0.0)
        i_sec = (w * (h ** 3) - w_in * (h_in ** 3)) / 12.0
        # Shear area of hollow rectangular box beam is carried by the two vertical webs
        a_shear = 2.0 * wall * h
        defl = (f * (l ** 3)) / (3.0 * e_axis * i_sec) + (f * l) / (g_xz * a_shear)
        stress = (f * l * (0.5 * h)) / i_sec
        return defl, stress

    # Default: solid orthotropic rectangular Timoshenko cantilever beam (kappa = 5/6)
    i_sec = (w * (h ** 3)) / 12.0
    area = w * h
    kappa = 5.0 / 6.0
    defl = (f * (l ** 3)) / (3.0 * e_axis * i_sec) + (f * l) / (kappa * g_xz * area)
    stress = (6.0 * f * l) / (w * h * h)
    return defl, stress


# ============================================================================
# Main CLI Entry Point
# ============================================================================

def main() -> int:
    parser = argparse.ArgumentParser(
        description="CalculiX / Analytical Orthotropic H8 FEA CI Oracle (GIN-5840)"
    )
    parser.add_argument("deck_dir", type=Path, help="Directory containing exported .inp decks")
    parser.add_argument("--manifest", type=Path, required=True, help="JSON corpus manifest")
    parser.add_argument(
        "--require-ccx",
        action="store_true",
        help="Fail immediately if `ccx` (CalculiX) is not installed on PATH",
    )
    parser.add_argument("--json", action="store_true", help="Emit structured JSON report")
    args = parser.parse_args()

    ccx_bin = shutil.which("ccx")
    if args.require_ccx and not ccx_bin:
        msg = "CalculiX `ccx` not found on PATH and --require-ccx was specified."
        if args.json:
            print(json.dumps({"ok": False, "backend": "none", "error": msg}))
        else:
            print(f"ERROR: {msg}", file=sys.stderr)
        return 2

    backend = "calculix" if ccx_bin else "analytical-structural"
    manifest = json.loads(args.manifest.read_text(encoding="utf-8"))
    cases = manifest.get("cases", [])
    if not cases:
        print("ERROR: manifest contains no cases", file=sys.stderr)
        return 2

    results: List[Dict[str, Any]] = []
    max_defl_err = 0.0
    max_stress_err = 0.0
    passed_count = 0

    for case in cases:
        name = case["name"]
        inp_path = args.deck_dir / case["inp_file"]
        tol_pct = float(case.get("max_err_pct", 5.0))
        sim_defl = float(case["sim_deflection_mm"])
        sim_stress = float(case["sim_peak_stress_mpa"])

        deck_check = parse_and_validate_inp(inp_path, float(case["load_n"]))
        case_errors = list(deck_check["errors"])

        ref_defl: Optional[float] = None
        ref_stress: Optional[float] = None
        defl_err_pct = 100.0
        stress_err_pct = 100.0

        if deck_check["ok"]:
            if ccx_bin:
                ref_defl, ref_stress, ccx_errs = run_ccx_case(inp_path, ccx_bin)
                case_errors.extend(ccx_errs)
            else:
                ref_defl, ref_stress = compute_analytical_reference(
                    case, deck_check["engineering_constants"]
                )

            if ref_defl is not None and ref_stress is not None:
                defl_err_pct = abs(sim_defl - ref_defl) / max(abs(ref_defl), 1e-9) * 100.0
                stress_err_pct = abs(sim_stress - ref_stress) / max(abs(ref_stress), 1e-9) * 100.0
                max_defl_err = max(max_defl_err, defl_err_pct)
                max_stress_err = max(max_stress_err, stress_err_pct)
                if defl_err_pct > tol_pct:
                    case_errors.append(
                        f"deflection error {defl_err_pct:.2f}% > {tol_pct:.2f}% "
                        f"(sim={sim_defl:.5f} mm, ref={ref_defl:.5f} mm)"
                    )
                if stress_err_pct > tol_pct:
                    case_errors.append(
                        f"stress error {stress_err_pct:.2f}% > {tol_pct:.2f}% "
                        f"(sim={sim_stress:.3f} MPa, ref={ref_stress:.3f} MPa)"
                    )

        ok = len(case_errors) == 0
        if ok:
            passed_count += 1
        results.append(
            {
                "name": name,
                "kind": case["kind"],
                "ok": ok,
                "nodes": deck_check.get("node_count", 0),
                "elements": deck_check.get("element_count", 0),
                "sim_deflection_mm": sim_defl,
                "ref_deflection_mm": ref_defl,
                "defl_err_pct": round(defl_err_pct, 4),
                "sim_stress_mpa": sim_stress,
                "ref_stress_mpa": ref_stress,
                "stress_err_pct": round(stress_err_pct, 4),
                "errors": case_errors,
            }
        )

    summary = {
        "ok": passed_count == len(cases),
        "backend": backend,
        "cases_total": len(cases),
        "cases_passed": passed_count,
        "max_defl_err_pct": round(max_defl_err, 4),
        "max_stress_err_pct": round(max_stress_err, 4),
        "results": results,
    }

    if args.json:
        print(json.dumps(summary, indent=2))
    else:
        print(
            f"CalculiX FEA Oracle [{backend}]: {passed_count}/{len(cases)} passed "
            f"(max defl err {max_defl_err:.2f}%, max stress err {max_stress_err:.2f}%)"
        )
        for r in results:
            status = "PASS" if r["ok"] else "FAIL"
            print(
                f"  [{status}] {r['name']:<32} elems={r['elements']:<4} "
                f"defl_err={r['defl_err_pct']:5.2f}%  stress_err={r['stress_err_pct']:5.2f}%"
            )
            for err in r["errors"]:
                print(f"         -> {err}")

    return 0 if summary["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
