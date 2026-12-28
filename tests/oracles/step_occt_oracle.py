#!/usr/bin/env python3
"""
OCCT / ISO-10303-21 STEP AP214 & AP242 Round-Trip CI Oracle (GIN-5829 / GIN-5842).

Validates STEP AP214 (`AUTOMOTIVE_DESIGN`) and STEP AP242
(`AP242_MANAGED_MODEL_BASED_3D_ENGINEERING`) files exported by `parts-geom`
against a JSON manifest of expected geometric & semantic ground truth:
- bounding box ±0.01 mm
- cylindrical bore diameters ±0.005 mm
- solid volume ±0.01% under OCCT
- analytic & NURBS surface topology (`B_SPLINE_SURFACE_WITH_KNOTS`,
  `RATIONAL_B_SPLINE_SURFACE`, `OPEN_SHELL` / `CLOSED_SHELL`)
- AP242 RGB presentation colors (`COLOUR_RGB`, `STYLED_ITEM`,
  `MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION`)
- AP242 semantic PMI annotations (`DIMENSIONAL_SIZE`, `DATUM_FEATURE`,
  `DESCRIPTIVE_REPRESENTATION_ITEM`) and semantic `ADVANCED_FACE` names.

Backends (in priority order):
  1. `OCP` (cadquery-ocp)        -> full OpenCASCADE STEPControl_Reader + BRepCheck_Analyzer
  2. `OCC.Core` (pythonocc-core) -> full OpenCASCADE STEPControl_Reader + BRepCheck_Analyzer
  3. `FreeCAD` + `Part`          -> OpenCASCADE kernel via FreeCAD
  4. `iso10303-structural`       -> strict pure-Python ISO-10303-21 AP214/AP242 structural,
                                    manifold topology, NURBS, color, PMI, and exact analytic
                                    geometry validator (disabled when `--require-occt` is supplied).
"""

from __future__ import annotations

import argparse
import json
import math
import os
import re
import sys
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple


# ============================================================================
# Backend Detection
# ============================================================================

def detect_occt_backend() -> str:
    try:
        import OCP.STEPControl  # type: ignore  # noqa: F401
        return "ocp"
    except Exception:
        pass
    try:
        import OCC.Core.STEPControl  # type: ignore  # noqa: F401
        return "pythonocc"
    except Exception:
        pass
    try:
        import FreeCAD  # type: ignore  # noqa: F401
        import Part  # type: ignore  # noqa: F401
        return "freecad"
    except Exception:
        pass
    return "iso10303-structural"


# ============================================================================
# OpenCASCADE Backends (OCP / OCC.Core / FreeCAD)
# ============================================================================

def validate_with_ocp(step_path: Path, expected: Dict[str, Any], use_occ_core: bool = False) -> Dict[str, Any]:
    if use_occ_core:
        from OCC.Core.Bnd import Bnd_Box  # type: ignore
        from OCC.Core.BRepAdaptor import BRepAdaptor_Surface  # type: ignore
        from OCC.Core.BRepBndLib import brepbndlib  # type: ignore
        from OCC.Core.BRepCheck import BRepCheck_Analyzer  # type: ignore
        from OCC.Core.BRepGProp import brepgprop  # type: ignore
        from OCC.Core.GeomAbs import GeomAbs_Cylinder  # type: ignore
        from OCC.Core.GProp import GProp_GProps  # type: ignore
        from OCC.Core.IFSelect import IFSelect_RetDone  # type: ignore
        from OCC.Core.STEPControl import STEPControl_Reader  # type: ignore
        from OCC.Core.TopAbs import TopAbs_FACE  # type: ignore
        from OCC.Core.TopExp import TopExp_Explorer  # type: ignore
        from OCC.Core.TopoDS import topods  # type: ignore
    else:
        from OCP.Bnd import Bnd_Box  # type: ignore
        from OCP.BRepAdaptor import BRepAdaptor_Surface  # type: ignore
        from OCP.BRepBndLib import BRepBndLib as brepbndlib  # type: ignore
        from OCP.BRepCheck import BRepCheck_Analyzer  # type: ignore
        from OCP.BRepGProp import BRepGProp as brepgprop  # type: ignore
        from OCP.GeomAbs import GeomAbs_Cylinder  # type: ignore
        from OCP.GProp import GProp_GProps  # type: ignore
        from OCP.IFSelect import IFSelect_RetDone  # type: ignore
        from OCP.STEPControl import STEPControl_Reader  # type: ignore
        from OCP.TopAbs import TopAbs_FACE  # type: ignore
        from OCP.TopExp import TopExp_Explorer  # type: ignore
        from OCP.TopoDS import TopoDS as topods  # type: ignore

    errors: List[str] = []
    reader = STEPControl_Reader()
    status = reader.ReadFile(str(step_path))
    if status != IFSelect_RetDone:
        return {"ok": False, "errors": [f"STEPControl_Reader failed with status {status}"]}
    reader.TransferRoots()
    shape = reader.OneShape()

    analyzer = BRepCheck_Analyzer(shape)
    if not analyzer.IsValid():
        errors.append("BRepCheck_Analyzer reported invalid B-rep shape")

    props = GProp_GProps()
    if hasattr(brepgprop, "VolumeProperties_s"):
        brepgprop.VolumeProperties_s(shape, props)
    else:
        brepgprop.VolumeProperties(shape, props)
    vol = abs(float(props.Mass()))

    box = Bnd_Box()
    if hasattr(brepbndlib, "AddOptimal_s"):
        brepbndlib.AddOptimal_s(shape, box)
    else:
        brepbndlib.AddOptimal(shape, box)
    xmin, ymin, zmin, xmax, ymax, zmax = box.Get()
    bbox_min = [xmin, ymin, zmin]
    bbox_max = [xmax, ymax, zmax]

    cyl_diams: List[float] = []
    face_count = 0
    bspline_faces = 0
    exp = TopExp_Explorer(shape, TopAbs_FACE)
    while exp.More():
        face_count += 1
        face = topods.Face_s(exp.Current()) if hasattr(topods, "Face_s") else topods.Face(exp.Current())
        surf = BRepAdaptor_Surface(face, True)
        if surf.GetType() == GeomAbs_Cylinder:
            cyl_diams.append(2.0 * float(surf.Cylinder().Radius()))
        elif "BSpline" in str(surf.GetType()):
            bspline_faces += 1
        exp.Next()

    if "volume_mm3" in expected:
        exp_vol = float(expected["volume_mm3"])
        rel_err = abs(vol - exp_vol) / max(exp_vol, 1e-6)
        if rel_err > 1e-4:
            errors.append(f"volume mismatch: got {vol:.4f} mm³, expected {exp_vol:.4f} mm³ (rel {rel_err*100:.4f}% > 0.01%)")

    check_bbox(bbox_min, bbox_max, expected, errors, tol=0.01)
    check_bores(cyl_diams, expected, errors, tol=0.005)
    meta = inspect_ap242_semantics(step_path, expected, errors)

    return {
        "ok": len(errors) == 0,
        "volume_mm3": vol,
        "bbox_min": bbox_min,
        "bbox_max": bbox_max,
        "face_count": face_count,
        "bspline_faces": bspline_faces,
        "cyl_diameters_mm": sorted(set(round(d, 5) for d in cyl_diams)),
        **meta,
        "errors": errors,
    }


def validate_with_freecad(step_path: Path, expected: Dict[str, Any]) -> Dict[str, Any]:
    import Part  # type: ignore

    errors: List[str] = []
    shape = Part.read(str(step_path))
    if not shape.isValid():
        errors.append("FreeCAD Part.Shape.isValid() returned False")
    vol = abs(float(shape.Volume))
    bb = shape.BoundBox
    bbox_min = [float(bb.XMin), float(bb.YMin), float(bb.ZMin)]
    bbox_max = [float(bb.XMax), float(bb.YMax), float(bb.ZMax)]

    cyl_diams: List[float] = []
    for f in shape.Faces:
        s = f.Surface
        if hasattr(s, "Radius") and type(s).__name__ == "Cylinder":
            cyl_diams.append(2.0 * float(s.Radius))

    if "volume_mm3" in expected:
        exp_vol = float(expected["volume_mm3"])
        rel_err = abs(vol - exp_vol) / max(exp_vol, 1e-6)
        if rel_err > 1e-4:
            errors.append(f"volume mismatch: got {vol:.4f} mm³, expected {exp_vol:.4f} mm³ (rel {rel_err*100:.4f}% > 0.01%)")

    check_bbox(bbox_min, bbox_max, expected, errors, tol=0.01)
    check_bores(cyl_diams, expected, errors, tol=0.005)
    meta = inspect_ap242_semantics(step_path, expected, errors)

    return {
        "ok": len(errors) == 0,
        "volume_mm3": vol,
        "bbox_min": bbox_min,
        "bbox_max": bbox_max,
        "face_count": len(shape.Faces),
        "cyl_diameters_mm": sorted(set(round(d, 5) for d in cyl_diams)),
        **meta,
        "errors": errors,
    }


# ============================================================================
# Strict Pure-Python ISO-10303-21 AP214 Structural & Analytic Validator
# ============================================================================

RE_STMT = re.compile(r"^#(\d+)\s*=\s*(.+)$", re.DOTALL)
RE_ENTITY = re.compile(r"^([A-Z0-9_]+)\s*\((.*)\)$", re.DOTALL)
RE_REF = re.compile(r"#(\d+)")


def strip_comments(text: str) -> str:
    out: List[str] = []
    i = 0
    n = len(text)
    in_str = False
    while i < n:
        ch = text[i]
        if not in_str and ch == "/" and i + 1 < n and text[i + 1] == "*":
            i += 2
            while i + 1 < n and not (text[i] == "*" and text[i + 1] == "/"):
                i += 1
            i = min(i + 2, n)
            continue
        if ch == "'":
            in_str = not in_str
        out.append(ch)
        i += 1
    return "".join(out)


def split_statements(section: str) -> List[str]:
    stmts: List[str] = []
    buf: List[str] = []
    in_str = False
    for ch in section:
        if ch == "'":
            in_str = not in_str
        if ch == ";" and not in_str:
            s = "".join(buf).strip()
            if s:
                stmts.append(s)
            buf.clear()
        elif ch not in ("\r", "\n"):
            buf.append(ch)
    return stmts


def extract_refs_outside_strings(args: str) -> List[int]:
    # Strip single-quoted string literals before matching #id references
    cleaned = re.sub(r"'(?:''|[^'])*'", "''", args)
    return [int(m.group(1)) for m in RE_REF.finditer(cleaned)]


def parse_vec3(args: str) -> Optional[Tuple[float, float, float]]:
    m = re.search(r"\(\s*([^()]+)\s*\)\s*$", args)
    if not m:
        return None
    parts = [p.strip() for p in m.group(1).split(",")]
    if len(parts) < 3:
        return None
    try:
        return (float(parts[0]), float(parts[1]), float(parts[2]))
    except ValueError:
        return None


def parse_trailing_floats(args: str, count: int) -> List[float]:
    cleaned = re.sub(r"'(?:''|[^'])*'", "''", args)
    vals: List[float] = []
    for tok in reversed(cleaned.split(",")):
        t = tok.strip()
        try:
            vals.append(float(t))
            if len(vals) == count:
                break
        except ValueError:
            pass
    vals.reverse()
    return vals


def v_add(a: Tuple[float, float, float], b: Tuple[float, float, float]) -> Tuple[float, float, float]:
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def v_sub(a: Tuple[float, float, float], b: Tuple[float, float, float]) -> Tuple[float, float, float]:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def v_scale(a: Tuple[float, float, float], s: float) -> Tuple[float, float, float]:
    return (a[0] * s, a[1] * s, a[2] * s)


def v_dot(a: Tuple[float, float, float], b: Tuple[float, float, float]) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def v_cross(a: Tuple[float, float, float], b: Tuple[float, float, float]) -> Tuple[float, float, float]:
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def v_norm(a: Tuple[float, float, float]) -> Tuple[float, float, float]:
    l = math.sqrt(v_dot(a, a))
    if l < 1e-12:
        return (0.0, 0.0, 1.0)
    return (a[0] / l, a[1] / l, a[2] / l)


def ortho_basis(ax: Tuple[float, float, float]) -> Tuple[Tuple[float, float, float], Tuple[float, float, float]]:
    z = v_norm(ax)
    ref = (0.0, 0.0, 1.0) if abs(z[2]) < 0.9 else (1.0, 0.0, 0.0)
    u = v_norm(v_cross(z, ref))
    v = v_norm(v_cross(z, u))
    return u, v


def parse_first_step_string(args: str) -> str:
    m = re.search(r"'((?:''|[^'])*)'", args)
    if not m:
        return ""
    return m.group(1).replace("''", "'")


def inspect_ap242_semantics(
    step_path: Path, expected: Dict[str, Any], errors: List[str]
) -> Dict[str, Any]:
    """Validate AP242 schema, NURBS, RGB colors, PMI annotations, and semantic face names."""
    raw = strip_comments(step_path.read_text(encoding="utf-8"))
    upper = raw.upper()
    is_ap242 = "AP242_MANAGED_MODEL_BASED_3D_ENGINEERING" in upper
    is_ap214 = "AUTOMOTIVE_DESIGN" in upper

    req_schema = expected.get("require_schema")
    if req_schema:
        if req_schema.upper() == "AP242" and not is_ap242:
            errors.append("FILE_SCHEMA does not declare AP242_MANAGED_MODEL_BASED_3D_ENGINEERING")
        elif req_schema.upper() == "AP214" and not is_ap214:
            errors.append("FILE_SCHEMA does not declare AUTOMOTIVE_DESIGN (AP214)")
        elif req_schema.upper() not in upper:
            errors.append(f"FILE_SCHEMA missing required token '{req_schema}'")

    nurbs_count = len(re.findall(r"\bB_SPLINE_SURFACE_WITH_KNOTS\b", upper))
    rat_nurbs_count = len(re.findall(r"\bRATIONAL_B_SPLINE_SURFACE\b", upper))
    color_count = len(re.findall(r"\bCOLOUR_RGB\b", upper))
    styled_count = len(re.findall(r"\bSTYLED_ITEM\b", upper))
    pmi_dim_count = len(re.findall(r"\bDIMENSIONAL_SIZE\b", upper))
    pmi_datum_count = len(re.findall(r"\bDATUM_FEATURE\b", upper))
    pmi_dri_count = len(re.findall(r"DESCRIPTIVE_REPRESENTATION_ITEM\s*\(\s*'PARTS_PMI:", upper))
    pmi_total = max(pmi_dri_count, pmi_dim_count + pmi_datum_count)

    face_names = set()
    for m in re.finditer(r"ADVANCED_FACE\s*\(\s*'((?:''|[^'])*)'", raw, re.IGNORECASE):
        name = m.group(1).replace("''", "'")
        if name:
            face_names.add(name)

    if "min_nurbs_surfaces" in expected and nurbs_count < int(expected["min_nurbs_surfaces"]):
        errors.append(
            f"expected at least {expected['min_nurbs_surfaces']} NURBS surfaces, found {nurbs_count}"
        )
    if "min_rational_nurbs" in expected and rat_nurbs_count < int(expected["min_rational_nurbs"]):
        errors.append(
            f"expected at least {expected['min_rational_nurbs']} rational NURBS surfaces, found {rat_nurbs_count}"
        )
    if "min_colors" in expected:
        req_c = int(expected["min_colors"])
        if color_count < req_c or styled_count < req_c:
            errors.append(
                f"expected at least {req_c} COLOUR_RGB/STYLED_ITEM pairs, found colors={color_count}, styled={styled_count}"
            )
    if "min_pmi" in expected and pmi_total < int(expected["min_pmi"]):
        errors.append(f"expected at least {expected['min_pmi']} PMI annotations, found {pmi_total}")
    for req_face in expected.get("expected_face_names", []):
        if req_face not in face_names:
            errors.append(f"expected semantic ADVANCED_FACE '{req_face}' not found")

    return {
        "schema": "AP242" if is_ap242 else ("AP214" if is_ap214 else "UNKNOWN"),
        "nurbs_surface_count": nurbs_count,
        "rational_nurbs_count": rat_nurbs_count,
        "color_count": color_count,
        "styled_item_count": styled_count,
        "pmi_count": pmi_total,
    }


def validate_iso10303_structural(step_path: Path, expected: Dict[str, Any]) -> Dict[str, Any]:
    errors: List[str] = []
    raw = step_path.read_text(encoding="utf-8")
    cleaned = strip_comments(raw)

    # 1. Strict ISO-10303-21 framing check (supports both AP214 and AP242!)
    if "ISO-10303-21;" not in cleaned:
        errors.append("missing ISO-10303-21; header marker")
    if "END-ISO-10303-21;" not in cleaned:
        errors.append("missing END-ISO-10303-21; footer marker")
    if "HEADER;" not in cleaned or "DATA;" not in cleaned:
        errors.append("missing HEADER; or DATA; section")
    upper_cleaned = cleaned.upper()
    has_ap214 = "AUTOMOTIVE_DESIGN" in upper_cleaned
    has_ap242 = "AP242_MANAGED_MODEL_BASED_3D_ENGINEERING" in upper_cleaned
    if not (has_ap214 or has_ap242):
        errors.append(
            "FILE_SCHEMA declares neither AUTOMOTIVE_DESIGN (AP214) nor AP242_MANAGED_MODEL_BASED_3D_ENGINEERING (AP242)"
        )
    req_schema = expected.get("require_schema")
    if req_schema:
        if req_schema.upper() == "AP242" and not has_ap242:
            errors.append("FILE_SCHEMA does not declare AP242_MANAGED_MODEL_BASED_3D_ENGINEERING")
        elif req_schema.upper() == "AP214" and not has_ap214:
            errors.append("FILE_SCHEMA does not declare AUTOMOTIVE_DESIGN")
    if "SI_UNIT(.MILLI.,.METRE.)" not in cleaned.replace(" ", ""):
        errors.append("missing SI_UNIT(.MILLI.,.METRE.) millimeter context")

    data_idx = cleaned.find("DATA;")
    if data_idx < 0:
        return {"ok": False, "errors": errors}
    data_tail = cleaned[data_idx + 5 :]
    endsec_idx = data_tail.find("ENDSEC;")
    if endsec_idx < 0:
        errors.append("missing ENDSEC; closing DATA section")
        data_sec = data_tail
    else:
        data_sec = data_tail[:endsec_idx]

    entities: Dict[int, Tuple[str, str]] = {}
    all_refs: List[Tuple[int, int]] = []

    for stmt in split_statements(data_sec):
        m = RE_STMT.match(stmt)
        if not m:
            continue
        eid = int(m.group(1))
        rhs = m.group(2).strip()
        if eid in entities:
            errors.append(f"duplicate entity id #{eid}")
        if rhs.startswith("("):
            # Complex entity instance e.g. `( LENGTH_UNIT() NAMED_UNIT(*) ... )`
            entities[eid] = ("COMPLEX", rhs)
            for ref in extract_refs_outside_strings(rhs):
                all_refs.append((eid, ref))
            continue
        em = RE_ENTITY.match(rhs)
        if not em:
            errors.append(f"unparseable STEP entity #{eid}: {rhs[:60]}")
            continue
        kind = em.group(1).upper()
        args = em.group(2).strip()
        entities[eid] = (kind, args)
        for ref in extract_refs_outside_strings(args):
            all_refs.append((eid, ref))

    # 2. Zero dangling #id references
    dangling = [(src, dst) for (src, dst) in all_refs if dst not in entities]
    if dangling:
        preview = ", ".join(f"#{s}->#{d}" for s, d in dangling[:6])
        errors.append(f"{len(dangling)} dangling STEP entity references ({preview})")

    # 3. Parse geometry primitives
    points: Dict[int, Tuple[float, float, float]] = {}
    dirs: Dict[int, Tuple[float, float, float]] = {}
    for eid, (kind, args) in entities.items():
        if kind == "CARTESIAN_POINT":
            v = parse_vec3(args)
            if v is not None:
                points[eid] = v
        elif kind == "DIRECTION":
            v = parse_vec3(args)
            if v is not None:
                dirs[eid] = v_norm(v)

    axes: Dict[int, Tuple[Tuple[float, float, float], Tuple[float, float, float], Tuple[float, float, float]]] = {}
    for eid, (kind, args) in entities.items():
        if kind == "AXIS2_PLACEMENT_3D":
            refs = extract_refs_outside_strings(args)
            if refs and refs[0] in points:
                orig = points[refs[0]]
                z = dirs.get(refs[1], (0.0, 0.0, 1.0)) if len(refs) > 1 else (0.0, 0.0, 1.0)
                rx = dirs.get(refs[2], ortho_basis(z)[0]) if len(refs) > 2 else ortho_basis(z)[0]
                y = v_norm(v_cross(z, rx))
                x = v_norm(v_cross(y, z))
                axes[eid] = (orig, z, x)

    vertex_pts: Dict[int, Tuple[float, float, float]] = {}
    for eid, (kind, args) in entities.items():
        if kind == "VERTEX_POINT":
            refs = extract_refs_outside_strings(args)
            if refs and refs[0] in points:
                vertex_pts[eid] = points[refs[0]]

    # 4. Validate MANIFOLD_SOLID_BREP -> CLOSED_SHELL and SHELL_BASED_SURFACE_MODEL -> OPEN_SHELL
    breps = [eid for eid, (k, _) in entities.items() if k == "MANIFOLD_SOLID_BREP"]
    open_shells = [eid for eid, (k, _) in entities.items() if k == "OPEN_SHELL"]
    if not breps and not open_shells:
        errors.append("no MANIFOLD_SOLID_BREP or OPEN_SHELL entity found")

    valid_surfaces = {
        "PLANE",
        "CYLINDRICAL_SURFACE",
        "CONICAL_SURFACE",
        "SPHERICAL_SURFACE",
        "TOROIDAL_SURFACE",
        "B_SPLINE_SURFACE_WITH_KNOTS",
    }

    bb_min = [math.inf, math.inf, math.inf]
    bb_max = [-math.inf, -math.inf, -math.inf]

    def include_pt(p: Tuple[float, float, float]) -> None:
        for i in range(3):
            if p[i] < bb_min[i]:
                bb_min[i] = p[i]
            if p[i] > bb_max[i]:
                bb_max[i] = p[i]

    total_faces = 0
    surface_types_found = set()
    cyl_diams: List[float] = []
    face_names_found = set()
    nurbs_surface_count = 0
    rational_nurbs_count = 0

    def validate_face_entity(
        fid: int,
        shell_id: int,
        ec_fwd: Dict[int, int],
        ec_rev: Dict[int, int],
    ) -> None:
        nonlocal total_faces, nurbs_surface_count, rational_nurbs_count
        if fid not in entities or entities[fid][0] != "ADVANCED_FACE":
            errors.append(f"shell #{shell_id} references non-ADVANCED_FACE #{fid}")
            return
        total_faces += 1
        fname = parse_first_step_string(entities[fid][1])
        if fname:
            face_names_found.add(fname)
        f_refs = extract_refs_outside_strings(entities[fid][1])
        if len(f_refs) < 2:
            errors.append(f"ADVANCED_FACE #{fid} missing bounds or surface")
            return
        surf_id = f_refs[-1]
        bound_ids = f_refs[:-1]
        s_kind, s_args = entities.get(surf_id, ("MISSING", ""))
        is_complex_bspline = (
            s_kind == "COMPLEX"
            and "B_SPLINE_SURFACE" in s_args.upper()
            and "B_SPLINE_SURFACE_WITH_KNOTS" in s_args.upper()
        )
        if s_kind not in valid_surfaces and not is_complex_bspline:
            errors.append(f"ADVANCED_FACE #{fid} uses unsupported surface {s_kind}")
        elif is_complex_bspline:
            surface_types_found.add("B_SPLINE_SURFACE_WITH_KNOTS")
            nurbs_surface_count += 1
            if "RATIONAL_B_SPLINE_SURFACE" in s_args.upper():
                surface_types_found.add("RATIONAL_B_SPLINE_SURFACE")
                rational_nurbs_count += 1
            cp_refs = extract_refs_outside_strings(s_args)
            if not cp_refs:
                errors.append(f"rational B_SPLINE_SURFACE #{surf_id} has zero control points")
            for pid in cp_refs:
                if pid in points:
                    include_pt(points[pid])
        else:
            surface_types_found.add(s_kind)

        if s_kind == "B_SPLINE_SURFACE_WITH_KNOTS":
            nurbs_surface_count += 1
            cp_refs = extract_refs_outside_strings(s_args)
            if not cp_refs:
                errors.append(f"B_SPLINE_SURFACE_WITH_KNOTS #{surf_id} has zero control points")
            for pid in cp_refs:
                if pid in points:
                    include_pt(points[pid])
        elif s_kind == "CYLINDRICAL_SURFACE":
            vals = parse_trailing_floats(s_args, 1)
            if not vals or vals[0] <= 0.0:
                errors.append(f"CYLINDRICAL_SURFACE #{surf_id} has invalid radius")
            else:
                cyl_diams.append(2.0 * vals[0])
        elif s_kind == "CONICAL_SURFACE":
            vals = parse_trailing_floats(s_args, 2)
            s_refs = extract_refs_outside_strings(s_args)
            if len(vals) < 2 or vals[0] < 0.0 or not (0.0 < vals[1] < math.pi * 0.5):
                errors.append(f"CONICAL_SURFACE #{surf_id} has invalid (radius, semi_angle): {vals}")
            elif len(bound_ids) == 1 and s_refs and s_refs[0] in axes:
                c_orig, c_ax, _ = axes[s_refs[0]]
                apex = v_sub(c_orig, v_scale(c_ax, vals[0] / max(math.tan(vals[1]), 1e-7)))
                include_pt(apex)
        elif s_kind == "SPHERICAL_SURFACE":
            vals = parse_trailing_floats(s_args, 1)
            s_refs = extract_refs_outside_strings(s_args)
            if not vals or vals[0] <= 0.0:
                errors.append(f"SPHERICAL_SURFACE #{surf_id} has invalid radius")
            elif s_refs and s_refs[0] in axes:
                c = axes[s_refs[0]][0]
                r = vals[0]
                include_pt((c[0] - r, c[1] - r, c[2] - r))
                include_pt((c[0] + r, c[1] + r, c[2] + r))
        elif s_kind == "TOROIDAL_SURFACE":
            vals = parse_trailing_floats(s_args, 2)
            s_refs = extract_refs_outside_strings(s_args)
            if len(vals) < 2 or vals[1] <= 0.0 or vals[0] <= vals[1]:
                errors.append(f"TOROIDAL_SURFACE #{surf_id} has invalid radii: {vals}")
            elif s_refs and s_refs[0] in axes:
                c, ax, _ = axes[s_refs[0]]
                u, v = ortho_basis(ax)
                rmax = vals[0] + vals[1]
                rmin = vals[1]
                ex = rmax * math.hypot(u[0], v[0]) + rmin * abs(ax[0])
                ey = rmax * math.hypot(u[1], v[1]) + rmin * abs(ax[1])
                ez = rmax * math.hypot(u[2], v[2]) + rmin * abs(ax[2])
                include_pt((c[0] - ex, c[1] - ey, c[2] - ez))
                include_pt((c[0] + ex, c[1] + ey, c[2] + ez))

        for bnd_id in bound_ids:
            bk, ba = entities.get(bnd_id, ("MISSING", ""))
            if bk not in ("FACE_OUTER_BOUND", "FACE_BOUND"):
                errors.append(f"face #{fid} references invalid bound #{bnd_id} ({bk})")
                continue
            b_refs_inner = extract_refs_outside_strings(ba)
            if not b_refs_inner:
                continue
            lid = b_refs_inner[0]
            lk, la = entities.get(lid, ("MISSING", ""))
            if lk != "EDGE_LOOP":
                errors.append(f"bound #{bnd_id} references non-EDGE_LOOP #{lid} ({lk})")
                continue
            oes = extract_refs_outside_strings(la)
            if not oes:
                errors.append(f"EDGE_LOOP #{lid} is empty")
                continue

            loop_chain: List[Tuple[int, int]] = []
            for oe_id in oes:
                ok, oa = entities.get(oe_id, ("MISSING", ""))
                if ok != "ORIENTED_EDGE":
                    errors.append(f"EDGE_LOOP #{lid} references non-ORIENTED_EDGE #{oe_id}")
                    continue
                oe_refs = extract_refs_outside_strings(oa)
                if not oe_refs:
                    continue
                ec_id = oe_refs[0]
                oe_fwd = not oa.rstrip().endswith(".F.")
                if oe_fwd:
                    ec_fwd[ec_id] = ec_fwd.get(ec_id, 0) + 1
                else:
                    ec_rev[ec_id] = ec_rev.get(ec_id, 0) + 1

                eck, eca = entities.get(ec_id, ("MISSING", ""))
                if eck != "EDGE_CURVE":
                    errors.append(f"ORIENTED_EDGE #{oe_id} references non-EDGE_CURVE #{ec_id}")
                    continue
                ec_refs = extract_refs_outside_strings(eca)
                if len(ec_refs) < 3:
                    continue
                vs, ve, cid = ec_refs[0], ec_refs[1], ec_refs[2]
                if vs in vertex_pts:
                    include_pt(vertex_pts[vs])
                if ve in vertex_pts:
                    include_pt(vertex_pts[ve])
                loop_chain.append((vs, ve) if oe_fwd else (ve, vs))

                ck, ca = entities.get(cid, ("", ""))
                if ck == "B_SPLINE_CURVE_WITH_KNOTS":
                    for pid in extract_refs_outside_strings(ca):
                        if pid in points:
                            include_pt(points[pid])
                elif ck == "CIRCLE":
                    c_refs = extract_refs_outside_strings(ca)
                    rad_vals = parse_trailing_floats(ca, 1)
                    if c_refs and c_refs[0] in axes and rad_vals:
                        c_orig, c_z, c_x = axes[c_refs[0]]
                        c_y = v_norm(v_cross(c_z, c_x))
                        rad = rad_vals[0]
                        if vs == ve:
                            ex = rad * math.hypot(c_x[0], c_y[0])
                            ey = rad * math.hypot(c_x[1], c_y[1])
                            ez = rad * math.hypot(c_x[2], c_y[2])
                            include_pt((c_orig[0] - ex, c_orig[1] - ey, c_orig[2] - ez))
                            include_pt((c_orig[0] + ex, c_orig[1] + ey, c_orig[2] + ez))
                        elif vs in vertex_pts and ve in vertex_pts:
                            p0 = vertex_pts[vs]
                            p1 = vertex_pts[ve]
                            d0 = v_sub(p0, c_orig)
                            d1 = v_sub(p1, c_orig)
                            a0 = math.atan2(v_dot(d0, c_y), v_dot(d0, c_x))
                            a1 = math.atan2(v_dot(d1, c_y), v_dot(d1, c_x))
                            ec_same = not eca.rstrip().endswith(".F.")
                            da = (a1 - a0) if ec_same else (a0 - a1)
                            while da <= 1e-4:
                                da += math.tau
                            while da > math.tau + 1e-4:
                                da -= math.tau
                            sign = 1.0 if ec_same else -1.0
                            for axis_i in range(3):
                                uk = c_x[axis_i]
                                vk = c_y[axis_i]
                                if math.hypot(uk, vk) < 1e-7:
                                    continue
                                base = math.atan2(vk, uk)
                                for cand in (base, base + math.pi):
                                    rel = ((cand - a0) * sign) % math.tau
                                    if rel <= da + 1e-6:
                                        ang = a0 + sign * min(rel, da)
                                        pt = v_add(
                                            c_orig,
                                            v_add(
                                                v_scale(c_x, rad * math.cos(ang)),
                                                v_scale(c_y, rad * math.sin(ang)),
                                            ),
                                        )
                                        include_pt(pt)

            m = len(loop_chain)
            for idx in range(m):
                cur_end = loop_chain[idx][1]
                nxt_start = loop_chain[(idx + 1) % m][0]
                if cur_end != nxt_start:
                    errors.append(f"EDGE_LOOP #{lid} disconnected vertex #{cur_end} != #{nxt_start}")

    for bid in breps:
        b_refs = extract_refs_outside_strings(entities[bid][1])
        if not b_refs or entities.get(b_refs[0], ("", ""))[0] != "CLOSED_SHELL":
            errors.append(f"MANIFOLD_SOLID_BREP #{bid} does not reference a CLOSED_SHELL")
            continue
        shell_id = b_refs[0]
        face_ids = extract_refs_outside_strings(entities[shell_id][1])
        if not face_ids:
            errors.append(f"CLOSED_SHELL #{shell_id} has zero faces")
            continue

        ec_fwd: Dict[int, int] = {}
        ec_rev: Dict[int, int] = {}
        for fid in face_ids:
            validate_face_entity(fid, shell_id, ec_fwd, ec_rev)

        all_ecs = set(ec_fwd.keys()) | set(ec_rev.keys())
        unpaired = 0
        for ec_id in all_ecs:
            f_cnt = ec_fwd.get(ec_id, 0)
            r_cnt = ec_rev.get(ec_id, 0)
            if f_cnt != 1 or r_cnt != 1:
                unpaired += 1
        if unpaired > 0:
            errors.append(f"CLOSED_SHELL #{shell_id} has {unpaired} non-manifold/unpaired edges")

    for os_id in open_shells:
        face_ids = extract_refs_outside_strings(entities[os_id][1])
        if not face_ids:
            errors.append(f"OPEN_SHELL #{os_id} has zero faces")
            continue
        ec_fwd_o: Dict[int, int] = {}
        ec_rev_o: Dict[int, int] = {}
        for fid in face_ids:
            validate_face_entity(fid, os_id, ec_fwd_o, ec_rev_o)

    # 4b. Validate AP242 RGB colors & PMI annotations structurally
    color_count = 0
    styled_count = 0
    pmi_dim_count = 0
    pmi_datum_count = 0
    pmi_dri_count = 0
    for eid, (kind, args) in entities.items():
        if kind == "COLOUR_RGB":
            rgb = parse_trailing_floats(args, 3)
            if len(rgb) != 3 or any(c < -1e-5 or c > 1.0 + 1e-5 for c in rgb):
                errors.append(f"COLOUR_RGB #{eid} has invalid RGB components: {rgb}")
            else:
                color_count += 1
        elif kind == "STYLED_ITEM":
            styled_count += 1
        elif kind == "DIMENSIONAL_SIZE":
            pmi_dim_count += 1
        elif kind == "DATUM_FEATURE":
            pmi_datum_count += 1
        elif kind == "DESCRIPTIVE_REPRESENTATION_ITEM":
            tag = parse_first_step_string(args)
            if tag.startswith("PARTS_PMI:"):
                pmi_dri_count += 1

    pmi_total = max(pmi_dri_count, pmi_dim_count + pmi_datum_count)

    # 5. Manifest geometry, topology, NURBS, color & PMI assertions
    if "face_count" in expected:
        exp_fc = int(expected["face_count"])
        if total_faces != exp_fc:
            errors.append(f"face_count mismatch: got {total_faces}, expected {exp_fc}")

    if "surface_types" in expected:
        for req_s in expected["surface_types"]:
            if req_s not in surface_types_found:
                errors.append(f"expected surface {req_s} missing (found: {sorted(surface_types_found)})")

    if "min_nurbs_surfaces" in expected and nurbs_surface_count < int(expected["min_nurbs_surfaces"]):
        errors.append(
            f"expected at least {expected['min_nurbs_surfaces']} NURBS surfaces, found {nurbs_surface_count}"
        )
    if "min_rational_nurbs" in expected and rational_nurbs_count < int(expected["min_rational_nurbs"]):
        errors.append(
            f"expected at least {expected['min_rational_nurbs']} rational NURBS surfaces, found {rational_nurbs_count}"
        )
    if "min_colors" in expected:
        req_c = int(expected["min_colors"])
        if color_count < req_c or styled_count < req_c:
            errors.append(
                f"expected at least {req_c} COLOUR_RGB/STYLED_ITEM pairs, found colors={color_count}, styled={styled_count}"
            )
    if "min_pmi" in expected and pmi_total < int(expected["min_pmi"]):
        errors.append(f"expected at least {expected['min_pmi']} PMI annotations, found {pmi_total}")
    for req_face in expected.get("expected_face_names", []):
        if req_face not in face_names_found:
            errors.append(f"expected semantic ADVANCED_FACE '{req_face}' not found")

    if math.isfinite(bb_min[0]):
        check_bbox(bb_min, bb_max, expected, errors, tol=0.01)
    else:
        errors.append("failed to reconstruct finite bounding box from STEP entities")

    check_bores(cyl_diams, expected, errors, tol=0.005)

    return {
        "ok": len(errors) == 0,
        "schema": "AP242" if has_ap242 else "AP214",
        "bbox_min": [round(x, 5) for x in bb_min] if math.isfinite(bb_min[0]) else [],
        "bbox_max": [round(x, 5) for x in bb_max] if math.isfinite(bb_max[0]) else [],
        "face_count": total_faces,
        "nurbs_surface_count": nurbs_surface_count,
        "rational_nurbs_count": rational_nurbs_count,
        "color_count": color_count,
        "styled_item_count": styled_count,
        "pmi_count": pmi_total,
        "surface_types": sorted(surface_types_found),
        "cyl_diameters_mm": sorted(set(round(d, 5) for d in cyl_diams)),
        "errors": errors,
    }


def check_bbox(
    got_min: List[float],
    got_max: List[float],
    expected: Dict[str, Any],
    errors: List[str],
    tol: float,
) -> None:
    if "bbox_min" in expected:
        exp_min = expected["bbox_min"]
        for axis, idx in zip(("x", "y", "z"), range(3)):
            diff = abs(got_min[idx] - float(exp_min[idx]))
            if diff > tol:
                errors.append(f"bbox_min.{axis} mismatch: got {got_min[idx]:.5f}, expected {exp_min[idx]:.5f} (err {diff:.5f} > {tol})")
    if "bbox_max" in expected:
        exp_max = expected["bbox_max"]
        for axis, idx in zip(("x", "y", "z"), range(3)):
            diff = abs(got_max[idx] - float(exp_max[idx]))
            if diff > tol:
                errors.append(f"bbox_max.{axis} mismatch: got {got_max[idx]:.5f}, expected {exp_max[idx]:.5f} (err {diff:.5f} > {tol})")


def check_bores(
    got_diams: List[float],
    expected: Dict[str, Any],
    errors: List[str],
    tol: float,
) -> None:
    for exp_d in expected.get("bore_diameters_mm", []):
        target = float(exp_d)
        if not any(abs(g - target) <= tol for g in got_diams):
            errors.append(
                f"expected cylindrical bore Ø{target:.4f} mm not found within ±{tol} mm (found: {[round(d, 4) for d in got_diams]})"
            )


# ============================================================================
# CLI Entry Point
# ============================================================================

def main() -> int:
    parser = argparse.ArgumentParser(
        description="OCCT / ISO-10303-21 STEP AP214 round-trip oracle (GIN-5829)"
    )
    parser.add_argument("target", help="STEP file or directory containing .step files")
    parser.add_argument("--manifest", required=True, help="JSON manifest of expected part geometry")
    parser.add_argument(
        "--require-occt",
        action="store_true",
        help="Fail with exit code 2 if OpenCASCADE (OCP / OCC.Core / FreeCAD) is not installed",
    )
    parser.add_argument("--json", action="store_true", dest="as_json", help="Emit structured JSON report")
    args = parser.parse_args()

    detected = detect_occt_backend()
    if args.require_occt and detected == "iso10303-structural":
        report = {
            "backend": "none",
            "ok": False,
            "error": "--require-occt specified, but none of OCP, OCC.Core, or FreeCAD are installed",
        }
        if args.as_json:
            print(json.dumps(report, indent=2))
        else:
            print(f"ERROR: {report['error']}", file=sys.stderr)
        return 2

    backend_label = "occt" if detected in ("ocp", "pythonocc", "freecad") else "iso10303-structural"
    target = Path(args.target)
    manifest_data = json.loads(Path(args.manifest).read_text(encoding="utf-8"))
    parts_list = manifest_data.get("parts", manifest_data if isinstance(manifest_data, list) else [])

    results: List[Dict[str, Any]] = []
    passed = 0
    failed = 0

    for entry in parts_list:
        part_name = entry.get("name", "unnamed")
        if target.is_file():
            step_path = target
        else:
            step_path = target / entry["file"]

        if not step_path.exists():
            res = {"ok": False, "errors": [f"STEP file not found: {step_path}"]}
        elif detected == "ocp":
            res = validate_with_ocp(step_path, entry, use_occ_core=False)
        elif detected == "pythonocc":
            res = validate_with_ocp(step_path, entry, use_occ_core=True)
        elif detected == "freecad":
            res = validate_with_freecad(step_path, entry)
        else:
            res = validate_iso10303_structural(step_path, entry)

        res["name"] = part_name
        res["file"] = str(step_path.name)
        results.append(res)
        if res["ok"]:
            passed += 1
        else:
            failed += 1

    summary = {
        "backend": backend_label,
        "driver": detected,
        "total": len(results),
        "passed": passed,
        "failed": failed,
        "ok": failed == 0 and len(results) > 0,
        "results": results,
    }

    if args.as_json:
        print(json.dumps(summary, indent=2))
    else:
        print(f"STEP Oracle [{backend_label} / {detected}]: {passed}/{len(results)} passed, {failed} failed")
        for r in results:
            if not r["ok"]:
                print(f"  FAIL {r['name']} ({r['file']}): {'; '.join(r['errors'])}")

    return 0 if summary["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
