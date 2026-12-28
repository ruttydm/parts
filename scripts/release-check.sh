#!/usr/bin/env bash
# Comprehensive pre-publish & release verification gate for `parts` (MIT OR Apache-2.0).
# Verifies:
#   1. Canonical LICENSE-MIT and full Apache License 2.0 texts
#   2. #![forbid(unsafe_code)] across every workspace crate
#   3. Zero GPL / LGPL / AGPL dependencies via `cargo metadata`
#   4. `cargo fmt --all -- --check`
#   5. `cargo clippy --workspace --all-targets -- -D warnings`
#   6. `cargo test --workspace --locked`
#   7. Installer shell syntax (`bash -n` / `shellcheck`), XML, desktop entry, & Ruby syntax
#   8. `cargo package --list` readiness across every publishable crate
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd -- "${SCRIPT_DIR}/.." && pwd)"

RUN_FMT=1
RUN_CLIPPY=1
RUN_TESTS=1
STRICT_CLEAN=0

usage() {
  cat <<'EOF'
Usage: scripts/release-check.sh [OPTIONS]

Run pre-publish hygiene, licensing, unsafe-code, test, packaging, and installer checks.

Options:
  --skip-fmt       Skip cargo fmt --check
  --skip-clippy    Skip cargo clippy
  --skip-tests     Skip cargo test --workspace --locked
  --strict-clean   Require clean git working tree for cargo package --list
  -h, --help       Show this help message
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --skip-fmt)    RUN_FMT=0; shift ;;
    --skip-clippy) RUN_CLIPPY=0; shift ;;
    --skip-tests)  RUN_TESTS=0; shift ;;
    --strict-clean) STRICT_CLEAN=1; shift ;;
    -h|--help)     usage; exit 0 ;;
    *)
      echo "error: unknown option '$1'" >&2
      usage >&2
      exit 2
      ;;
  esac
done

cd "${REPO_ROOT}"

PASS_COUNT=0
FAIL_COUNT=0
RESULTS=()

step() {
  local label="$1"
  shift
  echo ""
  echo "==> ${label}"
  if "$@"; then
    PASS_COUNT=$((PASS_COUNT + 1))
    RESULTS+=("PASS  ${label}")
  else
    FAIL_COUNT=$((FAIL_COUNT + 1))
    RESULTS+=("FAIL  ${label}")
  fi
}

check_licenses() {
  python3 - <<'PY'
from pathlib import Path
import sys

mit = Path("LICENSE-MIT")
apache = Path("LICENSE-APACHE")

errors = []
if not mit.is_file():
    errors.append("missing LICENSE-MIT")
else:
    text = mit.read_text(encoding="utf-8")
    for needle in ("MIT License", "Permission is hereby granted, free of charge", "THE SOFTWARE IS PROVIDED \"AS IS\""):
        if needle not in text:
            errors.append(f"LICENSE-MIT missing expected clause: {needle}")

if not apache.is_file():
    errors.append("missing LICENSE-APACHE")
else:
    text = apache.read_text(encoding="utf-8")
    if len(text) < 10000:
        errors.append(f"LICENSE-APACHE looks truncated ({len(text)} bytes; full Apache-2.0 text is >10 KB)")
    for needle in (
        "Apache License",
        "Version 2.0, January 2004",
        "TERMS AND CONDITIONS FOR USE, REPRODUCTION, AND DISTRIBUTION",
        "1. Definitions.",
        "2. Grant of Copyright License.",
        "3. Grant of Patent License.",
        "9. Accepting Warranty or Additional Liability.",
        "END OF TERMS AND CONDITIONS",
    ):
        if needle not in text:
            errors.append(f"LICENSE-APACHE missing expected clause: {needle}")

if errors:
    for err in errors:
        print(f"ERROR: {err}", file=sys.stderr)
    sys.exit(1)

print(f"OK: LICENSE-MIT ({mit.stat().st_size} B) and LICENSE-APACHE ({apache.stat().st_size} B) verified.")
PY
}

check_forbid_unsafe() {
  python3 - <<'PY'
import json
import subprocess
import sys
from pathlib import Path

meta = json.loads(subprocess.check_output(
    ["cargo", "metadata", "--no-deps", "--format-version", "1"],
    text=True,
))

missing = []
checked = 0
for pkg in meta["packages"]:
    for target in pkg["targets"]:
        kinds = set(target["kind"])
        if not (kinds & {"lib", "bin", "rlib", "cdylib", "dylib", "proc-macro"}):
            continue
        src = Path(target["src_path"])
        if not src.is_file():
            missing.append(f"{pkg['name']}: missing {src}")
            continue
        checked += 1
        head = "\n".join(src.read_text(encoding="utf-8").splitlines()[:25])
        if "#![forbid(unsafe_code)]" not in head:
            missing.append(f"{pkg['name']} ({src}): missing #![forbid(unsafe_code)]")

if missing:
    for m in missing:
        print(f"ERROR: {m}", file=sys.stderr)
    sys.exit(1)

print(f"OK: verified #![forbid(unsafe_code)] across {checked} crate lib/bin root(s).")
PY
}

check_zero_copyleft_deps() {
  python3 - <<'PY'
import json
import re
import subprocess
import sys

meta = json.loads(subprocess.check_output(
    ["cargo", "metadata", "--format-version", "1"],
    text=True,
))

forbidden = re.compile(r"\b(A?L?GPL(?:-[0-9.]+)?|SSPL|EUPL|CDDL|CPAL)\b", re.IGNORECASE)
violations = []
for pkg in meta["packages"]:
    lic = pkg.get("license") or ""
    lic_file = pkg.get("license_file") or ""
    if not lic and not lic_file:
        violations.append(f"{pkg['name']} {pkg['version']}: missing license metadata")
    elif forbidden.search(lic):
        violations.append(f"{pkg['name']} {pkg['version']}: forbidden license '{lic}'")

if violations:
    for v in violations:
        print(f"ERROR: {v}", file=sys.stderr)
    sys.exit(1)

print(f"OK: audited {len(meta['packages'])} resolved packages — zero GPL/LGPL/AGPL dependencies.")
PY
}

check_scripts_and_packaging() {
  local sh_files=(
    "scripts/omarchy.sh"
    "scripts/mac-app.sh"
    "scripts/release-check.sh"
    "packaging/PKGBUILD"
  )
  for f in "${sh_files[@]}"; do
    bash -n "${f}"
    if command -v shellcheck >/dev/null 2>&1 && [[ "${f}" != "packaging/PKGBUILD" ]]; then
      shellcheck -x "${f}"
    fi
  done

  python3 - <<'PY'
import xml.etree.ElementTree as ET
from pathlib import Path
import sys

for xml_path in ("packaging/parts.svg", "packaging/parts.wxs"):
    p = Path(xml_path)
    if not p.is_file():
        print(f"ERROR: missing {xml_path}", file=sys.stderr)
        sys.exit(1)
    ET.parse(p)

desktop = Path("packaging/parts.desktop")
text = desktop.read_text(encoding="utf-8")
for key in ("[Desktop Entry]", "Type=Application", "Name=parts", "Exec=parts", "StartupWMClass=parts", "MimeType="):
    if key not in text:
        print(f"ERROR: packaging/parts.desktop missing {key}", file=sys.stderr)
        sys.exit(1)

print("OK: shell syntax, XML manifests (parts.svg, parts.wxs), and parts.desktop validated.")
PY

  if command -v desktop-file-validate >/dev/null 2>&1; then
    desktop-file-validate packaging/parts.desktop
  fi

  if command -v ruby >/dev/null 2>&1; then
    local rb
    for rb in .bowerbird/app/pipelines/*.rb .bowerbird/app/workflows/*.rb; do
      ruby -c "${rb}" >/dev/null
    done
    echo "OK: ruby -c passed for all .bowerbird templates."
  fi
}

check_cargo_package_list() {
  local crates=(
    parts-geom
    parts-lang
    parts-proof
    parts-sim
    parts-fab
    parts-view
    parts-cli
  )
  local dirty_flag=()
  if [[ "${STRICT_CLEAN}" -eq 0 ]]; then
    dirty_flag=(--allow-dirty)
  fi

  for crate in "${crates[@]}"; do
    local count
    count="$(cargo package --list "${dirty_flag[@]}" -p "${crate}" | wc -l | tr -d ' ')"
    echo "  ${crate}: ${count} packaged file(s)"
  done

  python3 - <<'PY'
import json
import subprocess

meta = json.loads(subprocess.check_output(
    ["cargo", "metadata", "--no-deps", "--format-version", "1"],
    text=True,
))
git_deps = []
for pkg in meta["packages"]:
    for dep in pkg["dependencies"]:
        src = dep.get("source") or ""
        if src.startswith("git+"):
            git_deps.append(f"{pkg['name']} -> {dep['name']} ({src})")

if git_deps:
    print("NOTE: git dependencies present (must be published versions before final `cargo publish`):")
    for item in sorted(set(git_deps)):
        print(f"  - {item}")
PY
}

step "Canonical MIT & Apache-2.0 license files" check_licenses
step "#![forbid(unsafe_code)] across workspace crates" check_forbid_unsafe
step "Zero GPL/LGPL/AGPL dependencies (cargo metadata)" check_zero_copyleft_deps

if [[ "${RUN_FMT}" -eq 1 ]]; then
  step "cargo fmt --all -- --check" cargo fmt --all -- --check
fi

if [[ "${RUN_CLIPPY}" -eq 1 ]]; then
  step "cargo clippy --workspace --all-targets -- -D warnings" \
    cargo clippy --workspace --all-targets -- -D warnings
fi

if [[ "${RUN_TESTS}" -eq 1 ]]; then
  step "cargo test --workspace --locked" cargo test --workspace --locked
fi

step "Installer scripts, XML, desktop entry & Bowerbird templates" check_scripts_and_packaging
step "cargo package --list readiness" check_cargo_package_list

echo ""
echo "================ RELEASE CHECK SUMMARY ================"
for line in "${RESULTS[@]}"; do
  echo "  ${line}"
done
echo "======================================================="
echo "Passed: ${PASS_COUNT}   Failed: ${FAIL_COUNT}"

if [[ "${FAIL_COUNT}" -gt 0 ]]; then
  exit 1
fi
