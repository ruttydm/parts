#!/usr/bin/env bash
# Clean-room macOS `.app` bundle builder for `parts` (MIT OR Apache-2.0).
# Creates `Parts.app/Contents/{MacOS/parts, Info.plist, Resources/parts.icns}`
# with UTI document associations for .parts, .step, .3mf, and .stl, plus
# optional universal binary (arm64 + x86_64) and ad-hoc or Developer ID signing.
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd -- "${SCRIPT_DIR}/.." && pwd)"

OUT_DIR="${REPO_ROOT}/dist"
UNIVERSAL=0
BINARY_PATH=""
VERSION=""
SIGN_IDENTITY=""
DO_SIGN=0
CREATE_ZIP=0

usage() {
  cat <<'EOF'
Usage: scripts/mac-app.sh [OPTIONS]

Build a native macOS Parts.app bundle from source or a prebuilt binary.

Options:
  --universal          Build arm64 + x86_64 binaries and merge with lipo
  --binary <path>      Package an existing `parts` binary instead of compiling
  --out <dir>          Output directory for Parts.app (default: dist)
  --version <semver>   Bundle version string (default: read from Cargo.toml)
  --sign [identity]    Codesign Parts.app (default identity: "-" ad-hoc)
  --zip                Also emit Parts-<version>-macos[-universal].zip + .sha256
  -h, --help           Show this help message
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --universal)
      UNIVERSAL=1
      shift
      ;;
    --binary)
      if [[ $# -lt 2 ]]; then
        echo "error: --binary requires a path" >&2
        exit 2
      fi
      BINARY_PATH="$2"
      shift 2
      ;;
    --out)
      if [[ $# -lt 2 ]]; then
        echo "error: --out requires a directory" >&2
        exit 2
      fi
      OUT_DIR="$2"
      shift 2
      ;;
    --version)
      if [[ $# -lt 2 ]]; then
        echo "error: --version requires a value" >&2
        exit 2
      fi
      VERSION="$2"
      shift 2
      ;;
    --sign)
      DO_SIGN=1
      if [[ $# -ge 2 && "$2" != --* ]]; then
        SIGN_IDENTITY="$2"
        shift 2
      else
        SIGN_IDENTITY="-"
        shift
      fi
      ;;
    --zip)
      CREATE_ZIP=1
      shift
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      echo "error: unknown option '$1'" >&2
      usage >&2
      exit 2
      ;;
  esac
done

if [[ -z "${VERSION}" ]]; then
  VERSION="$(sed -nE 's/^version = "([^"]+)"/\1/p' "${REPO_ROOT}/Cargo.toml" | head -n 1)"
  VERSION="${VERSION:-0.1.0}"
fi

BUNDLE_SHORT_VERSION="${VERSION#v}"
BUNDLE_NUMERIC_VERSION="${BUNDLE_SHORT_VERSION%%-*}"

APP_DIR="${OUT_DIR}/Parts.app"
CONTENTS_DIR="${APP_DIR}/Contents"
MACOS_DIR="${CONTENTS_DIR}/MacOS"
RESOURCES_DIR="${CONTENTS_DIR}/Resources"

mkdir -p "${OUT_DIR}"

if [[ -z "${BINARY_PATH}" ]]; then
  if ! command -v cargo >/dev/null 2>&1; then
    echo "error: cargo not found on PATH" >&2
    exit 1
  fi

  if [[ "${UNIVERSAL}" -eq 1 ]]; then
    echo "Building macOS universal binary (aarch64-apple-darwin + x86_64-apple-darwin)..."
    (
      cd "${REPO_ROOT}"
      cargo build --release --locked --bin parts --target aarch64-apple-darwin
      cargo build --release --locked --bin parts --target x86_64-apple-darwin
    )
    if ! command -v lipo >/dev/null 2>&1; then
      echo "error: lipo not found (must run on macOS with Xcode command line tools)" >&2
      exit 1
    fi
    BINARY_PATH="${OUT_DIR}/parts-universal"
    lipo -create \
      "${REPO_ROOT}/target/aarch64-apple-darwin/release/parts" \
      "${REPO_ROOT}/target/x86_64-apple-darwin/release/parts" \
      -output "${BINARY_PATH}"
  else
    echo "Building native macOS binary (release, locked)..."
    (
      cd "${REPO_ROOT}"
      cargo build --release --locked --bin parts
    )
    BINARY_PATH="${REPO_ROOT}/target/release/parts"
  fi
fi

if [[ ! -f "${BINARY_PATH}" ]]; then
  echo "error: binary not found at ${BINARY_PATH}" >&2
  exit 1
fi

echo "Assembling ${APP_DIR}..."
rm -rf "${APP_DIR}"
mkdir -p "${MACOS_DIR}" "${RESOURCES_DIR}"

install -m 755 "${BINARY_PATH}" "${MACOS_DIR}/parts"
install -m 644 "${REPO_ROOT}/packaging/parts.svg" "${RESOURCES_DIR}/parts.svg"
install -m 644 "${REPO_ROOT}/LICENSE-MIT" "${RESOURCES_DIR}/LICENSE-MIT"
install -m 644 "${REPO_ROOT}/LICENSE-APACHE" "${RESOURCES_DIR}/LICENSE-APACHE"

build_icns() {
  local svg_path="${REPO_ROOT}/packaging/parts.svg"
  local icns_out="${RESOURCES_DIR}/parts.icns"
  local tmp_dir
  tmp_dir="$(mktemp -d)"
  trap 'rm -rf "${tmp_dir}"' RETURN

  local iconset="${tmp_dir}/parts.iconset"
  mkdir -p "${iconset}"

  local master_png="${tmp_dir}/parts-1024.png"
  if command -v rsvg-convert >/dev/null 2>&1; then
    rsvg-convert -w 1024 -h 1024 "${svg_path}" -o "${master_png}"
  elif command -v qlmanage >/dev/null 2>&1; then
    qlmanage -t -s 1024 -o "${tmp_dir}" "${svg_path}" >/dev/null 2>&1 || true
    if [[ -f "${tmp_dir}/parts.svg.png" ]]; then
      mv "${tmp_dir}/parts.svg.png" "${master_png}"
    fi
  elif command -v magick >/dev/null 2>&1; then
    magick -background none -density 384 "${svg_path}" -resize 1024x1024 "${master_png}"
  fi

  if [[ -f "${master_png}" && "$(uname -s)" == "Darwin" ]] && command -v sips >/dev/null 2>&1 && command -v iconutil >/dev/null 2>&1; then
    local sizes=(16 32 128 256 512)
    for sz in "${sizes[@]}"; do
      local sz2=$((sz * 2))
      sips -z "${sz}" "${sz}" "${master_png}" --out "${iconset}/icon_${sz}x${sz}.png" >/dev/null
      sips -z "${sz2}" "${sz2}" "${master_png}" --out "${iconset}/icon_${sz}x${sz}@2x.png" >/dev/null
    done
    iconutil -c icns "${iconset}" -o "${icns_out}"
    echo "Generated ${icns_out}"
  else
    echo "warning: skipping parts.icns synthesis (requires macOS sips+iconutil and rsvg-convert/qlmanage)" >&2
  fi
}

build_icns

cat > "${CONTENTS_DIR}/Info.plist" <<EOF
<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0">
<dict>
  <key>CFBundleDevelopmentRegion</key>
  <string>en</string>
  <key>CFBundleDisplayName</key>
  <string>parts</string>
  <key>CFBundleExecutable</key>
  <string>parts</string>
  <key>CFBundleIconFile</key>
  <string>parts</string>
  <key>CFBundleIdentifier</key>
  <string>org.parts-cad.parts</string>
  <key>CFBundleInfoDictionaryVersion</key>
  <string>6.0</string>
  <key>CFBundleName</key>
  <string>parts</string>
  <key>CFBundlePackageType</key>
  <string>APPL</string>
  <key>CFBundleShortVersionString</key>
  <string>${BUNDLE_SHORT_VERSION}</string>
  <key>CFBundleVersion</key>
  <string>${BUNDLE_NUMERIC_VERSION}</string>
  <key>LSApplicationCategoryType</key>
  <string>public.app-category.graphics-design</string>
  <key>LSMinimumSystemVersion</key>
  <string>13.0</string>
  <key>NSHighResolutionCapable</key>
  <true/>
  <key>NSSupportsAutomaticGraphicsSwitching</key>
  <true/>
  <key>NSHumanReadableCopyright</key>
  <string>Copyright (c) 2026 Parts Contributors. Dual-licensed MIT OR Apache-2.0.</string>
  <key>CFBundleDocumentTypes</key>
  <array>
    <dict>
      <key>CFBundleTypeName</key>
      <string>parts Declarative CAD Document</string>
      <key>CFBundleTypeRole</key>
      <string>Editor</string>
      <key>LSHandlerRank</key>
      <string>Owner</string>
      <key>LSItemContentTypes</key>
      <array>
        <string>org.parts-cad.parts-document</string>
      </array>
    </dict>
    <dict>
      <key>CFBundleTypeName</key>
      <string>STEP 3D CAD Model</string>
      <key>CFBundleTypeRole</key>
      <string>Viewer</string>
      <key>LSHandlerRank</key>
      <string>Alternate</string>
      <key>LSItemContentTypes</key>
      <array>
        <string>org.iso.step</string>
      </array>
    </dict>
    <dict>
      <key>CFBundleTypeName</key>
      <string>3MF Additive Manufacturing Model</string>
      <key>CFBundleTypeRole</key>
      <string>Viewer</string>
      <key>LSHandlerRank</key>
      <string>Alternate</string>
      <key>LSItemContentTypes</key>
      <array>
        <string>org.3mfconsortium.3mf</string>
      </array>
    </dict>
    <dict>
      <key>CFBundleTypeName</key>
      <string>STL Mesh Model</string>
      <key>CFBundleTypeRole</key>
      <string>Viewer</string>
      <key>LSHandlerRank</key>
      <string>Alternate</string>
      <key>LSItemContentTypes</key>
      <array>
        <string>public.standard-tesselated-geometry-format</string>
      </array>
    </dict>
  </array>
  <key>UTExportedTypeDeclarations</key>
  <array>
    <dict>
      <key>UTTypeIdentifier</key>
      <string>org.parts-cad.parts-document</string>
      <key>UTTypeDescription</key>
      <string>parts Declarative CAD Document</string>
      <key>UTTypeConformsTo</key>
      <array>
        <string>public.plain-text</string>
        <string>public.source-code</string>
      </array>
      <key>UTTypeTagSpecification</key>
      <dict>
        <key>public.filename-extension</key>
        <array>
          <string>parts</string>
        </array>
        <key>public.mime-type</key>
        <array>
          <string>text/x-parts</string>
        </array>
      </dict>
    </dict>
  </array>
  <key>UTImportedTypeDeclarations</key>
  <array>
    <dict>
      <key>UTTypeIdentifier</key>
      <string>org.iso.step</string>
      <key>UTTypeDescription</key>
      <string>ISO 10303 STEP 3D Model</string>
      <key>UTTypeConformsTo</key>
      <array>
        <string>public.3d-content</string>
        <string>public.plain-text</string>
      </array>
      <key>UTTypeTagSpecification</key>
      <dict>
        <key>public.filename-extension</key>
        <array>
          <string>step</string>
          <string>stp</string>
        </array>
        <key>public.mime-type</key>
        <array>
          <string>model/step</string>
        </array>
      </dict>
    </dict>
    <dict>
      <key>UTTypeIdentifier</key>
      <string>org.3mfconsortium.3mf</string>
      <key>UTTypeDescription</key>
      <string>3D Manufacturing Format</string>
      <key>UTTypeConformsTo</key>
      <array>
        <string>public.3d-content</string>
        <string>public.zip-archive</string>
      </array>
      <key>UTTypeTagSpecification</key>
      <dict>
        <key>public.filename-extension</key>
        <array>
          <string>3mf</string>
        </array>
        <key>public.mime-type</key>
        <array>
          <string>model/3mf</string>
        </array>
      </dict>
    </dict>
  </array>
</dict>
</plist>
EOF

if [[ "${DO_SIGN}" -eq 1 ]]; then
  if command -v codesign >/dev/null 2>&1; then
    echo "Codesigning ${APP_DIR} with identity '${SIGN_IDENTITY}'..."
    codesign --force --deep --sign "${SIGN_IDENTITY}" "${APP_DIR}"
    codesign --verify --deep --strict "${APP_DIR}"
  else
    echo "warning: codesign not available on this host; skipping signing" >&2
  fi
fi

if [[ "${CREATE_ZIP}" -eq 1 ]]; then
  ARCH_SUFFIX="macos"
  if [[ "${UNIVERSAL}" -eq 1 ]]; then
    ARCH_SUFFIX="macos-universal"
  fi
  ZIP_PATH="${OUT_DIR}/Parts-v${BUNDLE_SHORT_VERSION}-${ARCH_SUFFIX}.zip"
  rm -f "${ZIP_PATH}" "${ZIP_PATH}.sha256"
  if command -v ditto >/dev/null 2>&1; then
    ditto -c -k --sequesterRsrc --keepParent "${APP_DIR}" "${ZIP_PATH}"
  else
    (cd "${OUT_DIR}" && zip -r -y "${ZIP_PATH}" "Parts.app" >/dev/null)
  fi
  if command -v shasum >/dev/null 2>&1; then
    (cd "${OUT_DIR}" && shasum -a 256 "$(basename "${ZIP_PATH}")" > "$(basename "${ZIP_PATH}").sha256")
  elif command -v sha256sum >/dev/null 2>&1; then
    (cd "${OUT_DIR}" && sha256sum "$(basename "${ZIP_PATH}")" > "$(basename "${ZIP_PATH}").sha256")
  fi
  echo "Archived ${ZIP_PATH}"
fi

echo "Built macOS bundle: ${APP_DIR}"
