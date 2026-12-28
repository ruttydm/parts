#!/usr/bin/env bash
# Clean-room Omarchy / Linux installer for `parts` (MIT OR Apache-2.0).
# Builds `parts` from source with Cargo and installs binary, SVG icon,
# freedesktop .desktop entry, and .parts MIME registration under ~/.local.
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd -- "${SCRIPT_DIR}/.." && pwd)"

PREFIX="${HOME}/.local"
XDG_DATA="${XDG_DATA_HOME:-${HOME}/.local/share}"
ACTION="install"
SKIP_BUILD=0

usage() {
  cat <<'EOF'
Usage: scripts/omarchy.sh [OPTIONS]

Install or remove `parts` on Omarchy and standard Linux desktops.

Options:
  --prefix <dir>   Install binary under <dir>/bin (default: ~/.local)
  --skip-build     Reuse existing target/release/parts instead of running cargo build
  --remove         Uninstall binary, icon, desktop entry, and MIME registration
  -h, --help       Show this help message
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --remove|--uninstall)
      ACTION="remove"
      shift
      ;;
    --prefix)
      if [[ $# -lt 2 ]]; then
        echo "error: --prefix requires a directory argument" >&2
        exit 2
      fi
      PREFIX="$2"
      shift 2
      ;;
    --skip-build)
      SKIP_BUILD=1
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

BIN_DIR="${PREFIX}/bin"
BIN_PATH="${BIN_DIR}/parts"
APP_DIR="${XDG_DATA}/applications"
DESKTOP_PATH="${APP_DIR}/parts.desktop"
ICON_DIR="${XDG_DATA}/icons/hicolor/scalable/apps"
ICON_PATH="${ICON_DIR}/parts.svg"
MIME_DIR="${XDG_DATA}/mime/packages"
MIME_PATH="${MIME_DIR}/parts.xml"

refresh_desktop_caches() {
  if command -v update-desktop-database >/dev/null 2>&1; then
    update-desktop-database "${APP_DIR}" >/dev/null 2>&1 || true
  fi
  if command -v update-mime-database >/dev/null 2>&1; then
    update-mime-database "${XDG_DATA}/mime" >/dev/null 2>&1 || true
  fi
  if command -v gtk-update-icon-cache >/dev/null 2>&1; then
    gtk-update-icon-cache -f -t "${XDG_DATA}/icons/hicolor" >/dev/null 2>&1 || true
  fi
}

if [[ "${ACTION}" == "remove" ]]; then
  echo "Removing parts from ${PREFIX} and ${XDG_DATA}..."
  rm -f "${BIN_PATH}" "${DESKTOP_PATH}" "${ICON_PATH}" "${MIME_PATH}"
  refresh_desktop_caches
  echo "Removed parts cleanly."
  exit 0
fi

if [[ "${SKIP_BUILD}" -eq 0 ]]; then
  if ! command -v cargo >/dev/null 2>&1; then
    cat >&2 <<'EOF'
error: `cargo` not found on PATH.
Install a Rust toolchain first:
  curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs | sh
EOF
    exit 1
  fi

  echo "Building parts (release, locked)..."
  (
    cd "${REPO_ROOT}"
    cargo build --release --locked --bin parts
  )
fi

BUILT_BIN="${REPO_ROOT}/target/release/parts"
if [[ ! -x "${BUILT_BIN}" ]]; then
  echo "error: release binary not found at ${BUILT_BIN}" >&2
  exit 1
fi

echo "Installing binary to ${BIN_PATH}..."
install -Dm755 "${BUILT_BIN}" "${BIN_PATH}"

echo "Installing vector icon to ${ICON_PATH}..."
install -Dm644 "${REPO_ROOT}/packaging/parts.svg" "${ICON_PATH}"

echo "Installing desktop entry to ${DESKTOP_PATH}..."
install -dm755 "${APP_DIR}"
ESCAPED_BIN_PATH="${BIN_PATH//\\/\\\\}"
ESCAPED_BIN_PATH="${ESCAPED_BIN_PATH//&/\\&}"
ESCAPED_BIN_PATH="${ESCAPED_BIN_PATH//|/\\|}"
sed \
  -e "s|^Exec=parts %F$|Exec=\"${ESCAPED_BIN_PATH}\" %F|" \
  -e "s|^TryExec=parts$|TryExec=${ESCAPED_BIN_PATH}|" \
  "${REPO_ROOT}/packaging/parts.desktop" > "${DESKTOP_PATH}"
chmod 644 "${DESKTOP_PATH}"

echo "Registering .parts MIME type at ${MIME_PATH}..."
install -dm755 "${MIME_DIR}"
cat > "${MIME_PATH}" <<'EOF'
<?xml version="1.0" encoding="UTF-8"?>
<mime-info xmlns="http://www.freedesktop.org/standards/shared-mime-info">
  <mime-type type="text/x-parts">
    <comment>parts Declarative CAD Document</comment>
    <sub-class-of type="text/plain"/>
    <glob pattern="*.parts"/>
  </mime-type>
</mime-info>
EOF

refresh_desktop_caches

echo ""
echo "Installed parts successfully."
if [[ ":${PATH}:" != *":${BIN_DIR}:"* ]]; then
  echo "Note: add ${BIN_DIR} to your PATH to run \`parts\` directly:"
  echo "  export PATH=\"${BIN_DIR}:\$PATH\""
fi
echo ""
echo "Next step — teach your coding agent the .parts DSL and verification CLI:"
echo "  parts skill --install"
echo ""
echo "Verify installation:"
echo "  parts --version"
