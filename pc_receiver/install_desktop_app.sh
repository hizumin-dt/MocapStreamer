#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
APP_SCRIPT="${SCRIPT_DIR}/mapper_app.py"
ICON_SRC="${SCRIPT_DIR}/web_ui/icon.svg"
PYTHON_BIN="${PYTHON_BIN:-$(command -v python3)}"

if [[ ! -f "${APP_SCRIPT}" ]]; then
  echo "Error: ${APP_SCRIPT} が見つかりません。" >&2
  exit 1
fi

APPS_DIR="${XDG_DATA_HOME:-${HOME}/.local/share}/applications"
ICONS_DIR="${XDG_DATA_HOME:-${HOME}/.local/share}/icons/hicolor/scalable/apps"
DESKTOP_FILE="${APPS_DIR}/mocapstreamer-mapper.desktop"

mkdir -p "${APPS_DIR}" "${ICONS_DIR}"
cp "${ICON_SRC}" "${ICONS_DIR}/mocapstreamer-mapper.svg"

cat > "${DESKTOP_FILE}" <<EOF
[Desktop Entry]
Type=Application
Name=MocapStreamer Mapper
GenericName=Motion Key & Mouse Mapper
Comment=iPhone顔/緑LED + XIAO BLEグローブ統合 キーマウ操作アプリ
Exec=${PYTHON_BIN} ${APP_SCRIPT}
Path=${SCRIPT_DIR}
Icon=mocapstreamer-mapper
Terminal=false
Categories=Game;Utility;
StartupNotify=false
EOF

chmod +x "${DESKTOP_FILE}"

if command -v update-desktop-database >/dev/null 2>&1; then
  update-desktop-database "${APPS_DIR}" || true
fi
if command -v kbuildsycoca6 >/dev/null 2>&1; then
  kbuildsycoca6 --noincremental >/dev/null 2>&1 || true
fi

# Optional desktop shortcut when --desktop is passed
if [[ "${1:-}" == "--desktop" ]]; then
  DESKTOP_DIR="$(xdg-user-dir DESKTOP 2>/dev/null || echo "${HOME}/Desktop")"
  if [[ -d "${DESKTOP_DIR}" ]]; then
    cp "${DESKTOP_FILE}" "${DESKTOP_DIR}/mocapstreamer-mapper.desktop"
    chmod +x "${DESKTOP_DIR}/mocapstreamer-mapper.desktop"
    echo "デスクトップショートカットを作成しました: ${DESKTOP_DIR}/mocapstreamer-mapper.desktop"
  fi
fi

echo "インストール完了！"
echo "  メニュー登録: ${DESKTOP_FILE}"
echo "  KDE のアプリメニューから「MocapStreamer Mapper」をクリックして起動できます。"
