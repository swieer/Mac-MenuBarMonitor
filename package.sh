#!/bin/bash
# Package MenuBarMonitor into a distributable .app / .zip / .dmg (Apple Silicon arm64 only).
set -euo pipefail
cd "$(dirname "$0")"

NAME="MenuBarMonitor"
VERSION="1.0.1"
ARCH="arm64"
MIN_MACOS="14.0"
OUT="dist"
APP="${OUT}/${NAME}.app"

rm -rf "${OUT}"
mkdir -p "${APP}/Contents/MacOS" "${APP}/Contents/Resources"
mkdir -p .module-cache

echo "==> Compiling (${ARCH}, macOS ${MIN_MACOS}+)..."
swiftc -target "${ARCH}-apple-macos${MIN_MACOS}" -module-cache-path ./.module-cache -O \
  -o "${APP}/Contents/MacOS/${NAME}" Sources/main.swift -framework Cocoa

echo "==> Assembling bundle..."
cp Resources/AppIcon.icns "${APP}/Contents/Resources/"
cat > "${APP}/Contents/Info.plist" <<EOF
<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0">
<dict>
  <key>CFBundleName</key><string>${NAME}</string>
  <key>CFBundleDisplayName</key><string>${NAME}</string>
  <key>CFBundleIdentifier</key><string>local.menubarmonitor</string>
  <key>CFBundleExecutable</key><string>${NAME}</string>
  <key>CFBundleIconFile</key><string>AppIcon</string>
  <key>CFBundlePackageType</key><string>APPL</string>
  <key>CFBundleShortVersionString</key><string>${VERSION}</string>
  <key>CFBundleVersion</key><string>${VERSION}</string>
  <key>LSMinimumSystemVersion</key><string>${MIN_MACOS}</string>
  <key>LSUIElement</key><true/>
  <key>NSHighResolutionCapable</key><true/>
  <key>NSHumanReadableCopyright</key><string>MenuBarMonitor</string>
</dict>
</plist>
EOF

echo "==> Code signing (ad-hoc)..."
codesign --force --deep --sign - "${APP}" >/dev/null 2>&1 || codesign --force --sign - "${APP}"
codesign --verify --verbose=1 "${APP}" 2>&1 | tail -1 || true

echo "==> Zipping..."
ditto -c -k --keepParent "${APP}" "${OUT}/${NAME}-${VERSION}-arm64.zip"

echo "==> Building DMG..."
STAGING="${OUT}/dmg_staging"
rm -rf "${STAGING}"; mkdir -p "${STAGING}"
cp -R "${APP}" "${STAGING}/"
ln -s /Applications "${STAGING}/Applications"
hdiutil create -volname "${NAME}" -srcfolder "${STAGING}" -ov -format UDZO \
  "${OUT}/${NAME}-${VERSION}-arm64.dmg" >/dev/null
rm -rf "${STAGING}"

echo ""
echo "Done. Artifacts in ${PWD}/${OUT}:"
ls -lh "${OUT}" | awk 'NR>1 {printf "  %-40s %s\n", $NF, $5}'
