#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"

PKG=com.corona.shapecam
SERIAL=""; REINSTALL=0; VERSION=""; PASS=()
while [ $# -gt 0 ]; do
  case "$1" in
    -s) SERIAL="$2"; PASS+=(-s "$2"); shift 2 ;;
    --reinstall) REINSTALL=1; PASS+=(--reinstall); shift ;;
    --version) VERSION="$2"; shift 2 ;;
    -h|--help) sed -n '2,16p' "$0"; exit 0 ;;
    *) echo "unknown option $1"; exit 2 ;;
  esac
done

if [ -n "$VERSION" ]; then
  git fetch -q origin "refs/tags/$VERSION:refs/tags/$VERSION" 2>/dev/null || true
  git rev-parse -q --verify "refs/tags/$VERSION^{commit}" >/dev/null || { echo "No tag $VERSION (git tag -l 'shape-cam-*')"; exit 1; }
  TMP="$(mktemp -d /tmp/shapecam-XXXXXX)"
  trap 'rm -rf "$TMP"' EXIT
  PREFIX="$(git rev-parse --show-prefix)"
  git -C "$(git rev-parse --show-toplevel)" archive "$VERSION:$PREFIX" | tar -x -C "$TMP"
  [ -f local.properties ] && cp local.properties "$TMP/"
  echo "Building $VERSION ($(git rev-parse --short "$VERSION^{commit}"))"
  bash "$TMP/install.sh" "${PASS[@]}"
  exit $?
fi

JAVA_HOME="${JAVA_HOME:-}"
if [ -z "$JAVA_HOME" ] || ! "$JAVA_HOME/bin/java" -version 2>&1 | grep -q '"17'; then
  JAVA_HOME="$HOME/android-tools/jdk17"
fi
[ -x "$JAVA_HOME/bin/java" ] || { echo "No JDK 17 (set JAVA_HOME, or see README 'Build and install')"; exit 1; }
export JAVA_HOME
SDK="${ANDROID_HOME:-${ANDROID_SDK_ROOT:-$HOME/android-tools/sdk}}"
[ -d "$SDK/platforms" ] || { echo "No Android SDK at $SDK (set ANDROID_HOME, or see README)"; exit 1; }
[ -f local.properties ] || echo "sdk.dir=$SDK" > local.properties
ADB="$(command -v adb || echo "$SDK/platform-tools/adb")"

mapfile -t DEVS < <("$ADB" devices | awk 'NR>1 && $2=="device" {print $1}')
mapfile -t UNAUTH < <("$ADB" devices | awk 'NR>1 && $2=="unauthorized" {print $1}')
if [ ${#UNAUTH[@]} -gt 0 ]; then
  echo "Phone ${UNAUTH[*]} is waiting for you: unlock it and tap Allow on 'Allow USB debugging?'"
fi
if [ -n "$SERIAL" ]; then DEVS=("$SERIAL"); fi
if [ ${#DEVS[@]} -eq 0 ]; then
  echo "No phone ready. Plug it in, unlock it, turn on USB debugging (README 'Install on a new phone') and allow this computer."
  exit 1
fi

echo "Building..."
./gradlew -q assembleRelease
APK=app/build/outputs/apk/release/app-release.apk
echo "Built $APK ($(du -h "$APK" | cut -f1))"

for d in "${DEVS[@]}"; do
  model="$("$ADB" -s "$d" shell getprop ro.product.model | tr -d '\r')"
  sdk="$("$ADB" -s "$d" shell getprop ro.build.version.sdk | tr -d '\r')"
  abi="$("$ADB" -s "$d" shell getprop ro.product.cpu.abilist | tr -d '\r')"
  echo "== $model ($d), Android API $sdk"
  if [ "${sdk:-0}" -lt 29 ]; then echo "   needs Android 10 or newer: skipped"; continue; fi
  case "$abi" in *arm64-v8a*) ;; *) echo "   needs a 64-bit ARM phone (has: $abi): skipped"; continue ;; esac
  [ $REINSTALL -eq 1 ] && "$ADB" -s "$d" uninstall "$PKG" >/dev/null 2>&1 || true
  out="$("$ADB" -s "$d" install -r "$APK" 2>&1 || true)"
  if echo "$out" | grep -q "Success"; then
    "$ADB" -s "$d" shell pm grant "$PKG" android.permission.CAMERA 2>/dev/null || true
    "$ADB" -s "$d" shell pm grant "$PKG" android.permission.POST_NOTIFICATIONS 2>/dev/null || true
    "$ADB" -s "$d" shell am start -n "$PKG/.MainActivity" >/dev/null 2>&1 || true
    echo "   installed and opened"
  elif echo "$out" | grep -qE "UPDATE_INCOMPATIBLE|signatures do not match"; then
    echo "   the installed Shape Cam was built on another computer (different signature)."
    echo "   Run again with --reinstall to replace it (deletes its settings and calibration on this phone)."
  else
    echo "   install failed: $out"
  fi
done
