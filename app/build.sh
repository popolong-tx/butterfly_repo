#!/usr/bin/env bash
# ============================================================
# Butterfly 控制 APP — 手工构建脚本（路径A：零第三方依赖）
# 需要: JDK17, android.jar(platform-34), build-tools 34.0.0
# 依赖获取方式见 BUILD.md（腾讯/阿里云国内镜像）
# ============================================================
set -euo pipefail

APP="D:/hermes_workspace/butterfly_repo/app"
SDK="${ANDROID_SDK_ROOT:-D:/hermes_workspace/android_sdk}"
BT="$SDK/build-tools/android-14"          # build-tools_r34-windows.zip 解压目录
AJ="$SDK/platforms/android-34/android.jar" # platform-34-ext7_r03.zip 解压目录
JH="C:/Program Files/Microsoft/jdk-17.0.21.103-hotspot"
if [ -n "${JAVA_HOME:-}" ] && { [ -f "$JAVA_HOME/bin/javac" ] || [ -f "$JAVA_HOME/bin/javac.exe" ]; }; then
  JH="$JAVA_HOME"
fi
export PATH="$JH/bin:$PATH"
command -v javac >/dev/null 2>&1 || { echo "ERROR: javac not found (JH=$JH)"; exit 1; }

AAPT2="$BT/aapt2.exe"
BUILD="$APP/build"
rm -rf "$BUILD"
mkdir -p "$BUILD/gen" "$BUILD/classes" "$BUILD/dex"

echo "[1/6] aapt2 compile  res -> res.zip"
"$AAPT2" compile --dir "$APP/res" -o "$BUILD/res.zip"

echo "[2/6] aapt2 link  -> base.apk (+ gen/R.java)"
"$AAPT2" link -o "$BUILD/base.apk" -I "$AJ" \
  --manifest "$APP/AndroidManifest.xml" \
  --java "$BUILD/gen" \
  --min-sdk-version 24 --target-sdk-version 34 \
  "$BUILD/res.zip"

echo "[3/6] javac  -> classes/"
find "$APP/src" "$BUILD/gen" -name '*.java' > "$BUILD/sources.txt"
javac -encoding UTF-8 -source 8 -target 8 -bootclasspath "$AJ" \
  -d "$BUILD/classes" @"$BUILD/sources.txt"

echo "[4/6] d8  -> dex/classes.dex"
java -cp "$BT/lib/d8.jar" com.android.tools.r8.D8 \
  --release --min-api 24 --lib "$AJ" --output "$BUILD/dex" \
  $(find "$BUILD/classes" -name '*.class')

echo "[5/6] inject classes.dex into apk"
python "$APP/scripts/add_dex.py" "$BUILD/base.apk" "$BUILD/dex/classes.dex" "$BUILD/withdex.apk"

echo "[6/6] zipalign + apksigner sign"
"$BT/zipalign.exe" -f -p 4 "$BUILD/withdex.apk" "$BUILD/aligned.apk"
java -jar "$BT/lib/apksigner.jar" sign \
  --ks "$APP/keystore/debug.keystore" \
  --ks-pass pass:android --key-pass pass:android \
  --out "$APP/app-debug.apk" "$BUILD/aligned.apk"
java -jar "$BT/lib/apksigner.jar" verify --verbose "$APP/app-debug.apk"

echo "OK -> $APP/app-debug.apk  ($(wc -c < "$APP/app-debug.apk") bytes)"
