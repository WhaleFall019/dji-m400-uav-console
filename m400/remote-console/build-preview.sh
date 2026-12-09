#!/bin/bash
set -euo pipefail
project="$(cd -- "$(dirname -- "$0")" && pwd)"
android_jar="${UAV_ANDROID_JAR:?Set UAV_ANDROID_JAR to the Android API 30 android.jar}"
tools="${UAV_ANDROID_BUILD_TOOLS:?Set UAV_ANDROID_BUILD_TOOLS to the Android build tools directory}"
export JAVA_HOME="${UAV_JAVA_HOME:-$(/usr/libexec/java_home -v 17)}"
key_dir="${XDG_CONFIG_HOME:-$HOME/Library/Application Support}/manifold-uav-console"
key="$key_dir/preview-signing.p12"
work="$(mktemp -d)"
trap 'rm -rf -- "$work"' EXIT
mkdir -p "$project/build" "$work/classes" "$work/dex" "$work/assets"
install -d -m 700 "$key_dir"
if [[ ! -f "$key" ]]; then
  (umask 077; "$JAVA_HOME/bin/keytool" -genkeypair -keystore "$key" \
    -storetype PKCS12 -storepass android -alias uavpreview -keyalg RSA -keysize 2048 \
    -validity 3650 -dname 'CN=UAV Console Preview' >/dev/null)
fi

cp "$project/../app/console/m4e.html" "$work/assets/console.html"
"$JAVA_HOME/bin/javac" --release 8 -classpath "$android_jar" -encoding UTF-8 \
  -d "$work/classes" "$project/src/dev/manifold/uavconsole/"*.java
"$JAVA_HOME/bin/jar" --create --file "$work/classes.jar" -C "$work/classes" .
"$tools/d8" --lib "$android_jar" --min-api 28 --output "$work/dex" "$work/classes.jar"
"$tools/aapt2" compile --dir "$project/res" -o "$work/res.zip"
"$tools/aapt2" link -o "$work/unsigned.apk" -I "$android_jar" -A "$work/assets" \
  --manifest "$project/AndroidManifest.xml" "$work/res.zip"
zip -q -j "$work/unsigned.apk" "$work/dex/classes.dex"
"$tools/zipalign" -f 4 "$work/unsigned.apk" "$work/aligned.apk"
"$tools/apksigner" sign --ks "$key" --ks-key-alias uavpreview \
  --ks-pass pass:android --out "$project/build/uav-console-preview.apk" "$work/aligned.apk"
"$tools/apksigner" verify "$project/build/uav-console-preview.apk"
printf '%s\n' "$project/build/uav-console-preview.apk"
