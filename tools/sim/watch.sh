#!/bin/bash
# Runs the robot simulator on macOS or Linux and restarts it after you save a change.
# The Windows version is watch.ps1; both do the same thing.
#
#   ./tools/sim/watch.sh --gui               simulator with the WPILib sim window
#   ./tools/sim/watch.sh --gui --bench PIVOT  bench one mechanism (ELEVATOR, PIVOT, ROLLER)
#   ./tools/sim/watch.sh --driver-station    let the real Driver Station connect
#   ./tools/sim/watch.sh --no-watch          build and run once
#
# Keys while running: r = rebuild and restart now, q = quit.
set -u
root="$(cd "$(dirname "$0")/../.." && pwd)"
sim_dir="$root/build/sim"
jni_dir="$root/build/jni/release"
gui=0; ds=0; watch=1; bench=""; sim_pid=""

while [ $# -gt 0 ]; do
  case "$1" in
    --gui) gui=1 ;;
    --driver-station) ds=1 ;;
    --no-watch) watch=0 ;;
    --bench)
      shift; bench="${1:-}"
      case "$bench" in ELEVATOR|PIVOT|ROLLER) ;; *) echo "--bench needs ELEVATOR, PIVOT, or ROLLER"; exit 2 ;; esac ;;
    -h|--help) sed -n '2,11p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
    *) echo "Unknown option: $1 (try --help)"; exit 2 ;;
  esac
  shift
done

say() { printf '[sim %s] %s\n' "$(date +%H:%M:%S)" "$1"; }

# The build needs Java 25. Use JAVA_HOME if it already is, then the WPILib JDK, then an installed one.
is_java25() { [ -x "$1/bin/java" ] && "$1/bin/java" -version 2>&1 | head -1 | grep -q '"25'; }
find_java() {
  local c
  for c in "${JAVA_HOME:-}" "$HOME"/wpilib/2027*/jdk/25 "$HOME"/.wpilib/2027*/jdk "${XDG_DATA_HOME:-$HOME/.local/share}"/wpilib/2027*/jdk \
      "$(/usr/libexec/java_home -v 25 2>/dev/null)"; do
    if [ -n "$c" ] && is_java25 "$c"; then export JAVA_HOME="$c"; return 0; fi
  done
  say "Java 25 not found. Install WPILib 2027 or set JAVA_HOME to a Java 25 JDK."; exit 1
}

build() {
  say "Building..."
  "$root/gradlew" -p "$root" prepareSim -q --console=plain </dev/null
}

extension() {
  local f
  for f in "$jni_dir/lib$1.dylib" "$jni_dir/lib$1.so"; do [ -f "$f" ] && { echo "$f"; return 0; }; done
  say "Simulation extension $1 not found in $jni_dir" >&2; return 1
}

start_sim() {
  local ext="" args=() f
  if [ $gui = 1 ]; then
    f="$(extension halsim_gui)" || return 1; ext="$f"
    # macOS only lets a program's first thread open a window.
    [ "$(uname)" = Darwin ] && args+=(-XstartOnFirstThread)
  fi
  if [ $ds = 1 ]; then f="$(extension halsim_ds_socket)" || return 1; ext="${ext:+$ext:}$f"; fi
  args+=("-Djava.library.path=$jni_dir"
    --add-opens java.base/jdk.internal.vm=ALL-UNNAMED --add-opens java.base/java.lang=ALL-UNNAMED
    --enable-native-access=ALL-UNNAMED -Dfile.encoding=UTF-8 "$(cat "$sim_dir/main-class.txt")")
  cd "$root" || return 1
  CLASSPATH="$(cat "$sim_dir/classpath.txt")" HALSIM_EXTENSIONS="$ext" FRC_BENCH="$bench" \
    DYLD_LIBRARY_PATH="$jni_dir" LD_LIBRARY_PATH="$jni_dir" \
    "$(cat "$sim_dir/java-home.txt")/bin/java" "${args[@]}" </dev/null &
  sim_pid=$!
  say "Simulator started (pid $sim_pid)"
}

stop_sim() {
  [ -n "$sim_pid" ] || return 0
  # Stopping the sim window politely makes Java abort while the window is still drawing, and macOS
  # then shows "java quit unexpectedly". End it directly instead; logs are written as the sim runs.
  if [ $gui = 1 ]; then kill -9 "$sim_pid" 2>/dev/null; else kill "$sim_pid" 2>/dev/null; fi
  for _ in 1 2 3 4 5 6 7 8 9 10; do kill -0 "$sim_pid" 2>/dev/null || break; sleep 0.3; done
  kill -9 "$sim_pid" 2>/dev/null
  wait "$sim_pid" 2>/dev/null
  sim_pid=""
}

stamp() {
  local how=(-lnT); [ "$(uname)" = Darwin ] || how=(-ln --time-style=full-iso)
  find "$root/src/main" "$root/vendordeps" "$root/build.gradle" -type f -exec ls "${how[@]}" {} + | cksum
}

if (exec 3<>/dev/tcp/127.0.0.1/5810) 2>/dev/null; then
  say "Port 5810 is in use: another simulator or robot program is already running. Stop it first."; exit 1
fi
find_java
trap 'stop_sim; say "Stopped."' EXIT
trap 'exit 130' INT TERM

last="$(stamp)"
if build; then start_sim || exit 1
else say "Build failed. Fix the error and save to try again."; [ $watch = 1 ] || exit 1; fi
if [ $watch = 0 ]; then wait "$sim_pid"; code=$?; sim_pid=""; exit $code; fi

say "Watching src/main, build.gradle and vendordeps. Keys: r = restart, q = quit."
while true; do
  key=""
  if [ -t 0 ]; then read -r -s -n 1 -t 1 key; else sleep 1; fi
  [ "$key" = q ] && exit 0
  now="$(stamp)"; changed=0
  while [ "$now" != "$last" ]; do changed=1; last="$now"; sleep 0.3; now="$(stamp)"; done
  if [ $changed = 1 ] || [ "$key" = r ]; then
    if build; then stop_sim; start_sim
    else say "Build failed; the simulator keeps running the previous build."; fi
  fi
  if [ -n "$sim_pid" ] && ! kill -0 "$sim_pid" 2>/dev/null; then
    wait "$sim_pid"; say "Simulator exited with code $?. Save a change or press r to start it again."; sim_pid=""
  fi
done
