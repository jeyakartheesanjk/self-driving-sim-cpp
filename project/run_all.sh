#!/bin/bash
# MINE. Reproduces every measurement in results/ from step 05 on (01-04 are the script's own setup steps, recorded
# by hand: see results/0*.txt). Needs ./setup.sh first. 15 min 37 s on an M1 Pro, most of it the two 200-seed
# evaluations, which run in parallel chunks.
#
# Every log goes through clean(): absolute paths of this machine become "~", so results/ can be shared.
set -euo pipefail
cd "$(dirname "$0")"
P="$PWD"
R="$(cd ../results && pwd)"
CM="$P/toolchain/.venv/bin/cmake"
OCV_DIR="$P/third_party/opencv-install/lib/cmake/opencv4"
clean() { sed -e "s#$HOME/Downloads/Code with JK/#~/…/#g" -e "s#$HOME#~#g" -e "s#^(eval):[0-9]*: #zsh: #"; }
H=tools/harness/bin
SCEN="default clear reset ahead blocked blindspot stopped wall overtaker twin"
CHUNKS="0:39 40:79 80:119 120:159 160:199"

echo "== 05 harness build"
tools/harness/build.sh 2>&1 | clean > "$R/05_harness_build.txt"

echo "== 06 / 11 scenarios (script V1, my V2)"
for v in v1:harness_script v2:harness_v2; do
  tag=${v%%:*}; bin=${v#*:}; n=$([ "$tag" = v1 ] && echo 06 || echo 11)
  out="$R/${n}_${tag}_scenarios"; mkdir -p "$out"
  : > "$out/summary.txt"
  for s in $SCEN; do
    mkdir -p "$out/$s"
    "$H/$bin" run "$s" 900 "$out/$s" | clean >> "$out/summary.txt"
  done
done

echo "== 07 / 12 evaluation: 200 seeds x 1800 frames, V1 and V2 in parallel chunks"
pids=()
for v in v1:harness_script v2:harness_v2; do
  tag=${v%%:*}; bin=${v#*:}
  for c in $CHUNKS; do
    "$H/$bin" eval "${c%%:*}" "${c#*:}" 1800 > "$R/_eval_${tag}_${c%%:*}.jsonl" &
    pids+=($!)
  done
done
for p in "${pids[@]}"; do wait "$p"; done
for tag in v1 v2; do
  n=$([ "$tag" = v1 ] && echo 07 || echo 12)
  : > "$R/${n}_${tag}_eval_200.jsonl"
  for c in $CHUNKS; do
    cat "$R/_eval_${tag}_${c%%:*}.jsonl" >> "$R/${n}_${tag}_eval_200.jsonl"
    rm "$R/_eval_${tag}_${c%%:*}.jsonl"
  done
done

echo "== 08 / 10 / 13 perception stress test (900 frames per perturbation)"
"$H/harness_script" stress 900 "$R/08_v1_stress.json" | clean > "$R/08_v1_stress.txt"
"$H/harness_v2_attempt1" stress 900 "$R/10_v2_attempt1_stress.json" | clean > "$R/10_v2_attempt1_stress.txt"
"$H/harness_v2" stress 900 "$R/13_v2_stress.json" | clean > "$R/13_v2_stress.txt"

echo "== 09 build type: the script's flags (no -O) vs -O2, same code, default scenario"
{
  W="$(mktemp -d)"; for b in harness_script_O0 harness_script; do "$H/$b" run default 120 "$W" >/dev/null; done   # warm-up
  echo '$ harness_script_O0 run default 900   # the script build: CMAKE_BUILD_TYPE empty, so no -O flag'
  "$H/harness_script_O0" run default 900 "$R/09_timing_O0" | clean
  echo '$ harness_script run default 900      # the same code with -O2'
  "$H/harness_script" run default 900 "$R/09_timing_O2" | clean
} > "$R/09_build_type_timing.txt"
rm -rf "$W"

echo "== 14 V2 app: CMake build with no build type, then a headless recording"
{
  cd v2
  echo '$ cmake -S . -B build -DOpenCV_DIR=<opencv-install>/lib/cmake/opencv4'
  "$CM" -S . -B build -DOpenCV_DIR="$OCV_DIR" 2>&1 | tail -3
  echo '$ cmake --build build'
  "$CM" --build build 2>&1 | grep -E "warning|error|Built target" || true
  echo '$ grep CMAKE_BUILD_TYPE build/CMakeCache.txt'
  grep "^CMAKE_BUILD_TYPE" build/CMakeCache.txt
  echo '$ grep CXX_FLAGS build/CMakeFiles/jk_drivesim_v2.dir/flags.make'
  grep "^CXX_FLAGS" build/CMakeFiles/jk_drivesim_v2.dir/flags.make
  mkdir -p output
  echo '$ ./build/jk_drivesim_v2 --no-window --frames 600 --record output/demo_seed7.mp4'
  ./build/jk_drivesim_v2 --no-window --frames 600 --record output/demo_seed7.mp4
  echo '$ ffprobe output/demo_seed7.mp4'
  ffprobe -v error -show_entries stream=codec_name,width,height,nb_frames,r_frame_rate -of default=nw=1 output/demo_seed7.mp4
  ls -l output/demo_seed7.mp4 | awk '{print "size", $5, "bytes"}'
  echo '$ ./build/jk_drivesim_v2 --bogus'
  ./build/jk_drivesim_v2 --bogus || echo "exit $?"
  cd ..
} 2>&1 | clean > "$R/14_v2_app.txt"

echo "== 15 summary"
python3 tools/summarize.py "$R" > "$R/15_summary.txt"
if grep -rl "$HOME" "$R" >/dev/null 2>&1; then echo "WARNING: home path found in results/"; grep -rl "$HOME" "$R"; exit 1; fi
echo "done: results/ is clean of home paths"
