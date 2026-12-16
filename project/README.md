# JK DriveSim: the script's simulator, V2, and the tests behind the video

| path | what |
|---|---|
| `jk-drivesim/` | **SCRIPT.** `CMakeLists.txt` and `src/main.cpp`, assembled verbatim from `../Script.txt` by `tools/assemble_script.py` (19 sections, 661 script lines, each range checked by its first and last line) |
| `v2/` | **V2 (mine).** `src/drivesim_v2.hpp` + `src/main.cpp`, 550 non-empty lines. Changes, each answering a measured problem: one road geometry (3 painted lanes = 3 logical lanes); a lane detector the agent uses (clusters by position and angle, holds up to 30 frames, falls back to the road model); obstacles = "not road, not paint" on the road; perspective lane assignment; FOLLOW mode; a **simulated** side/rear sensor that reads the simulation state; a lane-change cooldown and abort; `--record`, `--no-window`, `--frames`; CMake defaulting to Release |
| `tools/harness/` | **MINE.** A headless harness. `harness_script.cpp` includes the script's `main.cpp` unchanged (`#define main jk_script_main`), and `harness_v2.cpp` includes V2. Truth comes from the simulation state. `build.sh` builds four binaries: the script with `-O2`, the script with no `-O` (as its own build gets), V2, and V2's first attempt (`-DV2_ATTEMPT1`) |
| `tools/summarize.py` | aggregates results 06–14 into `15_summary.json` / `.txt` |
| `setup.sh` | one-time setup: CMake 4.5.1 into `toolchain/.venv`, OpenCV 4.14.0 source built into `third_party/opencv-install` |
| `run_all.sh` | re-runs steps 05–15 into `../results`, then checks that no home path is left |

## Harness commands

```bash
H=tools/harness/bin
$H/harness_script run blindspot 900 /tmp/out --save 1      # one scenario: frames.csv, events.csv, totals.json, JPEGs
$H/harness_v2 eval 0 199 1800                               # seeds 0..199, one JSON line per seed
$H/harness_v2 stress 900 out.json [SNAPDIR FRAME]           # 11 camera perturbations, perception only
```

The scenarios are default, clear, reset, ahead, blocked, blindspot, stopped, wall, overtaker and twin. The stress
changes are clean, dusk, bright sun, sensor noise σ 12, heavy noise σ 30, motion blur, a shadow band, haze,
JPEG q25, a pink flower bed on the grass, and a red car in the ego lane.

## Run the apps

```bash
OCV=$PWD/third_party/opencv-install/lib/cmake/opencv4
cd jk-drivesim && ../toolchain/.venv/bin/cmake -S . -B build -DOpenCV_DIR=$OCV && ../toolchain/.venv/bin/cmake --build build
./build/jk_drivesim                                        # the script's window
cd ../v2 && ../toolchain/.venv/bin/cmake -S . -B build -DOpenCV_DIR=$OCV && ../toolchain/.venv/bin/cmake --build build
./build/jk_drivesim_v2 --no-window --frames 600 --record output/demo_seed7.mp4
```

## Notes

- **Simulation only.** Neither version may ever be connected to a real vehicle or any physical control system.
  V2's side sensor is not perception: it reads the simulation, the way blind-spot radar would report a car.
- **Perception timings.** Steps 07/12 run 10 processes at once, so their per-frame times (5.5 / 7.6 ms) are
  inflated. Use the sequential scenario runs (2.85 / 4.53 ms) or step 09.
- **Two scratch experiments were tried and not kept:**
  - a looser lane-change rule with a narrower side zone (mean speed 1.967 → 2.002 on 20 seeds);
  - a 3×3 closing kernel (on 10 seeds: false positives 18 → 0, misses 1,336 → 1,857).
- `JKDS_LOG_MISSES=1` makes the harness print every non-merged miss to stderr. It is for diagnostics only and is
  not used in results/.
