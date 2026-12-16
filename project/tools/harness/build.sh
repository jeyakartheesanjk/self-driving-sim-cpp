#!/bin/bash
# MINE. Builds the headless harnesses against the package's local OpenCV.
#   harness_script     the script's code, -O2
#   harness_script_O0  the script's code with the script's own build flags (no -O: CMAKE_BUILD_TYPE is empty)
#   harness_v2         my V2 (if v2/ exists), -O2
#   harness_v2_attempt1  my V2 before its fix round
set -e
cd "$(dirname "$0")"
OCV="$(cd ../../third_party/opencv-install && pwd)"
LIBS=("-L$OCV/lib" "-Wl,-rpath,$OCV/lib" -lopencv_core -lopencv_imgproc -lopencv_imgcodecs -lopencv_highgui -lopencv_videoio)
INC=(-isystem "$OCV/include/opencv4")
mkdir -p bin
clang++ -std=gnu++17 -O2 "${INC[@]}" harness_script.cpp "${LIBS[@]}" -o bin/harness_script
clang++ -std=gnu++17 "${INC[@]}" harness_script.cpp "${LIBS[@]}" -o bin/harness_script_O0
if [ -f ../../v2/src/drivesim_v2.hpp ]; then
  clang++ -std=gnu++17 -O2 -Wall -Wextra "${INC[@]}" -I../../v2/src harness_v2.cpp "${LIBS[@]}" -o bin/harness_v2
  # V2 before the stress-test fix round (lane-mask median, per-row road colour), kept so its numbers reproduce
  clang++ -DV2_ATTEMPT1 -std=gnu++17 -O2 -Wall -Wextra "${INC[@]}" -I../../v2/src harness_v2.cpp "${LIBS[@]}" -o bin/harness_v2_attempt1
fi
ls bin
