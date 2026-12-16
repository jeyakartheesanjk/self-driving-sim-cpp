"""MINE. Assembles the script's JK DriveSim project, verbatim, from Script.txt.

The script shows src/main.cpp in sections. This copies every section in the script's order, by line range, and checks
the first and last line of each range so a shifted range fails loudly instead of copying the wrong text. Nothing is
edited: no reformatting, no fixes.

usage: python assemble_script.py ../../Script.txt OUT_DIR    (writes OUT_DIR/CMakeLists.txt and OUT_DIR/src/main.cpp)
"""
import sys
from pathlib import Path

script = Path(sys.argv[1]).read_text().splitlines()
out = Path(sys.argv[2])

CMAKE = (183, 195, "cmake_minimum_required(VERSION 3.16)", "target_include_directories(jk_drivesim PRIVATE ${OpenCV_INCLUDE_DIRS})")
SECTIONS = [  # (first line, last line, expected first line, expected last line, what)
    (224, 251, "#include <opencv2/opencv.hpp>", "};", "section 1: includes, constants, state"),
    (261, 310, "void drawRoad(Mat& frame) {", "}", "section 2: road renderer"),
    (326, 352, "void drawEgoCar(Mat& frame, float egoX) {", "}", "ego vehicle"),
    (370, 426, "int laneCenterX(int lane, int y) {", "}", "obstacle rendering"),
    (434, 440, "void initializeTraffic(SimulationState& state) {", "}", "initial traffic"),
    (446, 457, "void updateTraffic(SimulationState& state) {", "}", "traffic update"),
    (486, 490, "struct LaneInfo {", "};", "lane info"),
    (496, 609, "LaneInfo detectLanes(const Mat& frame, Mat& debugMask) {", "}", "lane detector"),
    (621, 641, "void drawLaneDebug(Mat& frame, const LaneInfo& lanes) {", "}", "draw detected lanes"),
    (663, 667, "struct DetectedObject {", "};", "detected object"),
    (673, 742, "vector<DetectedObject> detectObjects(", "}", "object detector"),
    (748, 770, "void drawDetectedObjects(", "}", "draw boxes"),
    (802, 815, "enum class DriveMode {", "}", "drive mode"),
    (823, 827, "int estimateLaneFromX(int x) {", "}", "lane estimation"),
    (833, 852, "bool laneOccupied(", "}", "occupancy check"),
    (858, 900, "struct DrivingDecision {", "}", "decision agent"),
    (926, 963, "void applyControl(", "}", "controller"),
    (994, 1048, "void drawHud(", "}", "HUD"),
    (1054, 1120, "int main() {", "}", "main"),
]


def take(a, b, first, last, what):
    block = script[a - 1:b]
    assert block[0] == first, f"{what}: line {a} is {block[0]!r}, expected {first!r}"
    assert block[-1] == last, f"{what}: line {b} is {block[-1]!r}, expected {last!r}"
    return block


(out / "src").mkdir(parents=True, exist_ok=True)
(out / "CMakeLists.txt").write_text("\n".join(take(*CMAKE, "CMakeLists.txt")) + "\n")
parts = ["\n".join(take(*s)) for s in SECTIONS]
(out / "src" / "main.cpp").write_text("\n\n".join(parts) + "\n")
n = sum(b - a + 1 for a, b, *_ in SECTIONS)
print(f"CMakeLists.txt: script lines {CMAKE[0]}-{CMAKE[1]}")
print(f"src/main.cpp: {len(SECTIONS)} sections, {n} script lines, verbatim")
for a, b, _, _, what in SECTIONS:
    print(f"  {a:4d}-{b:4d}  {what}")
