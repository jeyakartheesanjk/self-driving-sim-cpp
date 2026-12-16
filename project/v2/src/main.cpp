// JK DriveSim V2 (MINE): the window app. All logic is in drivesim_v2.hpp, shared with the test harness.
//
//   ./build/jk_drivesim_v2 [--seed N] [--scenario default|clear|ahead|blocked|blindspot] [--frames N]
//                          [--record out.mp4] [--no-window]
//
// Keys (window): Q / Esc quit · R reset · 1 2 3 put a car ahead in that lane (the script's demos 2 and 3 say "we place
// an obstacle", but its program has no way to do it) · B block all three lanes · P pause · D debug masks ·
// V start/stop recording (the script lists a "video recording option" but has no code for it).
#include "drivesim_v2.hpp"
#include <cstdlib>
#include <iostream>

using namespace v2;

static void placeScenario(Sim& sim, const std::string& s) {
    if (s == "clear") sim.obstacles.clear();
    else if (s == "ahead") sim.obstacles = {{1, 120.0f, 2.0f}};
    else if (s == "blocked") sim.obstacles = {{0, 150.0f, 2.0f}, {1, 150.0f, 2.0f}, {2, 150.0f, 2.0f}};
    else if (s == "blindspot") sim.obstacles = {{1, 200.0f, 2.0f}, {0, 540.0f, 4.0f}};
}

int main(int argc, char** argv) {
    int seed = 7;
    long maxFrames = -1;
    std::string scenario = "default", recordPath;
    bool window = true;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        auto next = [&]() { return i + 1 < argc ? std::string(argv[++i]) : std::string(); };
        if (a == "--seed") seed = std::atoi(next().c_str());
        else if (a == "--frames") maxFrames = std::atol(next().c_str());
        else if (a == "--scenario") scenario = next();
        else if (a == "--record") recordPath = next();
        else if (a == "--no-window") window = false;
        else {
            std::cerr << "unknown option " << a << "\n";
            return 2;
        }
    }
    srand(seed);
    Sim sim;
    sim.reset();
    placeScenario(sim, scenario);

    VideoWriter writer;
    auto startRecording = [&](const std::string& path) {
        writer.open(path, VideoWriter::fourcc('a', 'v', 'c', '1'), 30.0, Size(WIDTH, HEIGHT));
        if (!writer.isOpened()) writer.open(path, VideoWriter::fourcc('m', 'p', '4', 'v'), 30.0, Size(WIDTH, HEIGHT));
        std::cout << (writer.isOpened() ? "recording to " : "could not open ") << path << std::endl;
    };
    if (!recordPath.empty()) startRecording(recordPath);

    const std::string title = "JK DriveSim V2";
    if (window) namedWindow(title, WINDOW_NORMAL);
    bool paused = false, debug = false;
    int recCount = 0;
    while (maxFrames < 0 || sim.frameNo < maxFrames) {
        if (!paused) sim.step();
        if (writer.isOpened() && !paused) writer.write(sim.frame);
        if (!window) continue;
        imshow(title, sim.frame);
        if (debug) {
            imshow("lane mask", sim.laneMask);
            imshow("object mask", sim.objectMask);
        }
        int key = waitKey(30);
        if (key == 27 || key == 'q') break;
        if (key == 'r') {
            sim.reset();
            placeScenario(sim, scenario);
        }
        if (key >= '1' && key <= '3') sim.obstacles.push_back({key - '1', 150.0f, 2.0f});
        if (key == 'b') placeScenario(sim, "blocked");
        if (key == 'p') paused = !paused;
        if (key == 'd') {
            debug = !debug;
            if (!debug) {
                destroyWindow("lane mask");
                destroyWindow("object mask");
            }
        }
        if (key == 'v') {
            if (writer.isOpened()) {
                writer.release();
                std::cout << "recording stopped" << std::endl;
            } else {
                startRecording("output/drivesim_" + std::to_string(++recCount) + ".mp4");
            }
        }
    }
    if (writer.isOpened()) writer.release();
    std::cout << "frames " << sim.frameNo << ", collisions " << sim.collisions << std::endl;
    if (window) destroyAllWindows();
    return 0;
}
