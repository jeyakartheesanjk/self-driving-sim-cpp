// MINE. Headless harness for V2: the same measurements, commands and scenarios as harness_script.cpp.
#include "drivesim_v2.hpp"
#include <map>
using v2::Obstacle;
using cv::Mat;
using cv::Rect;
#include "harness_common.hpp"

struct V2Sim {
    v2::Sim sim;
    Mat frame, laneMask, objectMask;
    FrameInfo last;
    std::map<int, v2::LaneState> streams;     // stress test: one lane memory per perturbation

    void reset(int seed) {
        srand(seed < 0 ? 7 : seed);
        sim.reset();
    }
    void place(const std::vector<Obstacle>& obs) { sim.obstacles = obs; }
    void pressReset() { sim.reset(); }
    std::vector<int> centersAtEgo() const {
        return {(int)v2::laneCenterX(0, v2::EGO_Y), (int)v2::laneCenterX(1, v2::EGO_Y), (int)v2::laneCenterX(2, v2::EGO_Y)};
    }
    static TruthBox truthBox(const Obstacle& o) {
        int y = static_cast<int>(o.y);
        return {v2::carBox(o.lane, o.y), o.lane, !(y < 60 || y > v2::HEIGHT - 20)};
    }

    void step() {
        FrameInfo f;
        for (const auto& o : sim.obstacles) f.truth.push_back(truthBox(o));
        f.ego = v2::egoBox(sim.egoX);
        f.egoX = sim.egoX;
        auto t0 = std::chrono::steady_clock::now();
        sim.step();
        f.frameMs = msSince(t0);
        f.perceptionMs = sim.perceptionMs;
        frame = sim.frame;
        laneMask = sim.laneMask;
        objectMask = sim.objectMask;
        f.mode = v2::modeName(sim.plan.mode);
        f.speed = sim.speed;
        f.beliefLane = sim.egoLane;
        f.targetLane = sim.plan.targetLane;
        for (const auto& d : sim.detections) {
            f.detected.push_back(d.box);
            f.detectedLane.push_back(d.lane);
        }
        for (const auto& l : sim.lanes.raw) f.lineX.push_back((int)l.xb);
        if (sim.lanes.source != "model")
            for (int l = 0; l < 3; ++l)
                f.laneCenters.push_back((int)((sim.lanes.boundaryAt(l, 539) + sim.lanes.boundaryAt(l + 1, 539)) / 2));
        f.lanesDetected = sim.lanes.valid;
        last = f;
    }
    FrameInfo info() const { return last; }

    Mat renderClean() const {
        Mat m;
        sim.render(m);
        return m;
    }
    std::vector<TruthBox> truthNow() const {
        std::vector<TruthBox> t;
        for (const auto& o : sim.obstacles) t.push_back(truthBox(o));
        return t;
    }
    int beliefLaneNow() const { return sim.egoLane; }
    Rect carBox(int lane, int y) const { return v2::carBox(lane, (float)y); }
    v2::LaneState lastLanes;
    std::vector<v2::Detection> lastDet;
    Perception perceive(const Mat& img, int stream) {
        v2::LaneState& ls = stream < 0 ? lastLanes : streams[stream];
        if (stream < 0) ls = sim.lanes;
        Mat lm, om;
        cv::Scalar road = v2::roadColor(img);
        v2::detectLanes(img, road, sim.egoX, ls, lm);
        lastDet = v2::detectObstacles(img, road, ls, lm, sim.egoX, om);
        lastLanes = ls;
        Perception p;
        for (const auto& d : lastDet) p.boxes.push_back(d.box);
        for (const auto& l : ls.raw) p.lineX.push_back((int)l.xb);
        if (ls.source != "model")
            for (int l = 0; l < 3; ++l) p.laneCenters.push_back((int)((ls.boundaryAt(l, 539) + ls.boundaryAt(l + 1, 539)) / 2));
        return p;
    }
    std::pair<std::string, int> decide(const Perception&) const {     // uses the detections of the last perceive()
        v2::Agent a = sim.agent;
        v2::Plan p = a.decide(lastDet, v2::sideSensor(sim.obstacles, sim.speed), v2::laneAt(lastLanes, sim.egoX, v2::EGO_Y),
                              sim.speed);
        return {v2::modeName(p.mode), p.targetLane};
    }
    bool lanesCorrect(const Perception& p) const {
        if (p.lineX.size() != 4) return false;
        for (int i = 0; i < 4; ++i)
            if (std::abs(p.lineX[i] - v2::boundaryX(i, 539)) > 25) return false;
        return true;
    }
};

int main(int argc, char** argv) { return harnessMain<V2Sim>(argc, argv, "v2"); }
