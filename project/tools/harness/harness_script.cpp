// MINE. Headless harness for the SCRIPT's simulator.
//
// The script's src/main.cpp is included unchanged; only its main() is renamed (a preprocessor define), so every
// function used here is the script's own. step() repeats the body of the script's while loop in the same order,
// minus imshow/waitKey. Ground truth (obstacle boxes, collisions) is computed from the simulation state with the
// same formulas the script's drawObstacles/drawEgoCar use.
#define main jk_script_main
#include "../../jk-drivesim/src/main.cpp"
#undef main

#include "harness_common.hpp"

struct ScriptSim {
    SimulationState state;
    int currentLane = 1;
    Mat frame, laneMask, objectMask;
    FrameInfo last;

    void reset(int seed) {
        srand(seed < 0 ? 7 : seed);           // the script's main: srand(7)
        state = SimulationState{};
        initializeTraffic(state);
        currentLane = 1;
    }
    void place(const vector<Obstacle>& obs) { state.obstacles = obs; }
    void pressReset() {                        // the script's 'r' key handler, verbatim in effect
        state = SimulationState{};
        initializeTraffic(state);
        currentLane = 1;
    }
    vector<int> centersAtEgo() const {
        return {laneCenterX(0, HEIGHT - 75), laneCenterX(1, HEIGHT - 75), laneCenterX(2, HEIGHT - 75)};
    }

    // the same box drawObstacles draws (computed for every obstacle, drawn or not)
    static TruthBox truthBox(const Obstacle& o) {
        int y = static_cast<int>(o.y);
        float scale = 0.45f + 0.75f * (static_cast<float>(y) / HEIGHT);
        int w = static_cast<int>(42 * scale), h = static_cast<int>(65 * scale);
        int x = laneCenterX(o.lane, y);
        bool drawn = !(y < 60 || y > HEIGHT - 20);
        return {Rect(x - w / 2, y - h / 2, w, h), o.lane, drawn};
    }

    void step() {
        auto t0 = std::chrono::steady_clock::now();
        FrameInfo f;
        // ---- the script's loop body, same order ----
        drawRoad(frame);
        drawObstacles(frame, state.obstacles);
        drawEgoCar(frame, state.egoX);
        for (const auto& o : state.obstacles) f.truth.push_back(truthBox(o));        // truth: as rendered
        f.ego = Rect(static_cast<int>(state.egoX) - 28, HEIGHT - 75 - 45, 56, 90);    // drawEgoCar's body
        f.egoX = state.egoX;
        auto tp = std::chrono::steady_clock::now();
        LaneInfo lanes = detectLanes(frame, laneMask);
        vector<DetectedObject> objects = detectObjects(frame, objectMask);
        f.perceptionMs = msSince(tp);
        drawLaneDebug(frame, lanes);
        drawDetectedObjects(frame, objects);
        DrivingDecision decision = makeDecision(currentLane, objects);
        f.beliefLane = currentLane;
        currentLane = decision.targetLane;
        applyControl(state, decision);
        updateTraffic(state);
        drawHud(frame, decision.mode, state.speed, currentLane, objects.size());
        // ---- end of the script's loop body ----
        f.frameMs = msSince(t0);
        f.mode = modeName(decision.mode);
        f.speed = state.speed;
        f.targetLane = decision.targetLane;
        for (const auto& o : objects) {
            f.detected.push_back(o.box);
            f.detectedLane.push_back(estimateLaneFromX(o.center.x));
        }
        f.lineX = lanes.lineXAtBottom;
        f.laneCenters = lanes.laneCenters;
        f.lanesDetected = lanes.detected;
        last = f;
    }
    FrameInfo info() const { return last; }

    // ---- for the perception stress test ----
    Mat renderClean() const {                 // the camera image, as the loop renders it before perception
        Mat m;
        drawRoad(m);
        drawObstacles(m, state.obstacles);
        drawEgoCar(m, state.egoX);
        return m;
    }
    vector<TruthBox> truthNow() const {
        vector<TruthBox> t;
        for (const auto& o : state.obstacles) t.push_back(truthBox(o));
        return t;
    }
    int beliefLaneNow() const { return currentLane; }
    Rect carBox(int lane, int y) const { return truthBox(Obstacle{lane, (float)y, 0}).box; }
    Perception perceive(const Mat& img, int /*stream*/) const {   // the script's detectors have no memory
        Mat lm, om;
        LaneInfo lanes = detectLanes(img, lm);
        Perception p;
        for (const auto& o : detectObjects(img, om)) p.boxes.push_back(o.box);
        p.lineX = lanes.lineXAtBottom;
        p.laneCenters = lanes.laneCenters;
        return p;
    }
    std::pair<std::string, int> decide(const Perception& p) const {
        vector<DetectedObject> objs;
        for (const auto& b : p.boxes) {
            Point c(b.x + b.width / 2, b.y + b.height / 2);
            objs.push_back({b, c, static_cast<float>(HEIGHT - c.y)});   // exactly as detectObjects fills it
        }
        DrivingDecision d = makeDecision(currentLane, objs);
        return {modeName(d.mode), d.targetLane};
    }
    // the road has 4 boundary lines (2 edges, 2 lane dividers): the 3 lanes' boundaries at the bottom row
    bool lanesCorrect(const Perception& p) const {
        if (p.lineX.size() != 4) return false;
        for (int i = 0; i < 4; ++i) {
            float halfRoad = 150.0f + 320.0f * (539.0f - ROAD_TOP_Y) / (HEIGHT - ROAD_TOP_Y);
            float truthX = 480.0f - halfRoad + i * (2.0f * halfRoad / 3.0f);
            if (std::abs(p.lineX[i] - truthX) > 25) return false;
        }
        return true;
    }

};

int main(int argc, char** argv) { return harnessMain<ScriptSim>(argc, argv, "script"); }
