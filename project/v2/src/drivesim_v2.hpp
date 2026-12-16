// JK DriveSim V2 (MINE). Same idea as the script, one header shared by the app (main.cpp) and the test harness.
//
// What changed, and which measured problem each change answers (results/ in the package):
//  1. One road geometry. The script paints 4 visual lanes (two staircase-dashed lines + a yellow centre line) but its
//     logic has 3 lanes, so lane 1 traffic and the ego drive on the yellow line. V2 paints the 3 lanes its logic uses.
//  2. Lane detector the agent actually uses. The script's detector found 6 "lines" / 5 lane centres on a 3-lane road
//     (left edge dropped by `x > 10`) and its output was never used. V2 clusters Hough segments by position AND angle,
//     keeps the road edges, smooths over time, holds the last good result, and uses brightness-relative thresholds.
//  3. Obstacles = "on the road, not road, not paint". The script only sees magenta: a red car was invisible and a pink
//     flower bed on the grass became a car. V2 marks pixels inside the detected road that differ from the road colour
//     and are not lane paint.
//  4. Lanes by perspective. Objects are assigned to lanes with the detected boundaries at the object's own y.
//  5. FOLLOW instead of stopping. The script brakes to 0 whenever its lane and a neighbour are occupied. V2 tracks the
//     gap to the car ahead, estimates its speed and matches it; BRAKE is kept for a gap that is too small.
//  6. A simulated side/rear sensor (like blind-spot radar). The camera cannot see beside or behind the car; the script
//     changed lanes into a car keeping pace beside it. V2 reads that zone from the simulation and labels it as such.
//  7. Lane-change cooldown and abort (the script's own troubleshooting note 8), a collision counter, recording.
//  8. Fix round, after my stress test caught V2's first attempt (build with -DV2_ATTEMPT1 to get it back): a 5x5
//     median on the paint mask (sensor noise made 7.3 "lines" per frame) and per-row brightness normalisation before
//     the obstacle difference (a shadow across the road became 4 "obstacles" per frame).
//
// Unchanged on purpose: the traffic model (updateTraffic with rand() % 3 respawns), car sizes and colours, speed
// limits (cruise 4, max 5), the proportional steering gain, the Canny and Hough parameters.
#pragma once
#include <opencv2/opencv.hpp>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace v2 {
using namespace cv;
using std::string;
using std::vector;

constexpr int WIDTH = 960, HEIGHT = 540, ROAD_TOP_Y = 40, EGO_Y = HEIGHT - 75;
constexpr float CRUISE_SPEED = 4.0f, MAX_SPEED = 5.0f;

struct Obstacle {
    int lane;
    float y;
    float speed;
};

// ---------------------------------------------------------------- road geometry (one source of truth)
inline float halfRoad(float y) { return 150.0f + 320.0f * (y - ROAD_TOP_Y) / (HEIGHT - ROAD_TOP_Y); }
inline float boundaryX(int i, float y) { return 480.0f - halfRoad(y) + i * (2.0f * halfRoad(y) / 3.0f); }  // i 0..3
inline float laneCenterX(int lane, float y) { return (boundaryX(lane, y) + boundaryX(lane + 1, y)) / 2.0f; }
inline Rect carBox(int lane, float yf) {           // the script's obstacle size formula
    int y = static_cast<int>(yf);
    float scale = 0.45f + 0.75f * (static_cast<float>(y) / HEIGHT);
    int w = static_cast<int>(42 * scale), h = static_cast<int>(65 * scale);
    int x = static_cast<int>(laneCenterX(lane, static_cast<float>(y)));
    return Rect(x - w / 2, y - h / 2, w, h);
}
inline Rect egoBox(float egoX) { return Rect(static_cast<int>(egoX) - 28, EGO_Y - 45, 56, 90); }

// ---------------------------------------------------------------- rendering
inline void drawRoad(Mat& frame) {
    frame = Mat(HEIGHT, WIDTH, CV_8UC3, Scalar(70, 130, 70));
    vector<Point> road = {Point(330, ROAD_TOP_Y), Point(630, ROAD_TOP_Y), Point(950, HEIGHT), Point(10, HEIGHT)};
    fillConvexPoly(frame, road, Scalar(55, 55, 55));
    for (int i : {0, 3})
        line(frame, Point((int)boundaryX(i, ROAD_TOP_Y), ROAD_TOP_Y), Point((int)boundaryX(i, HEIGHT), HEIGHT),
             Scalar(255, 255, 255), 5);
    for (int i : {1, 2})                                  // dashes ALONG the perspective lane boundary
        for (int y = 60; y < HEIGHT; y += 50) {
            int y2 = std::min(y + 28, HEIGHT - 1);
            line(frame, Point((int)boundaryX(i, (float)y), y), Point((int)boundaryX(i, (float)y2), y2),
                 Scalar(230, 230, 230), 4);
        }
}

inline void drawEgoCar(Mat& frame, float egoX) {       // the script's ego car
    Point c(static_cast<int>(egoX), EGO_Y);
    rectangle(frame, Rect(c.x - 28, c.y - 45, 56, 90), Scalar(220, 80, 20), FILLED);
    rectangle(frame, Rect(c.x - 18, c.y - 30, 36, 28), Scalar(180, 220, 240), FILLED);
    rectangle(frame, Rect(c.x - 18, c.y + 8, 36, 18), Scalar(40, 40, 40), FILLED);
}

inline void drawObstacles(Mat& frame, const vector<Obstacle>& obstacles) {   // the script's look, V2 geometry
    for (const auto& o : obstacles) {
        int y = static_cast<int>(o.y);
        if (y < 60 || y > HEIGHT - 20) continue;
        Rect b = carBox(o.lane, o.y);
        rectangle(frame, b, Scalar(220, 0, 220), FILLED);
        rectangle(frame, Rect(b.x + b.width / 2 - b.width / 3, y - b.height / 4, 2 * b.width / 3, b.height / 3),
                  Scalar(60, 60, 60), FILLED);
    }
}

inline void initializeTraffic(vector<Obstacle>& obs) { obs = {{1, 210.0f, 2.0f}, {0, 80.0f, 1.5f}, {2, -80.0f, 1.8f}}; }

inline void updateTraffic(vector<Obstacle>& obs, float egoSpeed) {   // the script's traffic model, unchanged
    for (auto& o : obs) o.y += egoSpeed - o.speed;
    for (auto& o : obs)
        if (o.y > HEIGHT + 60) {
            o.y = -80.0f;
            o.lane = rand() % 3;
        }
}

// ---------------------------------------------------------------- perception: lanes
struct LaneLine {
    float xb, xm;      // x at y = 539 and at y = 300 (a straight line in the image)
    float weight;
    float xAt(float y) const { return xb + (xm - xb) * (539.0f - y) / (539.0f - 300.0f); }
};

struct LaneState {
    vector<LaneLine> lines;    // the 4 boundaries, left to right, when valid
    bool valid = false;        // 4 boundaries with plausible spacing in this frame
    int heldFrames = 0;        // frames since the last valid detection
    string source = "none";    // "detected", "held", or "model" (road geometry, before any detection)
    vector<LaneLine> raw;      // this frame's clusters (debug)
    float boundaryAt(int i, float y) const { return source == "model" ? boundaryX(i, y) : lines[i].xAt(y); }
};

inline Scalar roadColor(const Mat& frame) {          // median of the road area just ahead of the car
    Mat patch = frame(Rect(300, 330, 360, 60));
    vector<Mat> ch;
    split(patch, ch);
    Scalar s;
    for (int c = 0; c < 3; ++c) {
        Mat flat = ch[c].reshape(1, 1).clone();
        cv::sort(flat, flat, SORT_ASCENDING);
        s[c] = flat.at<uchar>(0, flat.cols / 2);
    }
    return s;
}

// white or yellow paint, with thresholds relative to the road's brightness (the script's are absolute: V >= 150)
inline Mat paintMask(const Mat& frame, const Scalar& road) {
    Mat hsv;
    cvtColor(frame, hsv, COLOR_BGR2HSV);
    double roadV = std::max({road[0], road[1], road[2]});
    Mat white, yellow, mask;
    inRange(hsv, Scalar(0, 0, std::min(250.0, roadV + 60)), Scalar(180, 80, 255), white);
    inRange(hsv, Scalar(15, 80, std::min(250.0, roadV + 40)), Scalar(40, 255, 255), yellow);
    bitwise_or(white, yellow, mask);
    return mask;
}

inline void detectLanes(const Mat& frame, const Scalar& road, float egoX, LaneState& st, Mat& debugMask) {
    Mat mask = paintMask(frame, road);
#ifndef V2_ATTEMPT1
    // V2 fix round (found by the stress test): sensor noise sprinkles single paint pixels over the road, and
    // Hough turns them into extra "lines" (7.3 per frame at noise sigma 12). A 5x5 median removes the speckle.
    medianBlur(mask, mask, 5);
#endif
    Mat roi = Mat::zeros(frame.size(), CV_8UC1);
    vector<Point> poly = {Point(150, 150), Point(810, 150), Point(959, 539), Point(0, 539)};
    fillConvexPoly(roi, poly, Scalar(255));
    rectangle(roi, egoBox(egoX), Scalar(0), FILLED);                   // never read our own car as paint
    bitwise_and(mask, roi, debugMask);
    Mat edges;
    Canny(debugMask, edges, 50, 150);
    vector<Vec4i> segs;
    HoughLinesP(edges, segs, 1, CV_PI / 180.0, 35, 35, 25);

    struct Seg { float xb, xm, len; };
    vector<Seg> ss;
    for (const auto& s : segs) {
        float x1 = (float)s[0], y1 = (float)s[1], x2 = (float)s[2], y2 = (float)s[3];
        float dy = y2 - y1, dx = x2 - x1;
        if (std::abs(dy) < 0.3f * std::abs(dx) || std::abs(dy) < 1.0f) continue;    // nearly horizontal: not a lane line
        float k = dx / dy;
        ss.push_back({x1 + k * (539.0f - y1), x1 + k * (300.0f - y1), std::hypot(dx, dy)});
    }
    std::sort(ss.begin(), ss.end(), [](const Seg& a, const Seg& b) { return a.xb < b.xb; });
    vector<LaneLine> cl;
    for (const auto& s : ss) {          // cluster by position at the bottom AND in the middle (i.e. by angle too)
        bool merged = false;
        for (auto& c : cl)
            if (std::abs(s.xb - c.xb) < 40 && std::abs(s.xm - c.xm) < 25) {
                float w = c.weight + s.len;
                c.xb = (c.xb * c.weight + s.xb * s.len) / w;
                c.xm = (c.xm * c.weight + s.xm * s.len) / w;
                c.weight = w;
                merged = true;
                break;
            }
        if (!merged) cl.push_back({s.xb, s.xm, s.len});
    }
    vector<LaneLine> keep;
    for (const auto& c : cl)
        if (c.weight >= 60 && c.xb > -60 && c.xb < WIDTH + 60) keep.push_back(c);
    std::sort(keep.begin(), keep.end(), [](const LaneLine& a, const LaneLine& b) { return a.xb < b.xb; });
    st.raw = keep;

    bool ok = keep.size() == 4;
    if (ok) {                                   // plausible: increasing, roughly equal spacing, converging upwards
        float g1 = keep[1].xb - keep[0].xb, g2 = keep[2].xb - keep[1].xb, g3 = keep[3].xb - keep[2].xb;
        float mean = (g1 + g2 + g3) / 3;
        for (float g : {g1, g2, g3})
            if (g < 0.6f * mean || g > 1.4f * mean) ok = false;
        if (!(keep[3].xm - keep[0].xm < keep[3].xb - keep[0].xb)) ok = false;
    }
    if (ok) {
        if (st.source == "detected" || st.source == "held")
            for (int i = 0; i < 4; ++i) {       // temporal smoothing
                st.lines[i].xb = 0.5f * st.lines[i].xb + 0.5f * keep[i].xb;
                st.lines[i].xm = 0.5f * st.lines[i].xm + 0.5f * keep[i].xm;
            }
        else
            st.lines = keep;
        st.valid = true;
        st.heldFrames = 0;
        st.source = "detected";
    } else {
        st.valid = false;
        st.heldFrames++;
        if (st.source == "detected" || st.source == "held") st.source = st.heldFrames <= 30 ? "held" : "model";
        else st.source = "model";
    }
}

inline int laneAt(const LaneState& st, float x, float y) {
    for (int l = 0; l < 3; ++l)
        if (x < st.boundaryAt(l + 1, y)) return l;
    return 2;
}

// ---------------------------------------------------------------- perception: obstacles
struct Detection {
    Rect box;
    int lane;
    float bottom;      // y of the box bottom: the near end of the car
};

inline vector<Detection> detectObstacles(const Mat& frame, const Scalar& road, const LaneState& lanes,
                                         const Mat& laneMask, float egoX, Mat& debugMask) {
    // on the road (between the detected edges), not road-coloured, not lane paint, not our own car
    Mat onRoad = Mat::zeros(frame.size(), CV_8UC1);
    vector<Point> poly;
    for (float y : {70.0f, 525.0f}) poly.push_back(Point((int)lanes.boundaryAt(0, y) + 6, (int)y));
    for (float y : {525.0f, 70.0f}) poly.push_back(Point((int)lanes.boundaryAt(3, y) - 6, (int)y));
    fillConvexPoly(onRoad, poly, Scalar(255));
    Mat diff;
#ifdef V2_ATTEMPT1
    absdiff(frame, road, diff);
    const Mat& norm = frame;
#else
    // V2 fix round (found by the stress test): one road colour for the whole frame turns a shadow across the road
    // into "obstacles" (4 per frame, the shadowed lane paint). Normalise each row's brightness first: scale the row
    // so its road (the median of its on-road pixels) matches the reference road colour. A car covers well under
    // half of any row, so the median stays road. Paint and difference are then measured on the normalised image.
    Mat norm = frame.clone();
    {
        double roadSum = road[0] + road[1] + road[2];
        vector<int> sums;
        for (int y = 70; y <= 525; ++y) {
            int x0 = std::max(0, (int)lanes.boundaryAt(0, (float)y) + 6);
            int x1 = std::min(WIDTH - 1, (int)lanes.boundaryAt(3, (float)y) - 6);
            if (x1 - x0 < 20) continue;
            sums.clear();
            const Vec3b* row = frame.ptr<Vec3b>(y);
            for (int x = x0; x <= x1; ++x) sums.push_back(row[x][0] + row[x][1] + row[x][2]);
            std::nth_element(sums.begin(), sums.begin() + sums.size() / 2, sums.end());
            double med = std::max(1, sums[sums.size() / 2]);
            Mat r = norm.row(y);
            r.convertTo(r, -1, roadSum / med);
        }
    }
    absdiff(norm, road, diff);
#endif
    Mat d1;
    transform(diff, d1, Matx13f(1.0f / 3, 1.0f / 3, 1.0f / 3));        // mean absolute difference over B, G, R
    Mat fg = d1 > 45;
    Mat paint;                                    // all paint in the frame (the lane mask stops at y = 150)
    dilate(paintMask(norm, road) | laneMask, paint, getStructuringElement(MORPH_RECT, Size(9, 9)));
    fg.setTo(0, paint);
    fg.setTo(0, onRoad == 0);
    rectangle(fg, egoBox(egoX), Scalar(0), FILLED);
    morphologyEx(fg, fg, MORPH_OPEN, getStructuringElement(MORPH_RECT, Size(3, 3)));
    morphologyEx(fg, fg, MORPH_CLOSE, getStructuringElement(MORPH_RECT, Size(7, 7)));
    debugMask = fg;
    vector<vector<Point>> contours;
    findContours(fg, contours, RETR_EXTERNAL, CHAIN_APPROX_SIMPLE);
    vector<Detection> out;
    for (const auto& c : contours) {
        Rect b = boundingRect(c);
        if (b.area() < 80 || b.width < 6 || b.height < 6) continue;
        float cx = b.x + b.width / 2.0f, by = (float)(b.y + b.height);
        out.push_back({b, laneAt(lanes, cx, b.y + b.height / 2.0f), by});
    }
    return out;
}

// ---------------------------------------------------------------- the simulated side / rear sensor
// Not vision: it reads the simulation state, like a blind-spot radar would measure it. It covers the strip the
// camera cannot see: beside and behind the ego (image y from EGO_Y - 80 to HEIGHT + 60, below the camera's view).
struct SideReading {
    bool occupied[3] = {false, false, false};    // a car beside or behind, per lane
    bool fasterBehind[3] = {false, false, false};
};

inline SideReading sideSensor(const vector<Obstacle>& obs, float egoSpeed) {
    SideReading r;
    for (const auto& o : obs) {
        Rect b = carBox(o.lane, o.y);
        bool beside = b.y + b.height > EGO_Y - 80 && b.y < HEIGHT + 60;
        if (beside) r.occupied[o.lane] = true;
        if (o.y > EGO_Y - 20 && o.y < HEIGHT + 60 && o.speed > egoSpeed + 0.3f) r.fasterBehind[o.lane] = true;
    }
    return r;
}

// ---------------------------------------------------------------- planning
enum class Mode { CRUISE, FOLLOW, AVOID, BRAKE };
inline string modeName(Mode m) {
    switch (m) {
        case Mode::CRUISE: return "CRUISE";
        case Mode::FOLLOW: return "FOLLOW";
        case Mode::AVOID: return "AVOID";
        case Mode::BRAKE: return "BRAKE";
    }
    return "UNKNOWN";
}

struct Plan {
    Mode mode = Mode::CRUISE;
    int targetLane = 1;
    float targetSpeed = CRUISE_SPEED;
    float gap = 9999;          // pixels to the car ahead in our lane (9999: none)
    float leadSpeed = -1;      // estimated, -1: none
};

struct Agent {
    int targetLane = 1;
    int cooldown = 0;          // frames until another lane change may start
    int changeFrom = -1;       // the lane we are leaving, while a change is in progress
    float prevGap = -1, closing = 0;
    static constexpr float LOOK = 300, FOLLOW_GAP = 170, BRAKE_GAP = 70;

    static float gapAhead(const vector<Detection>& d, int lane) {
        float g = 9999;
        for (const auto& o : d)
            if (o.lane == lane && o.bottom < EGO_Y - 45 + 5) g = std::min(g, (EGO_Y - 45) - o.bottom);
        return g;
    }
    static bool laneFree(const vector<Detection>& d, const SideReading& side, int lane) {
        return gapAhead(d, lane) > LOOK && !side.occupied[lane];
    }

    Plan decide(const vector<Detection>& det, const SideReading& side, int egoLane, float egoSpeed) {
        Plan p;
        if (cooldown > 0) cooldown--;
        if (changeFrom >= 0 && egoLane == targetLane) changeFrom = -1;              // change finished
        // abort a change if the target lane stopped being safe before we arrived
        if (changeFrom >= 0 && (side.occupied[targetLane] || gapAhead(det, targetLane) < FOLLOW_GAP) &&
            laneFree(det, side, changeFrom)) {
            std::swap(targetLane, changeFrom);
        }
        int lane = changeFrom >= 0 ? targetLane : egoLane;
        float gap = gapAhead(det, lane);
        if (prevGap >= 0 && gap < 9000 && prevGap < 9000) closing = 0.7f * closing + 0.3f * (prevGap - gap);
        else closing = 0;
        prevGap = gap;
        p.gap = gap;
        float lead = gap < 9000 ? egoSpeed - closing : -1;
        p.leadSpeed = lead;

        bool blockedAhead = gap < LOOK;
        bool rearThreat = side.fasterBehind[lane];
        if ((blockedAhead || rearThreat) && changeFrom < 0 && cooldown == 0) {
            vector<int> cands;
            if (lane > 0) cands.push_back(lane - 1);
            if (lane < 2) cands.push_back(lane + 1);
            for (int c : cands)
                if (laneFree(det, side, c)) {
                    changeFrom = lane;
                    targetLane = c;
                    cooldown = 45;
                    p.mode = Mode::AVOID;
                    p.targetLane = c;
                    p.targetSpeed = std::min(CRUISE_SPEED, egoSpeed + 0.5f);
                    return p;
                }
        }
        p.targetLane = targetLane = lane;
        if (changeFrom >= 0) {
            p.mode = Mode::AVOID;
            p.targetSpeed = CRUISE_SPEED;
        } else if (gap < BRAKE_GAP) {
            p.mode = Mode::BRAKE;
            p.targetSpeed = 0.0f;
        } else if (gap < LOOK) {
            p.mode = Mode::FOLLOW;          // match the car ahead, close the gap slowly toward FOLLOW_GAP
            p.targetSpeed = std::clamp(lead + 0.02f * (gap - FOLLOW_GAP), 0.0f, CRUISE_SPEED);
        } else {
            p.mode = Mode::CRUISE;
            p.targetSpeed = CRUISE_SPEED;
        }
        return p;
    }
};

// ---------------------------------------------------------------- control (the script's gains)
inline void applyControl(float& egoX, float& speed, const Plan& p) {
    float targetX = laneCenterX(p.targetLane, (float)EGO_Y);
    float steering = std::clamp(0.08f * (targetX - egoX), -8.0f, 8.0f);
    egoX += steering;
    speed += std::clamp((p.targetSpeed - speed) * 0.15f, -0.3f, 0.3f);
    speed = std::clamp(speed, 0.0f, MAX_SPEED);
}

// ---------------------------------------------------------------- the whole simulation
struct Sim {
    float egoX = laneCenterX(1, (float)EGO_Y), speed = CRUISE_SPEED;
    vector<Obstacle> obstacles;
    LaneState lanes;
    Agent agent;
    Plan plan;
    int egoLane = 1;
    long frameNo = 0, collisions = 0;
    bool inCollision = false;
    Mat camera, frame, laneMask, objectMask;
    vector<Detection> detections;
    SideReading side;
    Scalar road;
    double perceptionMs = 0;

    void reset() {
        *this = Sim{};
        initializeTraffic(obstacles);
    }

    void render(Mat& img) const {
        drawRoad(img);
        drawObstacles(img, obstacles);
        drawEgoCar(img, egoX);
    }

    void perceive(const Mat& img) {
        road = roadColor(img);
        detectLanes(img, road, egoX, lanes, laneMask);
        detections = detectObstacles(img, road, lanes, laneMask, egoX, objectMask);
        egoLane = laneAt(lanes, egoX, (float)EGO_Y);
    }

    void step() {
        render(camera);
        auto t0 = getTickCount();
        perceive(camera);
        perceptionMs = (getTickCount() - t0) * 1000.0 / getTickFrequency();
        side = sideSensor(obstacles, speed);
        plan = agent.decide(detections, side, egoLane, speed);
        bool hit = false;                                          // simulation-level collision check
        for (const auto& o : obstacles)
            if ((carBox(o.lane, o.y) & egoBox(egoX)).area() > 0) hit = true;
        if (hit && !inCollision) collisions++;
        inCollision = hit;
        frame = camera.clone();
        drawOverlay(frame);
        applyControl(egoX, speed, plan);
        updateTraffic(obstacles, speed);
        frameNo++;
    }

    void drawOverlay(Mat& img) const {
        if (lanes.source != "model")
            for (int i = 0; i < 4; ++i)
                line(img, Point((int)lanes.lines[i].xAt(539), 539), Point((int)lanes.lines[i].xAt(160), 160),
                     lanes.source == "detected" ? Scalar(255, 160, 0) : Scalar(0, 160, 255), 2, LINE_AA);
        for (int l = 0; l < 3; ++l)
            circle(img, Point((int)((lanes.boundaryAt(l, 440) + lanes.boundaryAt(l + 1, 440)) / 2), 440), 7,
                   l == egoLane ? Scalar(0, 255, 0) : Scalar(0, 140, 0), FILLED, LINE_AA);
        for (const auto& d : detections) {
            rectangle(img, d.box, Scalar(0, 0, 255), 2);
            putText(img, "L" + std::to_string(d.lane), Point(d.box.x, std::max(20, d.box.y - 6)),
                    FONT_HERSHEY_SIMPLEX, 0.45, Scalar(0, 0, 255), 1, LINE_AA);
        }
        for (int l = 0; l < 3; ++l)
            if (side.occupied[l]) {
                int x = (int)laneCenterX(l, HEIGHT - 8);
                rectangle(img, Rect(x - 40, HEIGHT - 14, 80, 10), Scalar(0, 200, 255), FILLED);
            }
        rectangle(img, Rect(10, 10, 330, 150), Scalar(20, 20, 20), FILLED);
        char buf[96];
        putText(img, "JK DriveSim V2", Point(25, 38), FONT_HERSHEY_SIMPLEX, 0.7, Scalar(255, 255, 255), 2, LINE_AA);
        putText(img, "Mode: " + modeName(plan.mode), Point(25, 65), FONT_HERSHEY_SIMPLEX, 0.55, Scalar(0, 255, 255), 1,
                LINE_AA);
        std::snprintf(buf, sizeof buf, "Speed: %.2f  target %.2f", speed, plan.targetSpeed);
        putText(img, buf, Point(25, 90), FONT_HERSHEY_SIMPLEX, 0.5, Scalar(255, 255, 255), 1, LINE_AA);
        std::snprintf(buf, sizeof buf, "Lane: %d -> %d  Objects: %zu", egoLane, plan.targetLane, detections.size());
        putText(img, buf, Point(25, 115), FONT_HERSHEY_SIMPLEX, 0.5, Scalar(255, 255, 255), 1, LINE_AA);
        std::snprintf(buf, sizeof buf, "Lanes: %s  Collisions: %ld", lanes.source.c_str(), collisions);
        putText(img, buf, Point(25, 140), FONT_HERSHEY_SIMPLEX, 0.5,
                collisions ? Scalar(0, 0, 255) : Scalar(200, 200, 200), 1, LINE_AA);
    }
};

}  // namespace v2
