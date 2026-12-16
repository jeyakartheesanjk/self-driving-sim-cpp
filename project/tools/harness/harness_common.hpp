// MINE. Shared measurement code for the headless harnesses (the script's V1 and my V2).
//
// A version provides an adapter `Sim` with:
//   void reset(int seed)                       // seed < 0: the version's own default start
//   void place(const std::vector<Obstacle>&)   // scenario setup (replaces traffic)
//   void step()                                // exactly one iteration of the version's main loop, no window
//   cv::Mat frame, laneMask, objectMask        // what that iteration produced
//   FrameInfo info()                           // what the agent believed + ground truth from the simulation state
//
// Ground truth comes from the simulation state (lane index and y of every obstacle, ego x), never from the image.
#pragma once
#include <chrono>
#include <functional>
#include <cstdio>
#include <fstream>
#include <cstdlib>
#include <map>
#include <sstream>
#include <string>
#include <vector>

struct TruthBox {
    cv::Rect box;   // where the obstacle is in image coordinates, by the version's own geometry
    int lane;       // the obstacle's true lane
    bool drawn;     // the renderer drew it (the script skips y < 60 and y > HEIGHT - 20)
};

struct FrameInfo {
    std::string mode;
    float speed = 0;
    float egoX = 0;
    int beliefLane = 0;          // the lane the agent thinks it is in
    int targetLane = 0;
    cv::Rect ego;
    std::vector<TruthBox> truth;
    std::vector<cv::Rect> detected;
    std::vector<int> detectedLane;   // the lane the agent assigned to each detection
    std::vector<int> lineX;          // lane detector: line positions at the bottom
    std::vector<int> laneCenters;
    bool lanesDetected = false;
    double perceptionMs = 0;         // detectLanes + detectObjects
    double frameMs = 0;              // the whole loop body
};

inline int trueEgoLane(float egoX, const std::vector<int>& centersAtEgo) {
    int best = 0;
    for (int i = 1; i < (int)centersAtEgo.size(); ++i)
        if (std::abs(egoX - centersAtEgo[i]) < std::abs(egoX - centersAtEgo[best])) best = i;
    return best;
}

struct Totals {
    long frames = 0, collisionFrames = 0, collisionEvents = 0, overlapUndrawnFrames = 0;
    long cruise = 0, avoid = 0, brake = 0, follow = 0, laneChanges = 0, flipBacks = 0;
    long visible = 0, detectedMatched = 0, missed = 0, missedMerged = 0, falsePos = 0, laneWrong = 0, laneJudged = 0;
    long lanesDetectedFrames = 0;
    std::map<int, long> lineCountHist, centerCountHist;
    double speedSum = 0, percMsSum = 0, frameMsSum = 0;
    bool inCollision = false;
    int lastTarget = -1, lastChangeFrame = -1000, prevTarget = -1;
};

// Matches detections to drawn truth boxes (detection centre inside the truth box) and updates the totals.
inline void account(Totals& T, const FrameInfo& f, long frameNo, std::ostream* events) {
    T.frames++;
    T.speedSum += f.speed;
    T.percMsSum += f.perceptionMs;
    T.frameMsSum += f.frameMs;
    if (f.mode == "CRUISE") T.cruise++;
    else if (f.mode == "AVOID") T.avoid++;
    else if (f.mode == "FOLLOW") T.follow++;
    else T.brake++;
    T.lineCountHist[(int)f.lineX.size()]++;
    T.centerCountHist[(int)f.laneCenters.size()]++;
    if (f.lanesDetected) T.lanesDetectedFrames++;

    bool hit = false, hitUndrawn = false;
    for (const auto& t : f.truth) {
        if ((t.box & f.ego).area() > 0) {
            hit = true;
            if (!t.drawn) hitUndrawn = true;
        }
    }
    if (hit) T.collisionFrames++;
    if (hitUndrawn) T.overlapUndrawnFrames++;
    if (hit && !T.inCollision) {
        T.collisionEvents++;
        if (events) *events << frameNo << ",collision,ego x " << (int)f.egoX << "\n";
    }
    T.inCollision = hit;

    std::vector<bool> used(f.detected.size(), false);
    for (const auto& t : f.truth) {
        if (!t.drawn) continue;
        T.visible++;
        bool found = false;
        for (size_t i = 0; i < f.detected.size(); ++i) {
            cv::Point c(f.detected[i].x + f.detected[i].width / 2, f.detected[i].y + f.detected[i].height / 2);
            if (!used[i] && t.box.contains(c)) {
                used[i] = true;
                found = true;
                T.detectedMatched++;
                int cy = c.y;
                if (cy > 170 && cy < 520) {          // the script's "near enough" band: where lane decisions happen
                    T.laneJudged++;
                    if (f.detectedLane[i] != t.lane) T.laneWrong++;
                }
                break;
            }
        }
        if (!found) {
            T.missed++;
            bool merged = false;
            for (const auto& u : f.truth)      // why: another drawn car overlaps it (one merged blob)?
                if (&u != &t && u.drawn && (u.box & t.box).area() > 0) { merged = true; break; }
            if (merged) T.missedMerged++;
            static const bool logMisses = std::getenv("JKDS_LOG_MISSES") != nullptr;   // MINE: diagnostics only
            if (logMisses && !merged)
                std::fprintf(stderr, "miss frame %ld lane %d box y %d..%d x %d w %d\n", frameNo, t.lane, t.box.y,
                             t.box.y + t.box.height, t.box.x, t.box.width);
        }
    }
    for (bool u : used)
        if (!u) T.falsePos++;

    if (T.lastTarget >= 0 && f.targetLane != T.lastTarget) {
        T.laneChanges++;
        if (f.targetLane == T.prevTarget && frameNo - T.lastChangeFrame < 30) T.flipBacks++;
        if (events) *events << frameNo << ",target lane " << T.lastTarget << " -> " << f.targetLane << "," << f.mode << "\n";
        T.prevTarget = T.lastTarget;
        T.lastChangeFrame = (int)frameNo;
    }
    T.lastTarget = f.targetLane;
}

inline std::string totalsJson(const Totals& T) {
    std::ostringstream o;
    auto hist = [&](const std::map<int, long>& h) {
        std::ostringstream s;
        s << "{";
        bool first = true;
        for (auto& [k, v] : h) {
            s << (first ? "" : ", ") << "\"" << k << "\": " << v;
            first = false;
        }
        s << "}";
        return s.str();
    };
    o << "{\"frames\": " << T.frames << ", \"collision_events\": " << T.collisionEvents
      << ", \"collision_frames\": " << T.collisionFrames << ", \"overlap_undrawn_frames\": " << T.overlapUndrawnFrames
      << ", \"cruise\": " << T.cruise << ", \"avoid\": " << T.avoid << ", \"follow\": " << T.follow << ", \"brake\": " << T.brake
      << ", \"lane_changes\": " << T.laneChanges << ", \"flip_backs_30f\": " << T.flipBacks
      << ", \"mean_speed\": " << (T.frames ? T.speedSum / T.frames : 0)
      << ", \"visible\": " << T.visible << ", \"detected\": " << T.detectedMatched << ", \"missed\": " << T.missed
      << ", \"missed_overlapping_another_car\": " << T.missedMerged << ", \"false_positives\": " << T.falsePos << ", \"lane_judged\": " << T.laneJudged
      << ", \"lane_wrong\": " << T.laneWrong << ", \"lanes_detected_frames\": " << T.lanesDetectedFrames
      << ", \"line_count_hist\": " << hist(T.lineCountHist) << ", \"center_count_hist\": " << hist(T.centerCountHist)
      << ", \"mean_perception_ms\": " << (T.frames ? T.percMsSum / T.frames : 0)
      << ", \"mean_frame_ms\": " << (T.frames ? T.frameMsSum / T.frames : 0) << "}";
    return o.str();
}

inline double msSince(std::chrono::steady_clock::time_point t0) {
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
}


// ---------------------------------------------------------------- perception stress (MINE)
// The version's own perception is run on the clean camera frame and on changed copies of it (what a real camera
// does: dusk, noise, blur, a shadow, haze, JPEG; plus two scene changes: a pink flower bed on the grass and a red
// car that is not magenta). Truth comes from the simulation state. The decision made from the changed frame is
// compared with the decision made from the clean frame.
struct Perception {
    std::vector<cv::Rect> boxes;
    std::vector<int> lineX, laneCenters;
};

struct StressRow {
    long frames = 0, visible = 0, found = 0, falsePos = 0, changed = 0, lanesOk = 0, cruiseIntoRed = 0;
    double lines = 0, centers = 0;
};

template <class Sim>
void stressRun(Sim& sim, long n, const std::string& outJson, const std::string& snapDir = "", long snapFrame = -1) {
    using Fn = std::function<void(cv::Mat&, std::vector<TruthBox>&, Sim&)>;
    std::vector<std::pair<std::string, Fn>> P = {
        {"clean", [](cv::Mat&, std::vector<TruthBox>&, Sim&) {}},
        {"dusk (brightness x0.6)", [](cv::Mat& m, auto&, Sim&) { m.convertTo(m, -1, 0.6, 0); }},
        {"bright sun (x1.3 +30)", [](cv::Mat& m, auto&, Sim&) { m.convertTo(m, -1, 1.3, 30); }},
        {"sensor noise (sigma 12)", [](cv::Mat& m, auto&, Sim&) {
             cv::Mat nz(m.size(), CV_16SC3); cv::randn(nz, 0, 12); cv::Mat t; m.convertTo(t, CV_16SC3); t += nz;
             t.convertTo(m, CV_8UC3); }},
        {"heavy noise (sigma 30)", [](cv::Mat& m, auto&, Sim&) {
             cv::Mat nz(m.size(), CV_16SC3); cv::randn(nz, 0, 30); cv::Mat t; m.convertTo(t, CV_16SC3); t += nz;
             t.convertTo(m, CV_8UC3); }},
        {"motion blur (7 px)", [](cv::Mat& m, auto&, Sim&) {
             cv::Mat k = cv::Mat::zeros(7, 7, CV_32F); k.row(3).setTo(1.0f / 7); cv::filter2D(m, m, -1, k); }},
        {"shadow band (rows 250-330 x0.45)", [](cv::Mat& m, auto&, Sim&) {
             cv::Mat b = m.rowRange(250, 330); b.convertTo(b, -1, 0.45, 0); }},
        {"haze (x0.5 +70)", [](cv::Mat& m, auto&, Sim&) { m.convertTo(m, -1, 0.5, 70); }},
        {"JPEG quality 25", [](cv::Mat& m, auto&, Sim&) {
             std::vector<uchar> buf; cv::imencode(".jpg", m, buf, {cv::IMWRITE_JPEG_QUALITY, 25});
             m = cv::imdecode(buf, cv::IMREAD_COLOR); }},
        {"pink flower bed on the grass", [](cv::Mat& m, auto&, Sim&) {
             cv::ellipse(m, cv::Point(90, 330), cv::Size(40, 18), 0, 0, 360, cv::Scalar(200, 60, 200), cv::FILLED); }},
        {"red car ahead in the ego lane", [](cv::Mat& m, std::vector<TruthBox>& tr, Sim& s) {
             cv::Rect r = s.carBox(s.beliefLaneNow(), 330);
             cv::rectangle(m, r, cv::Scalar(40, 40, 210), cv::FILLED);
             tr.push_back({r, s.beliefLaneNow(), true}); }},
    };
    std::vector<StressRow> R(P.size());
    for (long k = 0; k < n; ++k) {
        cv::Mat clean = sim.renderClean();
        std::vector<TruthBox> truth0 = sim.truthNow();
        Perception p0 = sim.perceive(clean, -1);
        auto d0 = sim.decide(p0);
        for (size_t i = 0; i < P.size(); ++i) {
            cv::Mat img = clean.clone();
            std::vector<TruthBox> truth = truth0;
            P[i].second(img, truth, sim);
            Perception p = sim.perceive(img, (int)i);
            auto d = sim.decide(p);
            if (k == snapFrame && !snapDir.empty()) {    // for the video: the camera image + this version's boxes
                cv::Mat shot = img.clone();
                for (auto& b : p.boxes) cv::rectangle(shot, b, cv::Scalar(0, 0, 255), 2);
                char name[64];
                std::snprintf(name, sizeof name, "/stress_%02zu.jpg", i);
                cv::imwrite(snapDir + name, shot, {cv::IMWRITE_JPEG_QUALITY, 92});
                std::ofstream(snapDir + "/stress_" + std::to_string(i) + ".txt")
                    << P[i].first << "\n" << d.first << " lane " << d.second << "\nboxes " << p.boxes.size() << "\n";
            }
            StressRow& r = R[i];
            r.frames++;
            r.lines += p.lineX.size();
            r.centers += p.laneCenters.size();
            if (sim.lanesCorrect(p)) r.lanesOk++;
            if (d != d0) r.changed++;
            if (P[i].first.rfind("red car", 0) == 0 && d.first == "CRUISE" && d.second == sim.beliefLaneNow()) r.cruiseIntoRed++;
            std::vector<bool> used(p.boxes.size(), false);
            for (auto& t : truth) {
                if (!t.drawn) continue;
                r.visible++;
                for (size_t j = 0; j < p.boxes.size(); ++j) {
                    cv::Point c(p.boxes[j].x + p.boxes[j].width / 2, p.boxes[j].y + p.boxes[j].height / 2);
                    if (!used[j] && t.box.contains(c)) { used[j] = true; r.found++; break; }
                }
            }
            for (bool u : used) if (!u) r.falsePos++;
        }
        sim.step();
    }
    std::ofstream o(outJson);
    o << "[\n";
    for (size_t i = 0; i < P.size(); ++i) {
        auto& r = R[i];
        o << " {\"perturbation\": \"" << P[i].first << "\", \"frames\": " << r.frames << ", \"visible\": " << r.visible
          << ", \"found\": " << r.found << ", \"false_positives\": " << r.falsePos << ", \"decision_changed\": "
          << r.changed << ", \"lanes_correct_frames\": " << r.lanesOk << ", \"mean_lines\": " << r.lines / r.frames
          << ", \"mean_lane_centers\": " << r.centers / r.frames << ", \"cruise_into_red_car\": " << r.cruiseIntoRed
          << "}" << (i + 1 < P.size() ? "," : "") << "\n";
        std::printf("%-34s recall %5.1f%%  false+ %5ld  decision changed %4ld/%ld  lanes ok %4ld  lines %.2f  centers %.2f%s\n",
                    P[i].first.c_str(), r.visible ? 100.0 * r.found / r.visible : 100.0, r.falsePos, r.changed, r.frames,
                    r.lanesOk, r.lines / r.frames, r.centers / r.frames,
                    P[i].first.rfind("red car", 0) == 0 ? (" cruise into it " + std::to_string(r.cruiseIntoRed)).c_str() : "");
    }
    o << "]\n";
}

// ---------------------------------------------------------------- the command line, shared by both harnesses
//   run   SCENARIO FRAMES OUTDIR [--save K] [--masks]   one scenario, per-frame CSV + events + totals (+ frames)
//   eval  SEED_FROM SEED_TO FRAMES                      random-traffic seeds, one JSON line per seed
// SCENARIO: default (the version's own start), clear, ahead, blocked, reset
template <class Sim>
int harnessMain(int argc, char** argv, const char* version) {
    if (argc < 2) {
        std::fprintf(stderr, "usage: %s run SCENARIO FRAMES OUTDIR [--save K] [--masks] | eval FROM TO FRAMES\n", argv[0]);
        return 2;
    }
    std::string cmd = argv[1];
    if (cmd == "eval" && argc >= 5) {
        int a = std::atoi(argv[2]), b = std::atoi(argv[3]);
        long n = std::atol(argv[4]);
        for (int seed = a; seed <= b; ++seed) {
            Sim sim;
            sim.reset(seed);
            Totals T;
            for (long k = 0; k < n; ++k) {
                sim.step();
                account(T, sim.info(), k, nullptr);
            }
            std::printf("{\"version\": \"%s\", \"seed\": %d, \"totals\": %s}\n", version, seed, totalsJson(T).c_str());
            std::fflush(stdout);
        }
        return 0;
    }
    if (cmd == "stress" && argc >= 4) {      // stress FRAMES OUT.json [SNAPDIR FRAME]   (the version's default traffic)
        Sim sim;
        sim.reset(-1);
        stressRun(sim, std::atol(argv[2]), argv[3], argc >= 6 ? argv[4] : "", argc >= 6 ? std::atol(argv[5]) : -1);
        return 0;
    }
    if (cmd != "run" || argc < 5) return 2;
    std::string scen = argv[2];
    long n = std::atol(argv[3]);
    std::string out = argv[4];
    int saveEvery = 0;
    bool masks = false;
    for (int i = 5; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--save" && i + 1 < argc) saveEvery = std::atoi(argv[++i]);
        if (a == "--masks") masks = true;
    }
    Sim sim;
    sim.reset(-1);
    using O = Obstacle;
    if (scen == "clear") sim.place({});
    else if (scen == "ahead") sim.place({O{1, 120.0f, 2.0f}});
    else if (scen == "blocked") sim.place({O{0, 150.0f, 2.0f}, O{1, 150.0f, 2.0f}, O{2, 150.0f, 2.0f}});
    // edge cases (MINE): a car beside the ego, below the camera's view, keeping pace, while the ego lane is blocked
    else if (scen == "blindspot") sim.place({O{1, 200.0f, 2.0f}, O{0, 540.0f, 4.0f}});
    else if (scen == "stopped") sim.place({O{1, 120.0f, 0.0f}});                       // a stopped car ahead
    else if (scen == "wall") sim.place({O{0, 120.0f, 0.0f}, O{1, 120.0f, 0.0f}, O{2, 120.0f, 0.0f}});
    else if (scen == "overtaker") sim.place({O{1, 590.0f, 6.0f}});                   // faster car from behind (the script respawns anything below y 600)
    else if (scen == "twin") sim.place({O{1, 150.0f, 2.0f}, O{1, 170.0f, 2.0f}});    // two cars, same lane, close
    else if (scen != "default" && scen != "reset") {
        std::fprintf(stderr, "unknown scenario %s\n", scen.c_str());
        return 2;
    }
    std::ofstream csv(out + "/frames.csv"), ev(out + "/events.csv");
    csv << "frame,mode,speed,ego_x,belief_lane,true_lane,target_lane,visible,detected,lines,centers,lanes_detected,"
           "collision,perception_ms,frame_ms,line_x\n";
    ev << "frame,event,detail\n";
    Totals T;
    cv::Mat first;
    for (long k = 0; k < n; ++k) {
        if (scen == "reset" && k == n / 2) {   // press R halfway
            sim.pressReset();
            ev << k << ",reset (R),\n";
        }
        sim.step();
        FrameInfo f = sim.info();
        account(T, f, k, &ev);
        bool hit = false;
        int vis = 0;
        for (auto& t : f.truth) {
            if ((t.box & f.ego).area() > 0) hit = true;
            if (t.drawn) vis++;
        }
        std::ostringstream lx;
        for (size_t i = 0; i < f.lineX.size(); ++i) lx << (i ? " " : "") << f.lineX[i];
        csv << k << "," << f.mode << "," << f.speed << "," << f.egoX << "," << f.beliefLane << ","
            << trueEgoLane(f.egoX, sim.centersAtEgo()) << "," << f.targetLane << "," << vis << "," << f.detected.size()
            << "," << f.lineX.size() << "," << f.laneCenters.size() << "," << f.lanesDetected << "," << hit << ","
            << f.perceptionMs << "," << f.frameMs << "," << lx.str() << "\n";
        if (k == 0) first = sim.frame.clone();
        if (scen == "reset" && k == n / 2) {
            cv::Mat d;
            cv::absdiff(first, sim.frame, d);
            ev << k << ",frame after reset vs frame 0: differing pixels," << cv::countNonZero(d.reshape(1)) << "\n";
        }
        if (saveEvery > 0 && k % saveEvery == 0) {
            char name[64];
            std::snprintf(name, sizeof name, "/f_%05ld.jpg", k);
            cv::imwrite(out + name, sim.frame, {cv::IMWRITE_JPEG_QUALITY, 92});
            if (masks) {
                std::snprintf(name, sizeof name, "/lane_%05ld.png", k);
                cv::imwrite(out + name, sim.laneMask);
                std::snprintf(name, sizeof name, "/obj_%05ld.png", k);
                cv::imwrite(out + name, sim.objectMask);
            }
        }
    }
    std::ofstream(out + "/totals.json") << totalsJson(T) << "\n";
    std::printf("%s %s %ld frames: %s\n", version, scen.c_str(), n, totalsJson(T).c_str());
    return 0;
}
