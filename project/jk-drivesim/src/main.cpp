#include <opencv2/opencv.hpp>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <string>
#include <vector>

using namespace cv;
using namespace std;

constexpr int WIDTH = 960;
constexpr int HEIGHT = 540;

constexpr int ROAD_TOP_Y = 40;
constexpr int ROAD_BOTTOM_Y = 539;

struct Obstacle {
    int lane;
    float y;
    float speed;
};

struct SimulationState {
    float egoX = WIDTH / 2.0f;
    float speed = 4.0f;
    int targetLane = 0;
    vector<Obstacle> obstacles;
};

void drawRoad(Mat& frame) {
    frame = Mat(
        HEIGHT,
        WIDTH,
        CV_8UC3,
        Scalar(70, 130, 70)
    );

    vector<Point> roadPolygon = {
        Point(330, ROAD_TOP_Y),
        Point(630, ROAD_TOP_Y),
        Point(950, HEIGHT),
        Point(10, HEIGHT)
    };

    fillConvexPoly(
        frame,
        roadPolygon,
        Scalar(55, 55, 55)
    );

    // Outer road edges and the central lane dividers.
    line(frame, Point(330, ROAD_TOP_Y), Point(10, HEIGHT),
         Scalar(255, 255, 255), 5);

    line(frame, Point(480, ROAD_TOP_Y), Point(480, HEIGHT),
         Scalar(0, 220, 255), 4);

    line(frame, Point(630, ROAD_TOP_Y), Point(950, HEIGHT),
         Scalar(255, 255, 255), 5);

    // Dashed markings beside the center divider.
    for (int y = 100; y < HEIGHT; y += 70) {
        float t1 = static_cast<float>(y - ROAD_TOP_Y)
                   / (HEIGHT - ROAD_TOP_Y);

        int halfWidth = static_cast<int>(150 + 320 * t1);

        int dashWidth = 4;
        line(frame,
             Point(480 - halfWidth / 2, y),
             Point(480 - halfWidth / 2, min(y + 35, HEIGHT - 1)),
             Scalar(230, 230, 230), dashWidth);

        line(frame,
             Point(480 + halfWidth / 2, y),
             Point(480 + halfWidth / 2, min(y + 35, HEIGHT - 1)),
             Scalar(230, 230, 230), dashWidth);
    }
}

void drawEgoCar(Mat& frame, float egoX) {
    Point center(
        static_cast<int>(egoX),
        HEIGHT - 75
    );

    rectangle(
        frame,
        Rect(center.x - 28, center.y - 45, 56, 90),
        Scalar(220, 80, 20),
        FILLED
    );

    rectangle(
        frame,
        Rect(center.x - 18, center.y - 30, 36, 28),
        Scalar(180, 220, 240),
        FILLED
    );

    rectangle(
        frame,
        Rect(center.x - 18, center.y + 8, 36, 18),
        Scalar(40, 40, 40),
        FILLED
    );
}

int laneCenterX(int lane, int y) {
    // Three perspective lanes with approximate centers.
    float t = static_cast<float>(y - ROAD_TOP_Y)
              / (HEIGHT - ROAD_TOP_Y);

    float halfRoad = 150.0f + 320.0f * t;
    float laneWidth = (2.0f * halfRoad) / 3.0f;

    float leftEdge = 480.0f - halfRoad;

    return static_cast<int>(
        leftEdge + laneWidth * (lane + 0.5f)
    );
}

void drawObstacles(Mat& frame,
                   const vector<Obstacle>& obstacles) {
    for (const auto& obstacle : obstacles) {
        int y = static_cast<int>(obstacle.y);

        if (y < 60 || y > HEIGHT - 20) {
            continue;
        }

        float scale = 0.45f +
            0.75f * (static_cast<float>(y) / HEIGHT);

        int carWidth = static_cast<int>(42 * scale);
        int carHeight = static_cast<int>(65 * scale);

        int x = laneCenterX(obstacle.lane, y);

        rectangle(
            frame,
            Rect(
                x - carWidth / 2,
                y - carHeight / 2,
                carWidth,
                carHeight
            ),
            Scalar(220, 0, 220),
            FILLED
        );

        rectangle(
            frame,
            Rect(
                x - carWidth / 3,
                y - carHeight / 4,
                2 * carWidth / 3,
                carHeight / 3
            ),
            Scalar(60, 60, 60),
            FILLED
        );
    }
}

void initializeTraffic(SimulationState& state) {
    state.obstacles = {
        {1, 210.0f, 2.0f},
        {0, 80.0f, 1.5f},
        {2, -80.0f, 1.8f}
    };
}

void updateTraffic(SimulationState& state) {
    for (auto& obstacle : state.obstacles) {
        obstacle.y += state.speed - obstacle.speed;
    }

    for (auto& obstacle : state.obstacles) {
        if (obstacle.y > HEIGHT + 60) {
            obstacle.y = -80.0f;
            obstacle.lane = rand() % 3;
        }
    }
}

struct LaneInfo {
    bool detected = false;
    vector<int> lineXAtBottom;
    vector<int> laneCenters;
};

LaneInfo detectLanes(const Mat& frame, Mat& debugMask) {
    Mat hsv;
    cvtColor(frame, hsv, COLOR_BGR2HSV);

    Mat whiteMask;
    inRange(
        hsv,
        Scalar(0, 0, 150),
        Scalar(180, 80, 255),
        whiteMask
    );

    Mat yellowMask;
    inRange(
        hsv,
        Scalar(15, 80, 100),
        Scalar(40, 255, 255),
        yellowMask
    );

    Mat laneMask;
    bitwise_or(whiteMask, yellowMask, laneMask);

    // Ignore the sky and most of the scene above the road.
    Mat roiMask = Mat::zeros(frame.size(), CV_8UC1);

    vector<Point> roi = {
        Point(180, 180),
        Point(780, 180),
        Point(950, 539),
        Point(10, 539)
    };

    fillConvexPoly(roiMask, roi, Scalar(255));
    bitwise_and(laneMask, roiMask, debugMask);

    Mat edges;
    Canny(debugMask, edges, 50, 150);

    vector<Vec4i> lines;
    HoughLinesP(
        edges,
        lines,
        1,
        CV_PI / 180.0,
        35,
        35,
        25
    );

    vector<float> xPositions;

    for (const auto& lineSegment : lines) {
        float x1 = static_cast<float>(lineSegment[0]);
        float y1 = static_cast<float>(lineSegment[1]);
        float x2 = static_cast<float>(lineSegment[2]);
        float y2 = static_cast<float>(lineSegment[3]);

        float dy = y2 - y1;

        if (std::abs(dy) < 1.0f) {
            continue;
        }

        float dx = x2 - x1;
        float slope = dx / dy;

        // Extrapolate line position near the bottom of the image.
        float xBottom =
            x1 + slope * (539.0f - y1);

        if (xBottom >= 0 && xBottom < WIDTH) {
            xPositions.push_back(xBottom);
        }
    }

    sort(xPositions.begin(), xPositions.end());

    LaneInfo info;

    // Cluster nearby Hough detections to avoid treating
    // multiple segments of one marking as separate lanes.
    for (float x : xPositions) {
        if (info.lineXAtBottom.empty() ||
            std::abs(x - info.lineXAtBottom.back()) > 35) {
            info.lineXAtBottom.push_back(
                static_cast<int>(x)
            );
        }
    }

    // Keep only plausible lane markings in the road region.
    vector<int> filtered;

    for (int x : info.lineXAtBottom) {
        if (x > 10 && x < 950) {
            filtered.push_back(x);
        }
    }

    info.lineXAtBottom = filtered;

    for (size_t i = 1; i < info.lineXAtBottom.size(); ++i) {
        int center = (
            info.lineXAtBottom[i - 1] +
            info.lineXAtBottom[i]
        ) / 2;

        info.laneCenters.push_back(center);
    }

    info.detected = info.laneCenters.size() >= 2;
    return info;
}

void drawLaneDebug(Mat& frame, const LaneInfo& lanes) {
    for (int x : lanes.lineXAtBottom) {
        line(
            frame,
            Point(x, HEIGHT - 100),
            Point(480, 40),
            Scalar(255, 0, 0),
            2
        );
    }

    for (int center : lanes.laneCenters) {
        circle(
            frame,
            Point(center, HEIGHT - 100),
            8,
            Scalar(0, 255, 0),
            FILLED
        );
    }
}

struct DetectedObject {
    Rect box;
    Point center;
    float distanceProxy;
};

vector<DetectedObject> detectObjects(
    const Mat& frame,
    Mat& debugMask
) {
    Mat hsv;
    cvtColor(frame, hsv, COLOR_BGR2HSV);

    // The simulated vehicle marker is magenta.
    inRange(
        hsv,
        Scalar(135, 100, 80),
        Scalar(175, 255, 255),
        debugMask
    );

    Mat kernel = getStructuringElement(
        MORPH_RECT,
        Size(3, 3)
    );

    morphologyEx(
        debugMask,
        debugMask,
        MORPH_OPEN,
        kernel
    );

    morphologyEx(
        debugMask,
        debugMask,
        MORPH_CLOSE,
        kernel
    );

    vector<vector<Point>> contours;
    findContours(
        debugMask,
        contours,
        RETR_EXTERNAL,
        CHAIN_APPROX_SIMPLE
    );

    vector<DetectedObject> objects;

    for (const auto& contour : contours) {
        Rect box = boundingRect(contour);

        if (box.area() < 80) {
            continue;
        }

        Point center(
            box.x + box.width / 2,
            box.y + box.height / 2
        );

        // In this perspective simulation, lower image position
        // is used only as a rough distance proxy.
        float distanceProxy =
            static_cast<float>(HEIGHT - center.y);

        objects.push_back({
            box,
            center,
            distanceProxy
        });
    }

    return objects;
}

void drawDetectedObjects(
    Mat& frame,
    const vector<DetectedObject>& objects
) {
    for (const auto& object : objects) {
        rectangle(
            frame,
            object.box,
            Scalar(0, 0, 255),
            2
        );

        putText(
            frame,
            "SIM VEHICLE",
            Point(object.box.x, max(20, object.box.y - 8)),
            FONT_HERSHEY_SIMPLEX,
            0.45,
            Scalar(0, 0, 255),
            1
        );
    }
}

enum class DriveMode {
    CRUISE,
    AVOID,
    BRAKE
};

string modeName(DriveMode mode) {
    switch (mode) {
        case DriveMode::CRUISE: return "CRUISE";
        case DriveMode::AVOID: return "AVOID";
        case DriveMode::BRAKE: return "BRAKE";
    }
    return "UNKNOWN";
}

int estimateLaneFromX(int x) {
    if (x < 330) return 0;
    if (x < 630) return 1;
    return 2;
}

bool laneOccupied(
    int lane,
    const vector<DetectedObject>& objects
) {
    for (const auto& object : objects) {
        int objectLane = estimateLaneFromX(
            object.center.x
        );

        bool nearEnough =
            object.center.y > 170 &&
            object.center.y < HEIGHT - 20;

        if (objectLane == lane && nearEnough) {
            return true;
        }
    }

    return false;
}

struct DrivingDecision {
    DriveMode mode = DriveMode::CRUISE;
    int targetLane = 1;
    float targetSpeed = 4.0f;
};

DrivingDecision makeDecision(
    int currentLane,
    const vector<DetectedObject>& objects
) {
    DrivingDecision decision;
    decision.targetLane = currentLane;

    if (!laneOccupied(currentLane, objects)) {
        decision.mode = DriveMode::CRUISE;
        decision.targetSpeed = 4.0f;
        return decision;
    }

    // Prefer a neighboring lane that is not occupied.
    vector<int> candidates;

    if (currentLane > 0) {
        candidates.push_back(currentLane - 1);
    }

    if (currentLane < 2) {
        candidates.push_back(currentLane + 1);
    }

    for (int candidate : candidates) {
        if (!laneOccupied(candidate, objects)) {
            decision.mode = DriveMode::AVOID;
            decision.targetLane = candidate;
            decision.targetSpeed = 2.5f;
            return decision;
        }
    }

    decision.mode = DriveMode::BRAKE;
    decision.targetSpeed = 0.0f;
    return decision;
}

void applyControl(
    SimulationState& state,
    const DrivingDecision& decision
) {
    int targetX = laneCenterX(
        decision.targetLane,
        HEIGHT - 100
    );

    float error = targetX - state.egoX;

    // Simple proportional steering for this 2D visualization.
    float steering = 0.08f * error;

    steering = std::clamp(
        steering,
        -8.0f,
        8.0f
    );

    state.egoX += steering;

    float speedError = decision.targetSpeed - state.speed;

    state.speed += std::clamp(
        speedError * 0.15f,
        -0.3f,
        0.3f
    );

    state.speed = std::clamp(
        state.speed,
        0.0f,
        5.0f
    );

    state.targetLane = decision.targetLane;
}

void drawHud(
    Mat& frame,
    DriveMode mode,
    float speed,
    int lane,
    size_t objectCount
) {
    rectangle(
        frame,
        Rect(10, 10, 310, 120),
        Scalar(20, 20, 20),
        FILLED
    );

    putText(
        frame,
        "JK DriveSim",
        Point(25, 38),
        FONT_HERSHEY_SIMPLEX,
        0.7,
        Scalar(255, 255, 255),
        2
    );

    putText(
        frame,
        "Mode: " + modeName(mode),
        Point(25, 65),
        FONT_HERSHEY_SIMPLEX,
        0.55,
        Scalar(0, 255, 255),
        1
    );

    putText(
        frame,
        "Speed: " + to_string(speed),
        Point(25, 90),
        FONT_HERSHEY_SIMPLEX,
        0.5,
        Scalar(255, 255, 255),
        1
    );

    putText(
        frame,
        "Lane: " + to_string(lane) +
        " Objects: " + to_string(objectCount),
        Point(25, 115),
        FONT_HERSHEY_SIMPLEX,
        0.5,
        Scalar(255, 255, 255),
        1
    );
}

int main() {
    srand(7);

    SimulationState state;
    initializeTraffic(state);

    int currentLane = 1;

    namedWindow(
        "JK DriveSim - Autonomous Driving",
        WINDOW_NORMAL
    );

    while (true) {
        Mat frame;
        drawRoad(frame);

        drawObstacles(frame, state.obstacles);
        drawEgoCar(frame, state.egoX);

        Mat laneMask;
        LaneInfo lanes = detectLanes(frame, laneMask);

        Mat objectMask;
        vector<DetectedObject> objects =
            detectObjects(frame, objectMask);

        drawLaneDebug(frame, lanes);
        drawDetectedObjects(frame, objects);

        DrivingDecision decision =
            makeDecision(currentLane, objects);

        currentLane = decision.targetLane;

        applyControl(state, decision);
        updateTraffic(state);

        drawHud(
            frame,
            decision.mode,
            state.speed,
            currentLane,
            objects.size()
        );

        imshow(
            "JK DriveSim - Autonomous Driving",
            frame
        );

        int key = waitKey(30);

        if (key == 27 || key == 'q') {
            break;
        }

        if (key == 'r') {
            state = SimulationState{};
            initializeTraffic(state);
            currentLane = 1;
        }
    }

    destroyAllWindows();
    return 0;
}
