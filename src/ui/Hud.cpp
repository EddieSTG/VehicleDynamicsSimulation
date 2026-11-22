#include "ui/Hud.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

namespace ui {
namespace {

using vehicle::Vec3;

constexpr double kPi = 3.14159265358979323846;
constexpr double kGravity = 9.81;

// Colours used by the HUD.
constexpr ImU32 kTextColour = IM_COL32(245, 245, 245, 255);
constexpr ImU32 kMutedColour = IM_COL32(200, 205, 215, 200);
constexpr ImU32 kPanelColour = IM_COL32(10, 14, 22, 170);
constexpr ImU32 kGaugeTrack = IM_COL32(60, 66, 80, 220);
constexpr ImU32 kGreen = IM_COL32(90, 220, 110, 255);
constexpr ImU32 kAmber = IM_COL32(240, 190, 60, 255);
constexpr ImU32 kRed = IM_COL32(235, 70, 60, 255);
constexpr ImU32 kBlue = IM_COL32(80, 160, 255, 255);

double clampUnit(double v) {
    return std::clamp(v, 0.0, 1.0);
}

ImVec2 pointOnCircle(ImVec2 centre, double radius, double angle) {
    return ImVec2(centre.x + static_cast<float>(radius * std::cos(angle)),
                  centre.y + static_cast<float>(radius * std::sin(angle)));
}

// Colour that moves from green through amber to red as a fraction rises.
ImU32 loadColour(double fraction) {
    if (fraction < 0.6) {
        return kGreen;
    }
    if (fraction < 0.85) {
        return kAmber;
    }
    return kRed;
}

void drawPanel(ImDrawList* dl, ImVec2 min, ImVec2 max) {
    dl->AddRectFilled(min, max, kPanelColour, 8.0f);
}

void drawText(ImDrawList* dl, ImVec2 position, ImU32 colour, const char* text, float size = 0.0f) {
    ImFont* font = ImGui::GetFont();
    float fontSize = size;
    if (fontSize <= 0.0f) {
        fontSize = ImGui::GetFontSize();
    }
    dl->AddText(font, fontSize, position, colour, text);
}

// Vertical bar that fills from the bottom.
void drawVerticalBar(ImDrawList* dl, ImVec2 topLeft, float width, float height, double fraction, ImU32 colour, const char* label) {
    dl->AddRectFilled(topLeft, ImVec2(topLeft.x + width, topLeft.y + height), kGaugeTrack, 3.0f);
    const float filled = static_cast<float>(clampUnit(fraction)) * height;
    dl->AddRectFilled(ImVec2(topLeft.x, topLeft.y + height - filled), ImVec2(topLeft.x + width, topLeft.y + height), colour, 3.0f);
    drawText(dl, ImVec2(topLeft.x - 4.0f, topLeft.y + height + 4.0f), kMutedColour, label);
}

// Speed dial: a 270° arc from bottom-left to bottom-right, with ticks and a needle.
void drawSpeedometer(ImDrawList* dl, ImVec2 centre, double radius, double speedKmh) {
    const double start = 0.75 * kPi;   // bottom-left
    const double sweep = 1.5 * kPi;
    const double maxKmh = 240.0;
    const double fraction = clampUnit(speedKmh / maxKmh);

    dl->PathArcTo(centre, static_cast<float>(radius), static_cast<float>(start), static_cast<float>(start + sweep), 72);
    dl->PathStroke(kGaugeTrack, ImDrawFlags_None, 10.0f);

    dl->PathArcTo(centre, static_cast<float>(radius), static_cast<float>(start), static_cast<float>(start + sweep * fraction), 72);
    dl->PathStroke(loadColour(fraction), ImDrawFlags_None, 10.0f);

    for (int tick = 0; tick <= 12; ++tick) {
        const double angle = start + sweep * tick / 12.0;
        dl->AddLine(pointOnCircle(centre, radius - 18.0, angle), pointOnCircle(centre, radius - 8.0, angle), kMutedColour, 2.0f);
    }

    const double needleAngle = start + sweep * fraction;
    dl->AddLine(centre, pointOnCircle(centre, radius - 16.0, needleAngle), kTextColour, 3.0f);
    dl->AddCircleFilled(centre, 6.0f, kTextColour);

    char number[32];
    std::snprintf(number, sizeof(number), "%.0f", speedKmh);
    drawText(dl, ImVec2(centre.x - 28.0f, centre.y + 16.0f), kTextColour, number, 34.0f);
    drawText(dl, ImVec2(centre.x - 18.0f, centre.y + 54.0f), kMutedColour, "km/h", 14.0f);
    drawText(dl, ImVec2(centre.x - 4.0f, centre.y - 40.0f), kBlue, "D", 18.0f);
}

// Horizontal steering indicator: a marker moves from the centre towards the turned direction.
void drawSteeringBar(ImDrawList* dl, ImVec2 centre, float halfWidth, double steer) {
    dl->AddRectFilled(ImVec2(centre.x - halfWidth, centre.y - 5.0f), ImVec2(centre.x + halfWidth, centre.y + 5.0f), kGaugeTrack, 3.0f);
    dl->AddLine(ImVec2(centre.x, centre.y - 9.0f), ImVec2(centre.x, centre.y + 9.0f), kMutedColour, 2.0f);
    const float end = centre.x + static_cast<float>(steer) * halfWidth;
    dl->AddRectFilled(ImVec2(std::min(centre.x, end), centre.y - 5.0f), ImVec2(std::max(centre.x, end), centre.y + 5.0f), kBlue, 3.0f);
    drawText(dl, ImVec2(centre.x - 14.0f, centre.y + 12.0f), kMutedColour, "STEER");
}

// Lateral and longitudinal acceleration as a dot inside a circle, with 1 g marked.
void drawGMeter(ImDrawList* dl, ImVec2 centre, double radius, double lateral, double longitudinal) {
    dl->AddCircleFilled(centre, static_cast<float>(radius), kPanelColour, 48);
    dl->AddCircle(centre, static_cast<float>(radius), kMutedColour, 48, 1.5f);
    dl->AddCircle(centre, static_cast<float>(radius * 0.5), kGaugeTrack, 48, 1.0f);
    dl->AddLine(ImVec2(centre.x - static_cast<float>(radius), centre.y), ImVec2(centre.x + static_cast<float>(radius), centre.y), kGaugeTrack);
    dl->AddLine(ImVec2(centre.x, centre.y - static_cast<float>(radius)), ImVec2(centre.x, centre.y + static_cast<float>(radius)), kGaugeTrack);

    // Positive lateral is to the left, which is screen-left. Positive longitudinal is forward, which is screen-up.
    double gx = -lateral / kGravity;
    double gy = -longitudinal / kGravity;
    const double magnitude = std::sqrt(gx * gx + gy * gy);
    if (magnitude > 1.0) {
        gx /= magnitude;
        gy /= magnitude;
    }
    const ImVec2 dot(centre.x + static_cast<float>(gx * radius), centre.y + static_cast<float>(gy * radius));
    dl->AddCircleFilled(dot, 6.0f, kAmber);
    drawText(dl, ImVec2(centre.x - 20.0f, centre.y + static_cast<float>(radius) + 4.0f), kMutedColour, "G");
}

// Artificial horizon for roll and pitch. Roll > 0 leans right, so the horizon tilts the other way.
void drawAttitude(ImDrawList* dl, ImVec2 topLeft, float width, float height, double roll, double pitch) {
    const ImVec2 bottomRight(topLeft.x + width, topLeft.y + height);
    const ImVec2 centre(topLeft.x + 0.5f * width, topLeft.y + 0.5f * height);

    dl->PushClipRect(topLeft, bottomRight, true);
    dl->AddRectFilled(topLeft, bottomRight, IM_COL32(104, 160, 214, 255));

    // Horizon: nose-down pitch moves the horizon upwards on the screen.
    const double horizonOffset = 220.0 * pitch;
    const ImVec2 horizon(centre.x, centre.y - static_cast<float>(horizonOffset));
    const double tangentX = std::cos(roll);
    const double tangentY = -std::sin(roll);
    const double normalX = std::sin(roll);
    const double normalY = std::cos(roll);
    const double reach = 400.0;
    const ImVec2 groundCorners[4] = {
        ImVec2(horizon.x + static_cast<float>(tangentX * reach), horizon.y + static_cast<float>(tangentY * reach)),
        ImVec2(horizon.x - static_cast<float>(tangentX * reach), horizon.y - static_cast<float>(tangentY * reach)),
        ImVec2(horizon.x - static_cast<float>(tangentX * reach) + static_cast<float>(normalX * reach), horizon.y - static_cast<float>(tangentY * reach) + static_cast<float>(normalY * reach)),
        ImVec2(horizon.x + static_cast<float>(tangentX * reach) + static_cast<float>(normalX * reach), horizon.y + static_cast<float>(tangentY * reach) + static_cast<float>(normalY * reach)),
    };
    dl->AddConvexPolyFilled(groundCorners, 4, IM_COL32(120, 92, 60, 255));
    dl->PopClipRect();

    // Fixed aircraft symbol and border.
    dl->AddLine(ImVec2(centre.x - 30.0f, centre.y), ImVec2(centre.x - 10.0f, centre.y), kAmber, 3.0f);
    dl->AddLine(ImVec2(centre.x + 10.0f, centre.y), ImVec2(centre.x + 30.0f, centre.y), kAmber, 3.0f);
    dl->AddRect(topLeft, bottomRight, kMutedColour, 6.0f, 0, 1.5f);
}

// Potholes are purple and bumps and ripples are amber on the maps.
ImU32 featureColour(vehicle::RoadFeature::Kind kind) {
    if (kind == vehicle::RoadFeature::Kind::Pothole) {
        return IM_COL32(160, 90, 220, 255);
    }
    return IM_COL32(240, 190, 60, 255);
}

// The track point nearest to distance s along the track.
vehicle::TrackPoint pointAtDistance(const std::vector<vehicle::TrackPoint>& points, double s) {
    const auto it = std::lower_bound(points.begin(), points.end(), s,
                                     [](const vehicle::TrackPoint& p, double value) { return p.s < value; });
    if (it == points.end()) {
        return points.back();
    }
    return *it;
}

// Top-down minimap: the car is at the centre, pointing up. The track, the features ahead, and the path driven.
void drawMinimap(ImDrawList* dl, ImVec2 topLeft, float size, const game::Game& game) {
    const ImVec2 bottomRight(topLeft.x + size, topLeft.y + size);
    const ImVec2 centre(topLeft.x + 0.5f * size, topLeft.y + 0.6f * size);
    const double scale = 4.0;  // pixels per metre

    dl->PushClipRect(topLeft, bottomRight, true);
    dl->AddRectFilled(topLeft, bottomRight, IM_COL32(20, 26, 36, 220), 8.0f);

    const vehicle::VehicleState& state = game.model().state();
    const vehicle::Road& road = game.model().road();
    const double heading = state.euler.z;
    const Vec3 forward{std::cos(heading), std::sin(heading), 0.0};
    const Vec3 left{-std::sin(heading), std::cos(heading), 0.0};

    // Maps a world point to the minimap: forward is up, left is left.
    auto toMap = [&](const Vec3& p) {
        const Vec3 d = p - state.position;
        return ImVec2(centre.x - static_cast<float>(vehicle::dot(d, left) * scale),
                      centre.y - static_cast<float>(vehicle::dot(d, forward) * scale));
    };

    const vehicle::RoadProjection here = road.project(state.position.x, state.position.y);
    const auto& points = road.points();

    // The track ahead and behind, as a band.
    std::vector<ImVec2> trackLine;
    for (const vehicle::TrackPoint& p : points) {
        if (p.s < here.s - 60.0 || p.s > here.s + 120.0) {
            continue;
        }
        trackLine.push_back(toMap(Vec3{p.x, p.y, 0.0}));
    }
    if (trackLine.size() > 1) {
        dl->AddPolyline(trackLine.data(), static_cast<int>(trackLine.size()), IM_COL32(120, 124, 134, 255), ImDrawFlags_None, 9.0f);
    }

    // Features: bumps and potholes along the track.
    for (const vehicle::RoadFeature& f : road.features()) {
        if (f.startS + f.length < here.s - 60.0 || f.startS > here.s + 120.0) {
            continue;
        }
        const ImU32 colour = featureColour(f.kind);
        const vehicle::TrackPoint a = pointAtDistance(points, f.startS);
        const vehicle::TrackPoint b = pointAtDistance(points, f.startS + f.length);
        dl->AddLine(toMap(Vec3{a.x, a.y, 0.0}), toMap(Vec3{b.x, b.y, 0.0}), colour, 3.0f);
    }

    // The path driven.
    std::vector<ImVec2> path;
    for (const Vec3& p : game.trail()) {
        path.push_back(toMap(p));
    }
    if (path.size() > 1) {
        dl->AddPolyline(path.data(), static_cast<int>(path.size()), kBlue, ImDrawFlags_None, 2.0f);
    }

    // The car: a triangle pointing up.
    const ImVec2 nose(centre.x, centre.y - 9.0f);
    const ImVec2 rearLeft(centre.x - 6.0f, centre.y + 7.0f);
    const ImVec2 rearRight(centre.x + 6.0f, centre.y + 7.0f);
    dl->AddTriangleFilled(nose, rearLeft, rearRight, kAmber);
    dl->PopClipRect();
    dl->AddRect(topLeft, bottomRight, kMutedColour, 8.0f, 0, 1.5f);
}

// The whole course, scaled to fit a rectangle, with the car and the progress marked. Toggled with M.
void drawTrackMap(ImDrawList* dl, ImVec2 topLeft, ImVec2 size, const game::Game& game) {
    const ImVec2 bottomRight(topLeft.x + size.x, topLeft.y + size.y);
    dl->AddRectFilled(topLeft, bottomRight, IM_COL32(12, 16, 24, 235), 10.0f);

    const auto& points = game.model().road().points();
    double minX = points.front().x;
    double maxX = minX;
    double minY = points.front().y;
    double maxY = minY;
    for (const vehicle::TrackPoint& p : points) {
        minX = std::min(minX, p.x);
        maxX = std::max(maxX, p.x);
        minY = std::min(minY, p.y);
        maxY = std::max(maxY, p.y);
    }
    const double margin = 30.0;
    const double spanX = std::max(1.0, maxX - minX + 2.0 * margin);
    const double spanY = std::max(1.0, maxY - minY + 2.0 * margin);
    const double scale = std::min(size.x / spanX, size.y / spanY);
    const double offsetX = topLeft.x + 0.5 * size.x - 0.5 * scale * (maxX + minX);
    const double offsetY = topLeft.y + 0.5 * size.y + 0.5 * scale * (maxY + minY);

    // World to map: x to the right, y up the screen.
    auto toScreen = [&](double x, double y) {
        return ImVec2(static_cast<float>(offsetX + scale * x), static_cast<float>(offsetY - scale * y));
    };

    std::vector<ImVec2> line;
    for (const vehicle::TrackPoint& p : points) {
        line.push_back(toScreen(p.x, p.y));
    }
    dl->AddPolyline(line.data(), static_cast<int>(line.size()), IM_COL32(150, 156, 168, 255), ImDrawFlags_None, 6.0f);
    dl->AddPolyline(line.data(), static_cast<int>(line.size()), IM_COL32(40, 44, 54, 255), ImDrawFlags_None, 3.0f);

    for (const vehicle::RoadFeature& f : game.model().road().features()) {
        const vehicle::TrackPoint a = pointAtDistance(points, f.startS);
        const ImU32 colour = featureColour(f.kind);
        dl->AddCircleFilled(toScreen(a.x, a.y), 3.0f, colour);
    }

    const auto& car = game.model().state().position;
    const ImVec2 carAt = toScreen(car.x, car.y);
    dl->AddCircleFilled(carAt, 6.0f, kAmber);
    dl->AddCircle(carAt, 9.0f, kTextColour, 16, 1.5f);

    drawText(dl, ImVec2(topLeft.x + 14.0f, topLeft.y + 10.0f), kTextColour, "TRACK MAP  (M to close)", 14.0f);
    char label[96];
    std::snprintf(label, sizeof(label), "%s  -  %.0f m", game::courseName(game.course()), game.model().road().length());
    drawText(dl, ImVec2(topLeft.x + 14.0f, bottomRight.y - 26.0f), kMutedColour, label, 13.0f);
    dl->AddRect(topLeft, bottomRight, kMutedColour, 10.0f, 0, 1.5f);
}

// Corner status: suspension compression and tyre load, with LIFT when a wheel is in the air.
void drawCornerStatus(ImDrawList* dl, ImVec2 topLeft, const vehicle::VehicleTelemetry& telemetry) {
    const char* names[4] = {"FL", "FR", "RL", "RR"};
    const double maxCompression = 0.12;
    const double maxLoad = 7000.0;
    for (int c = 0; c < 4; ++c) {
        const auto& corner = telemetry.corners[c];
        const float y = topLeft.y + 24.0f * c;
        drawText(dl, ImVec2(topLeft.x, y), kTextColour, names[c]);

        const float barWidth = 70.0f;
        const ImVec2 barStart(topLeft.x + 28.0f, y + 3.0f);
        const float suspensionFill = static_cast<float>(clampUnit(corner.suspensionCompression / maxCompression)) * barWidth;
        dl->AddRectFilled(barStart, ImVec2(barStart.x + barWidth, barStart.y + 10.0f), kGaugeTrack, 2.0f);
        dl->AddRectFilled(barStart, ImVec2(barStart.x + suspensionFill, barStart.y + 10.0f), kBlue, 2.0f);

        const ImVec2 loadStart(barStart.x + barWidth + 10.0f, y + 3.0f);
        const double loadFraction = corner.tyreNormalForce / maxLoad;
        const float loadFill = static_cast<float>(clampUnit(loadFraction)) * barWidth;
        dl->AddRectFilled(loadStart, ImVec2(loadStart.x + barWidth, loadStart.y + 10.0f), kGaugeTrack, 2.0f);
        dl->AddRectFilled(loadStart, ImVec2(loadStart.x + loadFill, loadStart.y + 10.0f), loadColour(clampUnit(loadFraction)), 2.0f);

        char slip[24];
        std::snprintf(slip, sizeof(slip), "%+.2f", corner.slipRatio);
        drawText(dl, ImVec2(loadStart.x + barWidth + 6.0f, y), kMutedColour, slip, 12.0f);
        if (!corner.inContact) {
            drawText(dl, ImVec2(loadStart.x + barWidth + 6.0f, y), kRed, "AIR", 13.0f);
        }
    }
}

}  // namespace

void drawHud(ImDrawList* dl, ImVec2 size, const game::Game& game, CameraMode camera, bool showMap) {
    const vehicle::VehicleTelemetry& t = game.model().telemetry();
    const driving::DriverControls& controls = game.controls();
    const double speedKmh = std::fabs(t.forwardSpeed) * 3.6;
    const float w = size.x;
    const float h = size.y;

    // Top centre: clock, distance and speed in one strip.
    const float stripWidth = 420.0f;
    drawPanel(dl, ImVec2(0.5f * w - 0.5f * stripWidth, 12.0f), ImVec2(0.5f * w + 0.5f * stripWidth, 52.0f));
    char strip[128];
    const double seconds = game.elapsedSeconds();
    std::snprintf(strip, sizeof(strip), "TIME %02d:%04.1f    DISTANCE %.2f km    TRACK %3.0f%%",
                  static_cast<int>(seconds / 60.0), std::fmod(seconds, 60.0), game.distanceMetres() / 1000.0,
                  100.0 * game.progress());
    drawText(dl, ImVec2(0.5f * w - 0.5f * stripWidth + 16.0f, 24.0f), kTextColour, strip);

    // Gear and engine speed, under the speed dial.
    char gearText[48];
    if (t.engineRpm > 0.0) {
        std::snprintf(gearText, sizeof(gearText), "GEAR %d   %4.0f rpm", t.gear, t.engineRpm);
    } else {
        std::snprintf(gearText, sizeof(gearText), "GEAR %d", t.gear);
    }
    drawText(dl, ImVec2(w - 225.0f, h - 46.0f), kTextColour, gearText, 13.0f);

    // Bottom centre: speed dial.
    const ImVec2 dialCentre(w - 150.0f, h - 125.0f);
    drawPanel(dl, ImVec2(dialCentre.x - 120.0f, dialCentre.y - 108.0f), ImVec2(dialCentre.x + 120.0f, dialCentre.y + 82.0f));
    drawSpeedometer(dl, dialCentre, 92.0, speedKmh);

    // Bottom left: pedals and steering.
    drawPanel(dl, ImVec2(20.0f, h - 150.0f), ImVec2(230.0f, h - 20.0f));
    drawVerticalBar(dl, ImVec2(40.0f, h - 136.0f), 22.0f, 90.0f, controls.input().throttle, kGreen, "GAS");
    drawVerticalBar(dl, ImVec2(80.0f, h - 136.0f), 22.0f, 90.0f, controls.input().brake, kRed, "BRK");
    drawSteeringBar(dl, ImVec2(180.0f, h - 88.0f), 40.0f, controls.input().steer);

    // Bottom right: G-meter.
    const ImVec2 gCentre(w - 395.0f, h - 92.0f);
    drawPanel(dl, ImVec2(gCentre.x - 80.0f, gCentre.y - 80.0f), ImVec2(gCentre.x + 80.0f, gCentre.y + 80.0f));
    drawGMeter(dl, gCentre, 60.0, t.lateralAccel, t.longitudinalAccel);

    // Top left: attitude and minimap.
    drawPanel(dl, ImVec2(12.0f, 12.0f), ImVec2(192.0f, 196.0f));
    drawAttitude(dl, ImVec2(20.0f, 20.0f), 164.0f, 120.0f, t.roll, t.pitch);
    char attitude[160];
    std::snprintf(attitude, sizeof(attitude), "roll %+.1f  pitch %+.1f deg", t.roll * 180.0 / kPi, t.pitch * 180.0 / kPi);
    drawText(dl, ImVec2(20.0f, 146.0f), kMutedColour, attitude, 12.0f);
    char heading[64];
    std::snprintf(heading, sizeof(heading), "yaw rate %+.2f rad/s", t.yawRate);
    drawText(dl, ImVec2(20.0f, 166.0f), kMutedColour, heading, 12.0f);

    drawMinimap(dl, ImVec2(w - 210.0f, 12.0f), 198.0f, game);
    char cameraLabel[64];
    std::snprintf(cameraLabel, sizeof(cameraLabel), "CAMERA  %s", cameraName(camera));
    drawText(dl, ImVec2(w - 210.0f, 216.0f), kMutedColour, cameraLabel, 13.0f);

    // Top right: per-corner status.
    drawPanel(dl, ImVec2(w - 240.0f, 242.0f), ImVec2(w - 12.0f, 350.0f));
    drawCornerStatus(dl, ImVec2(w - 230.0f, 252.0f), t);

    // Bottom centre-left: key help.
    drawText(dl, ImVec2(20.0f, h - 176.0f), kMutedColour, "W/Up throttle   S/Down brake   A/D or Left/Right steer   R reset   Esc setup", 13.0f);
    drawText(dl, ImVec2(20.0f, h - 196.0f), kMutedColour, "Cameras: 1 chase   2 left side   3 right side   4 top down   5 cabin   6 orbit (drag, wheel)   C next   M track map", 13.0f);

    if (showMap) {
        const float mapW = std::min(860.0f, w - 80.0f);
        const float mapH = std::min(560.0f, h - 120.0f);
        drawTrackMap(dl, ImVec2(0.5f * w - 0.5f * mapW, 0.5f * h - 0.5f * mapH), ImVec2(mapW, mapH), game);
    }

    if (game.paused()) {
        drawText(dl, ImVec2(0.5f * w - 40.0f, 60.0f), kAmber, "PAUSED", 22.0f);
    }
    if (!game.lastError().empty()) {
        drawText(dl, ImVec2(0.5f * w - 240.0f, 92.0f), kRed, game.lastError().c_str(), 14.0f);
    }
}

}  // namespace ui
