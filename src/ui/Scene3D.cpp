#include "ui/Scene3D.h"

#include <algorithm>
#include <cmath>
#include <vector>

#include "vehicle/Road.h"

namespace ui
{
    namespace
    {

        using vehicle::Mat3;
        using vehicle::Vec3;
        using vehicle::VehicleModel;
        using vehicle::VehicleState;

        constexpr double kPi = 3.14159265358979323846;
        constexpr double kWheelRadius = 0.31;
        constexpr double kTileSize = 8.0;      // ground tile size [m]
        constexpr double kGroundRange = 110.0; // how far the ground is drawn from the car [m]
        constexpr double kRoadBehind = 60.0;   // road drawn behind the car [m]
        constexpr double kRoadAhead = 200.0;   // road drawn ahead of the car [m]

        const char *kCameraNames[kCameraModeCount] = {"Chase", "Side (left)", "Side (right)", "Top down", "Cabin", "Orbit"};

        struct Camera
        {
            Vec3 position;
            Vec3 forward;
            Vec3 right;
            Vec3 up;
            double focal = 500.0;
            double centreX = 0.0;
            double centreY = 0.0;
            double nearPlane = 0.5;
        };

        struct Face
        {
            std::vector<Vec3> corners;
            ImU32 colour = 0;
        };

        struct ProjectedFace
        {
            std::vector<ImVec2> points;
            double depth = 0.0;
            ImU32 colour = 0;
        };

        Vec3 unitVector(const Vec3 &v)
        {
            const double length = vehicle::norm(v);
            if (length < 1e-12)
            {
                return Vec3{1.0, 0.0, 0.0};
            }
            return (1.0 / length) * v;
        }

        // A camera that looks from `eye` towards `target`. `upHint` decides which way is up on screen.
        Camera lookAt(const Vec3 &eye, const Vec3 &target, const Vec3 &upHint, ImVec2 origin, ImVec2 size, double focalScale)
        {
            Camera cam;
            cam.position = eye;
            cam.forward = unitVector(target - eye);
            cam.right = unitVector(vehicle::cross(cam.forward, upHint));
            cam.up = vehicle::cross(cam.right, cam.forward);
            cam.focal = focalScale * size.y;
            cam.centreX = origin.x + 0.5 * size.x;
            cam.centreY = origin.y + 0.5 * size.y;
            return cam;
        }

        // Builds the camera for the chosen mode. The car's pose defines the reference frame.
        Camera buildCamera(CameraMode mode, const VehicleModel &car, const OrbitView &orbit, ImVec2 origin, ImVec2 size)
        {
            const VehicleState &s = car.state();
            const Vec3 heading{std::cos(s.euler.z), std::sin(s.euler.z), 0.0};
            const Vec3 left{-std::sin(s.euler.z), std::cos(s.euler.z), 0.0};
            const Vec3 up{0.0, 0.0, 1.0};
            const Mat3 r = vehicle::rotationFromEuler(s.euler.x, s.euler.y, s.euler.z);

            Camera cam;
            if (mode == CameraMode::Chase)
            {
                cam = lookAt(s.position - 11.0 * heading + Vec3{0.0, 0.0, 4.2}, s.position + Vec3{0.0, 0.0, 0.7} + 8.0 * heading,
                             up, origin, size, 0.95);
            }
            else if (mode == CameraMode::SideLeft)
            {
                cam = lookAt(s.position + 9.0 * left + Vec3{0.0, 0.0, 1.4}, s.position + Vec3{0.0, 0.0, 0.4}, up, origin, size, 0.95);
            }
            else if (mode == CameraMode::SideRight)
            {
                cam = lookAt(s.position - 9.0 * left + Vec3{0.0, 0.0, 1.4}, s.position + Vec3{0.0, 0.0, 0.4}, up, origin, size, 0.95);
            }
            else if (mode == CameraMode::TopDown)
            {
                // Looking straight down, with the car's heading pointing up the screen.
                cam = lookAt(s.position + Vec3{0.0, 0.0, 34.0}, s.position, heading, origin, size, 0.95);
            }
            else if (mode == CameraMode::Cabin)
            {
                // The driver's eyes: behind and above the front axle, looking along the car, with the car's roll and pitch.
                const Vec3 eye = s.position + vehicle::rotate(r, Vec3{0.35, 0.28, 0.72});
                const Vec3 forwardBody = vehicle::rotate(r, Vec3{1.0, 0.0, 0.0});
                const Vec3 roofBody = vehicle::rotate(r, up);
                cam = lookAt(eye, eye + forwardBody, roofBody, origin, size, 0.85);
                cam.nearPlane = 0.15;
            }
            else
            {
                // Orbit: around the car, at the chosen azimuth relative to its heading, elevation and distance.
                const double azimuth = s.euler.z + orbit.azimuth;
                const Vec3 target = s.position + Vec3{0.0, 0.0, 0.5};
                const Vec3 eye = target + orbit.distance * Vec3{std::cos(orbit.elevation) * std::cos(azimuth),
                                                                std::cos(orbit.elevation) * std::sin(azimuth),
                                                                std::sin(orbit.elevation)};
                cam = lookAt(eye, target, up, origin, size, 0.95);
            }
            return cam;
        }

        // Projects a world point. Returns false when the point is behind (or too close to) the camera.
        bool project(const Camera &cam, const Vec3 &point, ImVec2 &screen, double &depth)
        {
            const Vec3 relative = point - cam.position;
            depth = vehicle::dot(relative, cam.forward);
            if (depth < cam.nearPlane)
            {
                return false;
            }
            screen.x = static_cast<float>(cam.centreX + cam.focal * vehicle::dot(relative, cam.right) / depth);
            screen.y = static_cast<float>(cam.centreY - cam.focal * vehicle::dot(relative, cam.up) / depth);
            return true;
        }

        bool projectFace(const Camera &cam, const Face &face, ProjectedFace &out)
        {
            out.points.clear();
            double depthSum = 0.0;
            for (const Vec3 &corner : face.corners)
            {
                ImVec2 screen;
                double depth = 0.0;
                if (!project(cam, corner, screen, depth))
                {
                    return false; // any corner behind the camera: skip the whole face
                }
                out.points.push_back(screen);
                depthSum += depth;
            }
            out.depth = depthSum / static_cast<double>(face.corners.size());
            out.colour = face.colour;
            return true;
        }

        // Draws faces from the farthest to the nearest.
        void drawSortedFaces(ImDrawList *drawList, const Camera &cam, const std::vector<Face> &faces)
        {
            std::vector<ProjectedFace> projected;
            projected.reserve(faces.size());
            for (const Face &face : faces)
            {
                ProjectedFace pf;
                if (projectFace(cam, face, pf))
                {
                    projected.push_back(pf);
                }
            }
            std::sort(projected.begin(), projected.end(),
                      [](const ProjectedFace &a, const ProjectedFace &b)
                      { return a.depth > b.depth; });
            for (const ProjectedFace &pf : projected)
            {
                drawList->AddConvexPolyFilled(pf.points.data(), static_cast<int>(pf.points.size()), pf.colour);
            }
        }

        // Scales an RGB colour by a brightness factor.
        ImU32 shade(int red, int green, int blue, double brightness, int alpha = 255)
        {
            const double b = std::clamp(brightness, 0.0, 1.5);
            const int r = std::clamp(static_cast<int>(red * b), 0, 255);
            const int g = std::clamp(static_cast<int>(green * b), 0, 255);
            const int bl = std::clamp(static_cast<int>(blue * b), 0, 255);
            return IM_COL32(r, g, bl, alpha);
        }

        Vec3 lightDirection()
        {
            return unitVector(Vec3{0.35, 0.45, 0.82});
        }

        double faceBrightness(const Vec3 &normalWorld)
        {
            return 0.45 + 0.55 * std::max(0.0, vehicle::dot(normalWorld, lightDirection()));
        }

        // ---------------------------------------------------------------------------------------------
        // Ground and road.
        // ---------------------------------------------------------------------------------------------

        // Ground tiles around the car, except those over the track (the road is drawn there instead).
        void addGroundFaces(std::vector<Face> &faces, const VehicleModel &car)
        {
            const vehicle::Road &road = car.road();
            const Vec3 cg = car.state().position;
            const int firstColumn = static_cast<int>(std::floor((cg.x - kGroundRange) / kTileSize));
            const int lastColumn = static_cast<int>(std::floor((cg.x + kGroundRange) / kTileSize));
            const int firstRow = static_cast<int>(std::floor((cg.y - kGroundRange) / kTileSize));
            const int lastRow = static_cast<int>(std::floor((cg.y + kGroundRange) / kTileSize));

            for (int column = firstColumn; column < lastColumn; ++column)
            {
                for (int row = firstRow; row < lastRow; ++row)
                {
                    const double x = column * kTileSize;
                    const double y = row * kTileSize;
                    // Skip tiles whose centre lies over the track, so the road is not covered by grass.
                    const vehicle::RoadProjection here = road.project(x + 0.5 * kTileSize, y + 0.5 * kTileSize);
                    const bool alongTrack = here.s > -20.0 && here.s < road.length() + 20.0;
                    if (alongTrack && std::fabs(here.lateral) < road.halfWidth() + 0.6 * kTileSize)
                    {
                        continue;
                    }
                    Face face;
                    face.corners = {Vec3{x, y, 0.0}, Vec3{x + kTileSize, y, 0.0}, Vec3{x + kTileSize, y + kTileSize, 0.0}, Vec3{x, y + kTileSize, 0.0}};
                    const bool even = ((column + row) % 2) == 0;
                    double tone = 0.92;
                    if (even)
                    {
                        tone = 1.0;
                    }
                    face.colour = shade(88, 140, 78, tone);
                    faces.push_back(face);
                }
            }
        }

        // Index of the first centreline point at or beyond distance s.
        std::size_t indexAtOrAfter(const std::vector<vehicle::TrackPoint> &points, double s)
        {
            const auto it = std::lower_bound(points.begin(), points.end(), s,
                                             [](const vehicle::TrackPoint &p, double value)
                                             { return p.s < value; });
            if (it == points.end())
            {
                return points.size() - 1;
            }
            return static_cast<std::size_t>(it - points.begin());
        }

        // The road surface, in strips across the track, following the centreline from behind the car to ahead of it.
        // Edge lines and a dashed centre line are added on top.
        void addRoadFaces(std::vector<Face> &faces, const VehicleModel &car)
        {
            const vehicle::Road &road = car.road();
            const auto &points = road.points();
            const vehicle::RoadProjection here = road.project(car.state().position.x, car.state().position.y);
            const std::size_t first = indexAtOrAfter(points, here.s - kRoadBehind);
            const std::size_t last = indexAtOrAfter(points, here.s + kRoadAhead);
            const double halfWidth = road.halfWidth();
            const double bands[4] = {-halfWidth, -1.5, 1.5, halfWidth};

            for (std::size_t k = first; k + 1 <= last && k + 1 < points.size(); ++k)
            {
                const vehicle::TrackPoint &p0 = points[k];
                const vehicle::TrackPoint &p1 = points[k + 1];
                const double ds = p1.s - p0.s;
                if (ds <= 0.0)
                {
                    continue;
                }
                const Vec3 n0{-std::sin(p0.heading), std::cos(p0.heading), 0.0};
                const Vec3 n1{-std::sin(p1.heading), std::cos(p1.heading), 0.0};
                const Vec3 c0{p0.x, p0.y, 0.0};
                const Vec3 c1{p1.x, p1.y, 0.0};
                const double slope = (road.heightAt(p1.s, 0.0) - road.heightAt(p0.s, 0.0)) / ds;

                for (int band = 0; band < 3; ++band)
                {
                    const double l0 = bands[band];
                    const double l1 = bands[band + 1];
                    Face face;
                    face.corners = {
                        c0 + l0 * n0,
                        c0 + l1 * n0,
                        c1 + l1 * n1,
                        c1 + l0 * n1,
                    };
                    // Heights come from the road surface at each corner.
                    face.corners[0].z = road.heightAt(p0.s, l0);
                    face.corners[1].z = road.heightAt(p0.s, l1);
                    face.corners[2].z = road.heightAt(p1.s, l1);
                    face.corners[3].z = road.heightAt(p1.s, l0);
                    face.colour = shade(66, 68, 74, 1.0 + 0.8 * slope + 1.5 * face.corners[0].z);
                    faces.push_back(face);
                }

                // White edge lines just inside each edge of the road, raised slightly above the surface.
                for (int side = 0; side < 2; ++side)
                {
                    double outer = halfWidth;
                    double inner = halfWidth - 0.25;
                    if (side == 0)
                    {
                        outer = -halfWidth;
                        inner = -halfWidth + 0.25;
                    }
                    Face edge;
                    edge.corners = {c0 + outer * n0, c0 + inner * n0, c1 + inner * n1, c1 + outer * n1};
                    edge.corners[0].z = road.heightAt(p0.s, outer) + 0.004;
                    edge.corners[1].z = road.heightAt(p0.s, inner) + 0.004;
                    edge.corners[2].z = road.heightAt(p1.s, inner) + 0.004;
                    edge.corners[3].z = road.heightAt(p1.s, outer) + 0.004;
                    edge.colour = shade(235, 235, 225, 1.0);
                    faces.push_back(edge);
                }

                // Dashed centre line: every other 3 m.
                if (static_cast<int>(std::floor(p0.s / 3.0)) % 2 == 0)
                {
                    Face dash;
                    dash.corners = {c0 + (-0.12) * n0, c0 + 0.12 * n0, c1 + 0.12 * n1, c1 + (-0.12) * n1};
                    dash.corners[0].z = road.heightAt(p0.s, -0.12) + 0.006;
                    dash.corners[1].z = road.heightAt(p0.s, 0.12) + 0.006;
                    dash.corners[2].z = road.heightAt(p1.s, 0.12) + 0.006;
                    dash.corners[3].z = road.heightAt(p1.s, -0.12) + 0.006;
                    dash.colour = shade(240, 240, 232, 1.0);
                    faces.push_back(dash);
                }
            }
        }

        // ---------------------------------------------------------------------------------------------
        // Car.
        // ---------------------------------------------------------------------------------------------

        // Picks the high or low end of a box along one axis, for enumerating the box corners.
        double pickCoordinate(bool useHigh, double low, double high)
        {
            if (useHigh)
            {
                return high;
            }
            return low;
        }

        // A box in body coordinates, drawn with its faces shaded by their world normals.
        void addBox(std::vector<Face> &faces, const Mat3 &r, const Vec3 &centre, const Vec3 &low, const Vec3 &high,
                    int red, int green, int blue)
        {
            Vec3 corners[8];
            for (int i = 0; i < 8; ++i)
            {
                const Vec3 local{pickCoordinate((i & 1) != 0, low.x, high.x),
                                 pickCoordinate((i & 2) != 0, low.y, high.y),
                                 pickCoordinate((i & 4) != 0, low.z, high.z)};
                corners[i] = centre + vehicle::rotate(r, local);
            }

            struct QuadSpec
            {
                int a, b, c, d;
                Vec3 normal;
            };
            const QuadSpec quads[6] = {
                {0, 2, 6, 4, Vec3{-1, 0, 0}},
                {1, 5, 7, 3, Vec3{1, 0, 0}},
                {0, 4, 5, 1, Vec3{0, -1, 0}},
                {2, 3, 7, 6, Vec3{0, 1, 0}},
                {0, 1, 3, 2, Vec3{0, 0, -1}},
                {4, 6, 7, 5, Vec3{0, 0, 1}},
            };
            for (const QuadSpec &quad : quads)
            {
                Face face;
                face.corners = {corners[quad.a], corners[quad.b], corners[quad.c], corners[quad.d]};
                face.colour = shade(red, green, blue, faceBrightness(vehicle::rotate(r, quad.normal)));
                faces.push_back(face);
            }
        }

        // A tyre as a 16-sided disc in the plane of the wheel, turned by the steer angle.
        void addWheel(std::vector<Face> &faces, const Mat3 &r, const vehicle::CornerTelemetry &corner)
        {
            const Vec3 rolling = vehicle::rotate(r, Vec3{std::cos(corner.steerAngle), std::sin(corner.steerAngle), 0.0});
            const Vec3 up = vehicle::rotate(r, Vec3{0.0, 0.0, 1.0});
            const Vec3 centre{corner.attachment.x, corner.attachment.y, corner.wheelHeight};

            Face face;
            const int sides = 16;
            for (int i = 0; i < sides; ++i)
            {
                const double angle = 2.0 * kPi * i / sides;
                face.corners.push_back(centre + kWheelRadius * (std::cos(angle) * rolling + std::sin(angle) * up));
            }
            // A tyre that has left the road is shown in a different colour.
            if (corner.inContact)
            {
                face.colour = shade(38, 38, 42, 1.0);
            }
            else
            {
                face.colour = shade(120, 110, 60, 1.0);
            }
            faces.push_back(face);
        }

        // Spokes on each wheel, turning with the wheel's rotation, so spin is visible.
        void drawWheelSpokes(ImDrawList *drawList, const Camera &cam, const Mat3 &r, const VehicleModel &car)
        {
            for (int c = 0; c < 4; ++c)
            {
                const auto &corner = car.telemetry().corners[c];
                const double spin = car.state().wheelAngle[c];
                const Vec3 rolling = vehicle::rotate(r, Vec3{std::cos(corner.steerAngle), std::sin(corner.steerAngle), 0.0});
                const Vec3 up = vehicle::rotate(r, Vec3{0.0, 0.0, 1.0});
                const Vec3 centre{corner.attachment.x, corner.attachment.y, corner.wheelHeight};
                // The spokes are drawn on the outer face of the tyre, which faces the camera for most views.
                for (int spoke = 0; spoke < 8; ++spoke)
                {
                    const double angle = -spin + spoke * kPi / 4.0;
                    const Vec3 tip = centre + (0.8 * kWheelRadius) * (std::cos(angle) * rolling + std::sin(angle) * up);
                    const Vec3 hubPoint = centre + 0.2 * kWheelRadius * (std::cos(angle) * rolling + std::sin(angle) * up);
                    ImVec2 a;
                    ImVec2 b;
                    double depth = 0.0;
                    if (project(cam, hubPoint, a, depth) && project(cam, tip, b, depth))
                    {
                        drawList->AddLine(a, b, IM_COL32(200, 200, 210, 200), 2.0f);
                    }
                }
            }
        }

        // Shadows under the tyres, drawn after the ground and before the car.
        void drawShadows(ImDrawList *drawList, const Camera &cam, const VehicleModel &car)
        {
            for (const auto &corner : car.telemetry().corners)
            {
                const int sides = 18;
                std::vector<ImVec2> points;
                bool visible = true;
                for (int i = 0; i < sides; ++i)
                {
                    const double angle = 2.0 * kPi * i / sides;
                    const Vec3 p{corner.attachment.x + 0.45 * std::cos(angle), corner.attachment.y + 0.28 * std::sin(angle),
                                 corner.roadHeight + 0.01};
                    ImVec2 screen;
                    double depth = 0.0;
                    if (!project(cam, p, screen, depth))
                    {
                        visible = false;
                        break;
                    }
                    points.push_back(screen);
                }
                if (visible)
                {
                    drawList->AddConvexPolyFilled(points.data(), static_cast<int>(points.size()), IM_COL32(0, 0, 0, 90));
                }
            }
        }

        // Spring and damper between the attachment and the wheel.
        void drawSuspension(ImDrawList *drawList, const Camera &cam, const vehicle::CornerTelemetry &corner)
        {
            ImVec2 top;
            ImVec2 bottom;
            double depth = 0.0;
            const Vec3 wheelTop{corner.attachment.x, corner.attachment.y, corner.wheelHeight + kWheelRadius};
            if (!project(cam, corner.attachment, top, depth) || !project(cam, wheelTop, bottom, depth))
            {
                return;
            }
            const ImVec2 mid((top.x + bottom.x) * 0.5f, (top.y + bottom.y) * 0.5f);
            const ImU32 springColour = IM_COL32(230, 230, 240, 255);
            const ImU32 damperColour = IM_COL32(120, 220, 120, 255);
            drawList->AddLine(top, ImVec2(mid.x - 6.0f, mid.y - 8.0f), springColour, 2.0f);
            drawList->AddLine(ImVec2(mid.x - 6.0f, mid.y - 8.0f), ImVec2(mid.x + 6.0f, mid.y + 8.0f), springColour, 2.0f);
            drawList->AddLine(ImVec2(mid.x + 6.0f, mid.y + 8.0f), bottom, springColour, 2.0f);
            drawList->AddLine(ImVec2(top.x + 9.0f, top.y), ImVec2(bottom.x + 9.0f, bottom.y), damperColour, 3.0f);
        }

        // A sculpted body, built from a side profile (x forward, z up, in body coordinates) extruded across the car.
        // The glass sections of the cabin are a separate colour, and the lights are small quads on the nose and tail.
        void addSculptedBody(std::vector<Face> &faces, const VehicleModel &car, const Mat3 &r)
        {
            const Vec3 cg = car.state().position;
            const double halfWidth = 0.80;
            const bool braking = car.telemetry().braking;

            struct Point2
            {
                double x;
                double z;
                bool glass; // whether the segment from this point to the next is glass
            };
            // The outline runs from the tail, over the roof, to the nose (the top), then back along the underside.
            const Point2 top[] = {
                {-1.25, -0.20, false},
                {-1.15, -0.02, false},
                {-0.95, 0.05, false},
                {-0.60, 0.27, true},
                {-0.40, 0.72, true},
                {0.05, 0.72, true},
                {0.35, 0.40, true},
                {0.80, 0.33, false},
                {1.05, 0.18, false},
                {1.30, 0.02, false},
                {1.40, -0.10, false},
            };
            const int topCount = static_cast<int>(sizeof(top) / sizeof(top[0]));

            auto body = [&](double x, double y, double z)
            {
                return cg + vehicle::rotate(r, Vec3{x, y, z});
            };

            // Side panels, one each side, with the underside closing the outline.
            for (int side = -1; side <= 1; side += 2)
            {
                Face panel;
                for (int i = 0; i < topCount; ++i)
                {
                    panel.corners.push_back(body(top[i].x, side * halfWidth, top[i].z));
                }
                panel.corners.push_back(body(1.40, side * halfWidth, -0.30));
                panel.corners.push_back(body(-1.25, side * halfWidth, -0.30));
                panel.colour = shade(190, 30, 36, faceBrightness(vehicle::rotate(r, Vec3{0.0, static_cast<double>(side), 0.0})));
                faces.push_back(panel);
            }

            // Roof and bonnet: a strip across the width for each segment of the top outline.
            for (int i = 0; i + 1 < topCount; ++i)
            {
                Face strip;
                strip.corners = {body(top[i].x, -halfWidth, top[i].z), body(top[i].x, halfWidth, top[i].z),
                                 body(top[i + 1].x, halfWidth, top[i + 1].z), body(top[i + 1].x, -halfWidth, top[i + 1].z)};
                const Vec3 along{top[i + 1].x - top[i].x, 0.0, top[i + 1].z - top[i].z};
                const Vec3 normal = vehicle::rotate(r, Vec3{-along.z, 0.0, along.x});
                if (top[i].glass)
                {
                    strip.colour = shade(40, 70, 95, faceBrightness(normal));
                }
                else
                {
                    strip.colour = shade(200, 40, 40, faceBrightness(normal));
                }
                faces.push_back(strip);
            }

            // Nose: dark grille, with headlights (pop-up lamps in the 1993 car, drawn as lit panels).
            Face nose;
            nose.corners = {body(1.40, -halfWidth, -0.30), body(1.40, halfWidth, -0.30), body(1.40, halfWidth, -0.10), body(1.40, -halfWidth, -0.10)};
            nose.colour = shade(30, 30, 34, faceBrightness(vehicle::rotate(r, Vec3{1.0, 0.0, 0.0})));
            faces.push_back(nose);
            for (int side = -1; side <= 1; side += 2)
            {
                Face lamp;
                lamp.corners = {body(1.41, side * 0.50, 0.00), body(1.41, side * 0.72, 0.00), body(1.41, side * 0.72, 0.06), body(1.41, side * 0.50, 0.06)};
                lamp.colour = IM_COL32(255, 244, 200, 255);
                faces.push_back(lamp);
            }

            // Tail: rear panel with the tail lamps, brighter while the brakes are applied.
            Face tail;
            tail.corners = {body(-1.25, -halfWidth, -0.30), body(-1.25, halfWidth, -0.30), body(-1.25, halfWidth, -0.02), body(-1.25, -halfWidth, -0.02)};
            tail.colour = shade(170, 26, 30, faceBrightness(vehicle::rotate(r, Vec3{-1.0, 0.0, 0.0})));
            faces.push_back(tail);
            ImU32 tailLamp = IM_COL32(150, 14, 18, 255);
            if (braking)
            {
                tailLamp = IM_COL32(255, 60, 50, 255);
            }
            for (int side = -1; side <= 1; side += 2)
            {
                Face lamp;
                lamp.corners = {body(-1.26, side * 0.52, -0.18), body(-1.26, side * 0.78, -0.18), body(-1.26, side * 0.78, -0.08), body(-1.26, side * 0.52, -0.08)};
                lamp.colour = tailLamp;
                faces.push_back(lamp);
            }
        }

        void addCarFaces(std::vector<Face> &faces, const VehicleModel &car, const Mat3 &r)
        {
            const vehicle::VehicleParams &p = car.params();
            const Vec3 centreOfGravity = car.state().position;
            (void)p;
            (void)centreOfGravity;
            addSculptedBody(faces, car, r);
            for (int corner = 0; corner < 4; ++corner)
            {
                addWheel(faces, r, car.telemetry().corners[corner]);
            }
        }

        // Cabin view: a dashboard across the bottom and a steering wheel that turns with the steer angle.
        void drawCabinOverlay(ImDrawList *dl, ImVec2 origin, ImVec2 size, const VehicleModel &car)
        {
            const float w = size.x;
            const float h = size.y;
            const ImU32 dashColour = IM_COL32(28, 30, 36, 255);
            const ImVec2 dashTop(origin.x + 0.12f * w, origin.y + 0.78f * h);
            const ImVec2 dashBottom(origin.x + 0.88f * w, origin.y + h);
            dl->AddRectFilled(dashTop, dashBottom, dashColour, 40.0f);
            dl->AddRectFilled(ImVec2(origin.x + 0.2f * w, origin.y + 0.8f * h), ImVec2(origin.x + 0.8f * w, origin.y + 0.84f * h),
                              IM_COL32(50, 56, 66, 255), 6.0f);

            // Steering wheel, seen from the driver's seat, turned by the steer angle of the front wheels.
            const ImVec2 wheelCentre(origin.x + 0.5f * w - 0.12f * w, origin.y + 0.95f * h);
            const float radius = 0.13f * h;
            const double turn = car.telemetry().corners[0].steerAngle * 2.5;
            dl->AddCircle(wheelCentre, radius, IM_COL32(15, 15, 18, 255), 48, 14.0f);
            for (int spoke = 0; spoke < 3; ++spoke)
            {
                const double angle = turn + spoke * 2.0 * kPi / 3.0;
                dl->AddLine(wheelCentre, ImVec2(wheelCentre.x + static_cast<float>(std::cos(angle)) * radius * 0.85f, wheelCentre.y + static_cast<float>(std::sin(angle)) * radius * 0.85f),
                            IM_COL32(15, 15, 18, 255), 8.0f);
            }
            dl->AddCircleFilled(wheelCentre, 0.09f * h * 0.4f, IM_COL32(60, 62, 70, 255));
        }

    } // namespace

    const char *cameraName(CameraMode mode)
    {
        return kCameraNames[static_cast<int>(mode)];
    }

    void drawWorld(ImDrawList *drawList, ImVec2 origin, ImVec2 size, const VehicleModel &car,
                   CameraMode mode, const OrbitView &orbit)
    {
        const VehicleState &state = car.state();
        const Mat3 r = vehicle::rotationFromEuler(state.euler.x, state.euler.y, state.euler.z);
        const Camera cam = buildCamera(mode, car, orbit, origin, size);

        // Sky and distant ground.
        const float horizonY = static_cast<float>(cam.centreY - 0.1 * cam.focal);
        drawList->AddRectFilledMultiColor(origin, ImVec2(origin.x + size.x, horizonY),
                                          IM_COL32(104, 160, 214, 255), IM_COL32(104, 160, 214, 255),
                                          IM_COL32(190, 220, 240, 255), IM_COL32(190, 220, 240, 255));
        drawList->AddRectFilled(ImVec2(origin.x, horizonY), ImVec2(origin.x + size.x, origin.y + size.y),
                                IM_COL32(70, 110, 66, 255));

        // Ground and road, sorted together.
        std::vector<Face> world;
        addGroundFaces(world, car);
        addRoadFaces(world, car);
        drawSortedFaces(drawList, cam, world);

        if (mode != CameraMode::Cabin)
        {
            drawShadows(drawList, cam, car);
            std::vector<Face> carFaces;
            addCarFaces(carFaces, car, r);
            drawSortedFaces(drawList, cam, carFaces);
            drawWheelSpokes(drawList, cam, r, car);
            for (const auto &corner : car.telemetry().corners)
            {
                drawSuspension(drawList, cam, corner);
            }
        }
        else
        {
            drawCabinOverlay(drawList, origin, size, car);
        }
    }

} // namespace ui
