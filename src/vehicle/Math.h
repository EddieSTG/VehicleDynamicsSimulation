#pragma once

#include <array>
#include <cmath>

namespace vehicle {

// Plain three-component vector.
//
// Frames used throughout:
//   World: x forward (initial heading), y to the left, z up. Ground is at z = 0 by default.
//   Body:  x forward, y to the left, z up, attached to the chassis centre of gravity.
struct Vec3 {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

inline Vec3 operator+(const Vec3& a, const Vec3& b) {
    return Vec3{a.x + b.x, a.y + b.y, a.z + b.z};
}

inline Vec3 operator-(const Vec3& a, const Vec3& b) {
    return Vec3{a.x - b.x, a.y - b.y, a.z - b.z};
}

inline Vec3 operator*(double scale, const Vec3& v) {
    return Vec3{scale * v.x, scale * v.y, scale * v.z};
}

inline double dot(const Vec3& a, const Vec3& b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

inline double norm(const Vec3& a) {
    return std::sqrt(dot(a, a));
}

inline Vec3 cross(const Vec3& a, const Vec3& b) {
    return Vec3{a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

// Body-to-world rotation matrix, stored by rows: world = R · body.
struct Mat3 {
    Vec3 row0;
    Vec3 row1;
    Vec3 row2;
};

// Rotation from Z-Y-X Euler angles: R = Rz(yaw) · Ry(pitch) · Rx(roll).
//   roll  > 0: the car leans to the RIGHT (right side goes down).
//   pitch > 0: the nose points DOWN (braking gives positive pitch).
//   yaw   > 0: the car turns to the LEFT (counter-clockwise seen from above).
Mat3 rotationFromEuler(double roll, double pitch, double yaw);

// world = R · v
Vec3 rotate(const Mat3& r, const Vec3& v);

// body = Rᵀ · v
Vec3 rotateTransposed(const Mat3& r, const Vec3& v);

using Matrix3 = std::array<std::array<double, 3>, 3>;

// Solves A · x = b for a 3×3 system by Cramer's rule. Throws std::runtime_error if A is singular.
std::array<double, 3> solve3x3(const Matrix3& a, const std::array<double, 3>& b);

}  // namespace vehicle
