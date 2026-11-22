#include "vehicle/Math.h"

#include <stdexcept>

namespace vehicle
{
    namespace
    {

        double determinant3(const Matrix3 &m)
        {
            const double minor0 = m[1][1] * m[2][2] - m[1][2] * m[2][1];
            const double minor1 = m[1][0] * m[2][2] - m[1][2] * m[2][0];
            const double minor2 = m[1][0] * m[2][1] - m[1][1] * m[2][0];
            return m[0][0] * minor0 - m[0][1] * minor1 + m[0][2] * minor2;
        }

    } // namespace

    Mat3 rotationFromEuler(double roll, double pitch, double yaw)
    {
        const double cr = std::cos(roll);
        const double sr = std::sin(roll);
        const double cp = std::cos(pitch);
        const double sp = std::sin(pitch);
        const double cy = std::cos(yaw);
        const double sy = std::sin(yaw);

        Mat3 r;
        r.row0 = Vec3{cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr};
        r.row1 = Vec3{sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr};
        r.row2 = Vec3{-sp, cp * sr, cp * cr};
        return r;
    }

    Vec3 rotate(const Mat3 &r, const Vec3 &v)
    {
        return Vec3{dot(r.row0, v), dot(r.row1, v), dot(r.row2, v)};
    }

    Vec3 rotateTransposed(const Mat3 &r, const Vec3 &v)
    {
        // (Rᵀ v)_j = Σ_i R_ij v_i, so each output component sums down one column of R.
        return Vec3{
            r.row0.x * v.x + r.row1.x * v.y + r.row2.x * v.z,
            r.row0.y * v.x + r.row1.y * v.y + r.row2.y * v.z,
            r.row0.z * v.x + r.row1.z * v.y + r.row2.z * v.z,
        };
    }

    std::array<double, 3> solve3x3(const Matrix3 &a, const std::array<double, 3> &b)
    {
        const double determinant = determinant3(a);
        if (std::fabs(determinant) < 1e-300)
        {
            throw std::runtime_error("solve3x3: singular matrix");
        }

        std::array<double, 3> solution{};
        for (int column = 0; column < 3; ++column)
        {
            Matrix3 replaced = a;
            for (int row = 0; row < 3; ++row)
            {
                replaced[row][column] = b[row];
            }
            solution[column] = determinant3(replaced) / determinant;
        }
        return solution;
    }

} // namespace vehicle
