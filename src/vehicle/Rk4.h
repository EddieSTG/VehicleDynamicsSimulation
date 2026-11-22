#pragma once

#include <array>
#include <cstddef>

namespace vehicle {

// One classical fourth-order Runge-Kutta step for y' = f(t, y).
//
// The derivative is evaluated four times per step: at the start, twice at the midpoint with
// two different slopes, and once at the end. The result is weighted 1 : 2 : 2 : 1.
template <std::size_t N, typename Derivative>
std::array<double, N> rk4Step(const Derivative& f, double t, double h, const std::array<double, N>& y) {
    using State = std::array<double, N>;

    const State k1 = f(t, y);

    State midpoint{};
    for (std::size_t i = 0; i < N; ++i) {
        midpoint[i] = y[i] + 0.5 * h * k1[i];
    }
    const State k2 = f(t + 0.5 * h, midpoint);

    for (std::size_t i = 0; i < N; ++i) {
        midpoint[i] = y[i] + 0.5 * h * k2[i];
    }
    const State k3 = f(t + 0.5 * h, midpoint);

    State endpoint{};
    for (std::size_t i = 0; i < N; ++i) {
        endpoint[i] = y[i] + h * k3[i];
    }
    const State k4 = f(t + h, endpoint);

    State next{};
    for (std::size_t i = 0; i < N; ++i) {
        next[i] = y[i] + (h / 6.0) * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]);
    }
    return next;
}

}  // namespace vehicle
