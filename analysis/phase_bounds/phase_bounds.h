#pragma once
// Two periodic phase differences measured in cycles. Pure analysis, no device I/O.
#include <algorithm>
#include <cmath>

namespace phase_bounds {
struct Vec {
    double x, y;
    Vec operator+(Vec b) const { return {x + b.x, y + b.y}; }
    Vec operator-(Vec b) const { return {x - b.x, y - b.y}; }
    Vec operator*(double n) const { return {x * n, y * n}; }
};
inline double dot(Vec a, Vec b) { return a.x * b.x + a.y * b.y; }
inline double length(Vec a) { return std::hypot(a.x, a.y); }
inline bool finite(Vec p) { return std::isfinite(p.x) && std::isfinite(p.y); }
inline double wrap(double u) { return u - std::floor(u + 0.5); }
struct Basis {
    Vec a, b;   // gradients, cycles per unit of distance
    Vec project(Vec v) const { return {dot(a, v), dot(b, v)}; }
    double det() const { return a.x * b.y - a.y * b.x; }
    Vec invert(Vec q) const {
        return {(b.y * q.x - a.y * q.y) / det(),
                (a.x * q.y - b.x * q.x) / det()};
    }
};

enum class State { invalid, broad, impossible, ambiguous, unique };
struct Result {
    State state;
    Vec motion{0., 0.};  // only for unique, at the centre of its phase error box
    int count = 0;       // feasible winding pairs when the search was performed
};

inline double edge_distance(Vec v, Vec w) {
    const Vec d = w - v;
    const double s = dot(d, d);
    return length(v + d * (s > 0. ? std::clamp(-dot(v, d)/s, 0., 1.) : 0.));
}

// Shortest distance from the origin to the inverse image of a phase error box.
// The inverse is linear, so this is the distance to a filled parallelogram.
inline double distance_to_cell(Basis basis, Vec q, double error) {
    if (error == 0.) return length(basis.invert(q));
    if (std::abs(q.x) <= error && std::abs(q.y) <= error) return 0.;
    const Vec v = basis.invert(q);
    const Vec a = basis.invert({error, 0.}), b = basis.invert({0., error});
    return std::min({edge_distance(v+a+b, v+a-b), edge_distance(v-a+b, v-a-b),
                     edge_distance(v+a+b, v-a+b), edge_distance(v+a-b, v-a-b)});
}

// Distances use one consistent unit. prediction and radius describe an independent
// prior disk. error bounds EACH measured change in cycles, including both exposures.
inline Result decode(Basis basis, Vec measured, Vec prediction, double radius, double error) {
    const double na = length(basis.a), nb = length(basis.b);
    if (!finite(measured) || !finite(prediction) || !std::isfinite(radius) ||
        !std::isfinite(error) || radius < 0. || error < 0. ||
        !(na > 0. && nb > 0.) || !std::isfinite(na * nb) ||
        !(std::abs(basis.det()) > 1e-6 * na * nb))
        return {State::invalid};
    const Vec delta = measured - basis.project(prediction);
    if (!finite(delta)) return {State::invalid};
    // Residuals are centred in [-0.5,0.5). A winding outside the adjacent
    // cells requires a projected residual of at least 1.5 cycles.
    if (radius * std::max(na, nb) + error >= 1.5 - 1e-12)
        return {State::broad};
    const Vec base{wrap(delta.x), wrap(delta.y)};
    int n = 0;
    Vec best{};
    for (int i = -1; i <= 1; ++i) {
        for (int j = -1; j <= 1; ++j) {
            const Vec q{base.x + i, base.y + j};
            const double d = distance_to_cell(basis, q, error);
            if (!std::isfinite(d)) return {State::invalid};
            if (d <= radius + 1e-11 * std::max(1., radius)) {
                ++n;
                best = prediction + basis.invert(q);
            }
        }
    }
    if (!n) return {State::impossible};
    if (n > 1) return {State::ambiguous, {}, n};
    return {State::unique, best, 1};
}
}
