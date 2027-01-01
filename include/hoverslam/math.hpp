#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace hoverslam {

inline constexpr double kPi = 3.14159265358979323846;
inline constexpr double kG0 = 9.80665;
inline constexpr double kDeg2Rad = kPi / 180.0;
inline constexpr double kRad2Deg = 180.0 / kPi;

[[nodiscard]] constexpr double clamp(double x, double lo, double hi) noexcept {
    return (x < lo) ? lo : ((x > hi) ? hi : x);
}

[[nodiscard]] constexpr double lerp(double a, double b, double t) noexcept {
    return a + (b - a) * t;
}

// ============================================================================
// Fixed-size stack-allocated 3D vector (zero heap allocations)
// ============================================================================
struct Vec3 {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    constexpr Vec3() noexcept = default;
    constexpr Vec3(double x_, double y_, double z_) noexcept : x(x_), y(y_), z(z_) {}

    [[nodiscard]] constexpr Vec3 operator+(const Vec3& o) const noexcept {
        return {x + o.x, y + o.y, z + o.z};
    }
    [[nodiscard]] constexpr Vec3 operator-(const Vec3& o) const noexcept {
        return {x - o.x, y - o.y, z - o.z};
    }
    [[nodiscard]] constexpr Vec3 operator-() const noexcept { return {-x, -y, -z}; }
    [[nodiscard]] constexpr Vec3 operator*(double s) const noexcept {
        return {x * s, y * s, z * s};
    }
    [[nodiscard]] constexpr Vec3 operator/(double s) const noexcept {
        const double inv = 1.0 / s;
        return {x * inv, y * inv, z * inv};
    }
    constexpr Vec3& operator+=(const Vec3& o) noexcept {
        x += o.x; y += o.y; z += o.z;
        return *this;
    }
    constexpr Vec3& operator-=(const Vec3& o) noexcept {
        x -= o.x; y -= o.y; z -= o.z;
        return *this;
    }
    constexpr Vec3& operator*=(double s) noexcept {
        x *= s; y *= s; z *= s;
        return *this;
    }

    [[nodiscard]] constexpr double dot(const Vec3& o) const noexcept {
        return x * o.x + y * o.y + z * o.z;
    }
    [[nodiscard]] constexpr Vec3 cross(const Vec3& o) const noexcept {
        return {
            y * o.z - z * o.y,
            z * o.x - x * o.z,
            x * o.y - y * o.x
        };
    }
    [[nodiscard]] constexpr double norm_sq() const noexcept { return dot(*this); }
    [[nodiscard]] double norm() const noexcept { return std::sqrt(norm_sq()); }
    [[nodiscard]] Vec3 normalized() const noexcept {
        const double n = norm();
        return (n > 1e-12) ? (*this / n) : Vec3{0.0, 0.0, 0.0};
    }
    [[nodiscard]] constexpr double& operator[](std::size_t i) noexcept {
        return (i == 0) ? x : ((i == 1) ? y : z);
    }
    [[nodiscard]] constexpr double operator[](std::size_t i) const noexcept {
        return (i == 0) ? x : ((i == 1) ? y : z);
    }
};

[[nodiscard]] constexpr Vec3 operator*(double s, const Vec3& v) noexcept { return v * s; }

// ============================================================================
// Stack-allocated fixed-size matrix Mat<R, C> (row-major, zero heap allocs)
// ============================================================================
template <std::size_t R, std::size_t C>
struct Mat {
    std::array<double, R * C> data{};

    constexpr double& operator()(std::size_t r, std::size_t c) noexcept {
        return data[r * C + c];
    }
    constexpr double operator()(std::size_t r, std::size_t c) const noexcept {
        return data[r * C + c];
    }

    static constexpr Mat zero() noexcept { return Mat{}; }

    static constexpr Mat identity() noexcept {
        static_assert(R == C, "identity() requires square matrix");
        Mat m{};
        for (std::size_t i = 0; i < R; ++i) m(i, i) = 1.0;
        return m;
    }

    constexpr void fill(double v) noexcept {
        for (auto& d : data) d = v;
    }

    constexpr Mat operator+(const Mat& o) const noexcept {
        Mat out{};
        for (std::size_t i = 0; i < R * C; ++i) out.data[i] = data[i] + o.data[i];
        return out;
    }
    constexpr Mat operator-(const Mat& o) const noexcept {
        Mat out{};
        for (std::size_t i = 0; i < R * C; ++i) out.data[i] = data[i] - o.data[i];
        return out;
    }
    constexpr Mat operator*(double s) const noexcept {
        Mat out{};
        for (std::size_t i = 0; i < R * C; ++i) out.data[i] = data[i] * s;
        return out;
    }
    constexpr Mat& operator+=(const Mat& o) noexcept {
        for (std::size_t i = 0; i < R * C; ++i) data[i] += o.data[i];
        return *this;
    }

    constexpr Mat<C, R> transpose() const noexcept {
        Mat<C, R> out{};
        for (std::size_t r = 0; r < R; ++r) {
            for (std::size_t c = 0; c < C; ++c) {
                out(c, r) = (*this)(r, c);
            }
        }
        return out;
    }

    [[nodiscard]] constexpr double trace() const noexcept {
        static_assert(R == C, "trace() requires square matrix");
        double s = 0.0;
        for (std::size_t i = 0; i < R; ++i) s += (*this)(i, i);
        return s;
    }

    [[nodiscard]] double frobenius_norm() const noexcept {
        double s = 0.0;
        for (double v : data) s += v * v;
        return std::sqrt(s);
    }

    void add_block3(std::size_t r0, std::size_t c0, const Mat<3, 3>& b) noexcept {
        for (std::size_t r = 0; r < 3; ++r) {
            for (std::size_t c = 0; c < 3; ++c) {
                (*this)(r0 + r, c0 + c) += b(r, c);
            }
        }
    }

    void set_block3(std::size_t r0, std::size_t c0, const Mat<3, 3>& b) noexcept {
        for (std::size_t r = 0; r < 3; ++r) {
            for (std::size_t c = 0; c < 3; ++c) {
                (*this)(r0 + r, c0 + c) = b(r, c);
            }
        }
    }

    void symmetrize() noexcept {
        static_assert(R == C, "symmetrize() requires square matrix");
        for (std::size_t r = 0; r < R; ++r) {
            for (std::size_t c = r + 1; c < C; ++c) {
                const double avg = 0.5 * ((*this)(r, c) + (*this)(c, r));
                (*this)(r, c) = avg;
                (*this)(c, r) = avg;
            }
        }
    }
};

using Mat3 = Mat<3, 3>;

template <std::size_t R, std::size_t K, std::size_t C>
[[nodiscard]] constexpr Mat<R, C> mat_mul(const Mat<R, K>& a, const Mat<K, C>& b) noexcept {
    Mat<R, C> out{};
    for (std::size_t r = 0; r < R; ++r) {
        for (std::size_t k = 0; k < K; ++k) {
            const double ark = a(r, k);
            if (ark == 0.0) continue;
            for (std::size_t c = 0; c < C; ++c) {
                out(r, c) += ark * b(k, c);
            }
        }
    }
    return out;
}

template <std::size_t R, std::size_t C>
[[nodiscard]] constexpr std::array<double, R> mat_vec(
    const Mat<R, C>& m, const std::array<double, C>& v) noexcept {
    std::array<double, R> out{};
    for (std::size_t r = 0; r < R; ++r) {
        double s = 0.0;
        for (std::size_t c = 0; c < C; ++c) s += m(r, c) * v[c];
        out[r] = s;
    }
    return out;
}

[[nodiscard]] constexpr Vec3 mat3_vec(const Mat3& m, const Vec3& v) noexcept {
    return {
        m(0, 0) * v.x + m(0, 1) * v.y + m(0, 2) * v.z,
        m(1, 0) * v.x + m(1, 1) * v.y + m(1, 2) * v.z,
        m(2, 0) * v.x + m(2, 1) * v.y + m(2, 2) * v.z
    };
}

[[nodiscard]] constexpr Mat3 skew(const Vec3& v) noexcept {
    Mat3 m{};
    m(0, 1) = -v.z; m(0, 2) =  v.y;
    m(1, 0) =  v.z; m(1, 2) = -v.x;
    m(2, 0) = -v.y; m(2, 1) =  v.x;
    return m;
}

[[nodiscard]] constexpr Mat3 diag3(double a, double b, double c) noexcept {
    Mat3 m{};
    m(0, 0) = a; m(1, 1) = b; m(2, 2) = c;
    return m;
}

// Gauss-Jordan matrix inversion with partial pivoting (stack-only, small N)
template <std::size_t N>
[[nodiscard]] bool invert_mat(const Mat<N, N>& A, Mat<N, N>& out) noexcept {
    Mat<N, N> a = A;
    out = Mat<N, N>::identity();

    for (std::size_t i = 0; i < N; ++i) {
        std::size_t pivot_row = i;
        double max_abs = std::fabs(a(i, i));
        for (std::size_t r = i + 1; r < N; ++r) {
            const double val = std::fabs(a(r, i));
            if (val > max_abs) {
                max_abs = val;
                pivot_row = r;
            }
        }
        if (max_abs < 1e-12) return false;
        if (pivot_row != i) {
            for (std::size_t c = 0; c < N; ++c) {
                std::swap(a(i, c), a(pivot_row, c));
                std::swap(out(i, c), out(pivot_row, c));
            }
        }
        const double inv_piv = 1.0 / a(i, i);
        for (std::size_t c = 0; c < N; ++c) {
            a(i, c) *= inv_piv;
            out(i, c) *= inv_piv;
        }
        for (std::size_t r = 0; r < N; ++r) {
            if (r == i) continue;
            const double factor = a(r, i);
            if (factor == 0.0) continue;
            for (std::size_t c = 0; c < N; ++c) {
                a(r, c) -= factor * a(i, c);
                out(r, c) -= factor * out(i, c);
            }
        }
    }
    return true;
}

// ============================================================================
// Unit Quaternion (Hamilton convention, body-to-world rotation)
// q = (w, x, y, z)
// ============================================================================
struct Quat {
    double w = 1.0;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    static constexpr Quat identity() noexcept { return {1.0, 0.0, 0.0, 0.0}; }

    [[nodiscard]] constexpr Quat conjugate() const noexcept { return {w, -x, -y, -z}; }

    [[nodiscard]] constexpr Quat operator*(const Quat& o) const noexcept {
        return {
            w * o.w - x * o.x - y * o.y - z * o.z,
            w * o.x + x * o.w + y * o.z - z * o.y,
            w * o.y - x * o.z + y * o.w + z * o.x,
            w * o.z + x * o.y - y * o.x + z * o.w
        };
    }

    [[nodiscard]] double norm() const noexcept {
        return std::sqrt(w * w + x * x + y * y + z * z);
    }

    [[nodiscard]] Quat normalized() const noexcept {
        const double n = norm();
        if (n < 1e-12) return identity();
        const double inv = 1.0 / n;
        Quat q{w * inv, x * inv, y * inv, z * inv};
        if (q.w < 0.0) { q.w = -q.w; q.x = -q.x; q.y = -q.y; q.z = -q.z; }
        return q;
    }

    // Rotate vector from body frame -> world frame
    [[nodiscard]] Vec3 rotate(const Vec3& v) const noexcept {
        const Vec3 qv{x, y, z};
        const Vec3 t = 2.0 * qv.cross(v);
        return v + w * t + qv.cross(t);
    }

    // Rotate vector from world frame -> body frame
    [[nodiscard]] Vec3 inv_rotate(const Vec3& v) const noexcept {
        return conjugate().rotate(v);
    }

    // Body-to-world direction cosine matrix R_wb
    [[nodiscard]] constexpr Mat3 to_mat3() const noexcept {
        Mat3 R{};
        const double xx = x * x, yy = y * y, zz = z * z;
        const double xy = x * y, xz = x * z, yz = y * z;
        const double wx = w * x, wy = w * y, wz = w * z;

        R(0, 0) = 1.0 - 2.0 * (yy + zz);
        R(0, 1) = 2.0 * (xy - wz);
        R(0, 2) = 2.0 * (xz + wy);

        R(1, 0) = 2.0 * (xy + wz);
        R(1, 1) = 1.0 - 2.0 * (xx + zz);
        R(1, 2) = 2.0 * (yz - wx);

        R(2, 0) = 2.0 * (xz - wy);
        R(2, 1) = 2.0 * (yz + wx);
        R(2, 2) = 1.0 - 2.0 * (xx + yy);
        return R;
    }

    // Quaternion derivative for body-frame angular velocity omega: dq/dt = 0.5 * q (x) (0, omega)
    [[nodiscard]] constexpr Quat derivative(const Vec3& omega) const noexcept {
        return {
            0.5 * (-x * omega.x - y * omega.y - z * omega.z),
            0.5 * ( w * omega.x + y * omega.z - z * omega.y),
            0.5 * ( w * omega.y - x * omega.z + z * omega.x),
            0.5 * ( w * omega.z + x * omega.y - y * omega.x)
        };
    }

    // Exponential map from small rotation vector (axis-angle)
    [[nodiscard]] static Quat from_rotvec(const Vec3& rv) noexcept {
        const double theta = rv.norm();
        if (theta < 1e-8) {
            return Quat{1.0, 0.5 * rv.x, 0.5 * rv.y, 0.5 * rv.z}.normalized();
        }
        const double half = 0.5 * theta;
        const double s = std::sin(half) / theta;
        return Quat{std::cos(half), rv.x * s, rv.y * s, rv.z * s}.normalized();
    }

    // Shortest rotation quaternion aligning unit vector 'from' to unit vector 'to'
    [[nodiscard]] static Quat from_two_vectors(const Vec3& from, const Vec3& to) noexcept {
        const Vec3 a = from.normalized();
        const Vec3 b = to.normalized();
        const double d = a.dot(b);
        if (d > 0.999999) return identity();
        if (d < -0.999999) {
            Vec3 axis = Vec3{1.0, 0.0, 0.0}.cross(a);
            if (axis.norm_sq() < 1e-6) axis = Vec3{0.0, 1.0, 0.0}.cross(a);
            axis = axis.normalized();
            return Quat{0.0, axis.x, axis.y, axis.z};
        }
        const Vec3 c = a.cross(b);
        return Quat{1.0 + d, c.x, c.y, c.z}.normalized();
    }

    // Axis-angle error vector e such that q_target ~= q * exp(e)
    [[nodiscard]] static Vec3 error_vec(const Quat& q, const Quat& q_target) noexcept {
        Quat dq = q.conjugate() * q_target;
        if (dq.w < 0.0) { dq.w = -dq.w; dq.x = -dq.x; dq.y = -dq.y; dq.z = -dq.z; }
        const Vec3 v{dq.x, dq.y, dq.z};
        const double vn = v.norm();
        if (vn < 1e-9) return 2.0 * v;
        const double angle = 2.0 * std::atan2(vn, dq.w);
        return v * (angle / vn);
    }

    // ZYX Euler angles (roll, pitch, yaw) in radians
    [[nodiscard]] Vec3 to_euler() const noexcept {
        const double sinr = 2.0 * (w * x + y * z);
        const double cosr = 1.0 - 2.0 * (x * x + y * y);
        const double roll = std::atan2(sinr, cosr);

        const double sinp = clamp(2.0 * (w * y - z * x), -1.0, 1.0);
        const double pitch = std::asin(sinp);

        const double siny = 2.0 * (w * z + x * y);
        const double cosy = 1.0 - 2.0 * (y * y + z * z);
        const double yaw = std::atan2(siny, cosy);
        return {roll, pitch, yaw};
    }

    // Tilt angle between body +Z axis and world +Z axis (radians)
    [[nodiscard]] double tilt_angle() const noexcept {
        const Vec3 up_b = rotate({0.0, 0.0, 1.0});
        return std::acos(clamp(up_b.z, -1.0, 1.0));
    }
};

// ============================================================================
// Deterministic PRNG (xorshift64* + Box-Muller Gaussian)
// ============================================================================
class Rng {
public:
    explicit constexpr Rng(std::uint64_t seed = 0x9E3779B97F4A7C15ULL) noexcept
        : state_(seed ? seed : 0x9E3779B97F4A7C15ULL) {}

    [[nodiscard]] constexpr std::uint64_t next_u64() noexcept {
        std::uint64_t x = state_;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        state_ = x;
        return x * 0x2545F4914F6CDD1DULL;
    }

    // Uniform in [0, 1)
    [[nodiscard]] constexpr double uniform() noexcept {
        return static_cast<double>(next_u64() >> 11) * (1.0 / 9007199254740992.0);
    }

    [[nodiscard]] constexpr double uniform_range(double lo, double hi) noexcept {
        return lo + (hi - lo) * uniform();
    }

    // Standard normal N(0, 1)
    [[nodiscard]] double normal() noexcept {
        if (has_spare_) {
            has_spare_ = false;
            return spare_;
        }
        double u1 = uniform();
        if (u1 < 1e-12) u1 = 1e-12;
        const double u2 = uniform();
        const double mag = std::sqrt(-2.0 * std::log(u1));
        const double z0 = mag * std::cos(2.0 * kPi * u2);
        const double z1 = mag * std::sin(2.0 * kPi * u2);
        spare_ = z1;
        has_spare_ = true;
        return z0;
    }

private:
    std::uint64_t state_;
    bool has_spare_ = false;
    double spare_ = 0.0;
};

} // namespace hoverslam
