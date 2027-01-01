#ifndef POSE_FUSION_MATH_HPP
#define POSE_FUSION_MATH_HPP

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace pose_fusion {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg2Rad = kPi / 180.0;
constexpr double kRad2Deg = 180.0 / kPi;

inline double Clamp(double v, double lo, double hi) {
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

inline double WrapToPi(double a) {
    while (a > kPi) a -= 2.0 * kPi;
    while (a < -kPi) a += 2.0 * kPi;
    return a;
}

inline double WrapTo2Pi(double a) {
    while (a >= 2.0 * kPi) a -= 2.0 * kPi;
    while (a < 0.0) a += 2.0 * kPi;
    return a;
}

struct Vec2 {
    double x = 0.0;
    double y = 0.0;

    Vec2() = default;
    Vec2(double x_, double y_) : x(x_), y(y_) {}

    Vec2 operator+(const Vec2& o) const { return Vec2(x + o.x, y + o.y); }
    Vec2 operator-(const Vec2& o) const { return Vec2(x - o.x, y - o.y); }
    Vec2 operator*(double s) const { return Vec2(x * s, y * s); }
    Vec2& operator+=(const Vec2& o) { x += o.x; y += o.y; return *this; }
    Vec2& operator*=(double s) { x *= s; y *= s; return *this; }

    double SquaredNorm() const { return x * x + y * y; }
    double Norm() const { return std::sqrt(SquaredNorm()); }
    bool AllFinite() const { return std::isfinite(x) && std::isfinite(y); }
    static Vec2 Zero() { return Vec2(0.0, 0.0); }
};

struct Vec3 {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    Vec3() = default;
    Vec3(double x_, double y_, double z_) : x(x_), y(y_), z(z_) {}

    double& operator()(int i) { return (i == 0) ? x : ((i == 1) ? y : z); }
    double operator()(int i) const { return (i == 0) ? x : ((i == 1) ? y : z); }

    Vec3 operator+(const Vec3& o) const { return Vec3(x + o.x, y + o.y, z + o.z); }
    Vec3 operator-(const Vec3& o) const { return Vec3(x - o.x, y - o.y, z - o.z); }
    Vec3 operator-() const { return Vec3(-x, -y, -z); }
    Vec3 operator*(double s) const { return Vec3(x * s, y * s, z * s); }
    Vec3& operator+=(const Vec3& o) { x += o.x; y += o.y; z += o.z; return *this; }
    Vec3& operator-=(const Vec3& o) { x -= o.x; y -= o.y; z -= o.z; return *this; }

    double Dot(const Vec3& o) const { return x * o.x + y * o.y + z * o.z; }
    Vec3 Cross(const Vec3& o) const {
        return Vec3(y * o.z - z * o.y, z * o.x - x * o.z, x * o.y - y * o.x);
    }
    double SquaredNorm() const { return x * x + y * y + z * z; }
    double Norm() const { return std::sqrt(SquaredNorm()); }
    Vec2 Head2() const { return Vec2(x, y); }
    bool AllFinite() const { return std::isfinite(x) && std::isfinite(y) && std::isfinite(z); }
    void SetZero() { x = y = z = 0.0; }
    static Vec3 Zero() { return Vec3(0.0, 0.0, 0.0); }
};

inline Vec3 operator*(double s, const Vec3& v) { return v * s; }

template <int R, int C>
struct Mat {
    double d[R * C];

    Mat() { SetZero(); }

    double& operator()(int r, int c) { return d[r * C + c]; }
    double operator()(int r, int c) const { return d[r * C + c]; }

    void SetZero() {
        for (int i = 0; i < R * C; ++i) d[i] = 0.0;
    }

    static Mat<R, C> Zero() { return Mat<R, C>(); }

    static Mat<R, C> Identity() {
        Mat<R, C> m;
        const int n = (R < C) ? R : C;
        for (int i = 0; i < n; ++i) m(i, i) = 1.0;
        return m;
    }

    bool AllFinite() const {
        for (int i = 0; i < R * C; ++i) {
            if (!std::isfinite(d[i])) return false;
        }
        return true;
    }

    Mat<R, C> operator+(const Mat<R, C>& o) const {
        Mat<R, C> out;
        for (int i = 0; i < R * C; ++i) out.d[i] = d[i] + o.d[i];
        return out;
    }

    Mat<R, C> operator-(const Mat<R, C>& o) const {
        Mat<R, C> out;
        for (int i = 0; i < R * C; ++i) out.d[i] = d[i] - o.d[i];
        return out;
    }

    Mat<R, C>& operator+=(const Mat<R, C>& o) {
        for (int i = 0; i < R * C; ++i) d[i] += o.d[i];
        return *this;
    }

    Mat<R, C> operator*(double s) const {
        Mat<R, C> out;
        for (int i = 0; i < R * C; ++i) out.d[i] = d[i] * s;
        return out;
    }

    Mat<R, C>& operator*=(double s) {
        for (int i = 0; i < R * C; ++i) d[i] *= s;
        return *this;
    }

    Mat<C, R> Transpose() const {
        Mat<C, R> out;
        for (int r = 0; r < R; ++r) {
            for (int c = 0; c < C; ++c) {
                out(c, r) = (*this)(r, c);
            }
        }
        return out;
    }

    template <int K>
    Mat<R, K> operator*(const Mat<C, K>& o) const {
        Mat<R, K> out;
        for (int r = 0; r < R; ++r) {
            for (int k = 0; k < C; ++k) {
                const double aik = (*this)(r, k);
                if (aik == 0.0) continue;
                for (int c = 0; c < K; ++c) {
                    out(r, c) += aik * o(k, c);
                }
            }
        }
        return out;
    }

    template <int BR, int BC>
    void SetBlock(int r0, int c0, const Mat<BR, BC>& blk) {
        for (int r = 0; r < BR; ++r) {
            for (int c = 0; c < BC; ++c) {
                (*this)(r0 + r, c0 + c) = blk(r, c);
            }
        }
    }

    void AddDiagBlock3(int r0, int c0, double val) {
        (*this)(r0, c0) += val;
        (*this)(r0 + 1, c0 + 1) += val;
        (*this)(r0 + 2, c0 + 2) += val;
    }
};

template <int R, int C>
inline Mat<R, C> operator*(double s, const Mat<R, C>& m) { return m * s; }

using Mat2 = Mat<2, 2>;
using Mat3 = Mat<3, 3>;
using Mat15 = Mat<15, 15>;
using Vec15 = Mat<15, 1>;
using Mat3x15 = Mat<3, 15>;
using Mat2x15 = Mat<2, 15>;
using Mat1x15 = Mat<1, 15>;
using Mat15x3 = Mat<15, 3>;

inline bool Invert1(const Mat<1, 1>& m, Mat<1, 1>& out, double eps = 1e-18) {
    const double det = m(0, 0);
    if (!std::isfinite(det) || std::fabs(det) < eps) return false;
    out(0, 0) = 1.0 / det;
    return out.AllFinite();
}

inline bool Invert2(const Mat2& m, Mat2& out, double eps = 1e-18) {
    const double det = m(0, 0) * m(1, 1) - m(0, 1) * m(1, 0);
    if (!std::isfinite(det) || std::fabs(det) < eps) return false;
    const double inv = 1.0 / det;
    out(0, 0) = m(1, 1) * inv;
    out(0, 1) = -m(0, 1) * inv;
    out(1, 0) = -m(1, 0) * inv;
    out(1, 1) = m(0, 0) * inv;
    return out.AllFinite();
}

inline bool Invert3(const Mat3& m, Mat3& out, double eps = 1e-18) {
    const double c00 = m(1, 1) * m(2, 2) - m(1, 2) * m(2, 1);
    const double c01 = -(m(1, 0) * m(2, 2) - m(1, 2) * m(2, 0));
    const double c02 = m(1, 0) * m(2, 1) - m(1, 1) * m(2, 0);
    const double det = m(0, 0) * c00 + m(0, 1) * c01 + m(0, 2) * c02;
    if (!std::isfinite(det) || std::fabs(det) < eps) return false;
    const double inv = 1.0 / det;
    out(0, 0) = c00 * inv;
    out(1, 0) = c01 * inv;
    out(2, 0) = c02 * inv;
    out(0, 1) = -(m(0, 1) * m(2, 2) - m(0, 2) * m(2, 1)) * inv;
    out(1, 1) = (m(0, 0) * m(2, 2) - m(0, 2) * m(2, 0)) * inv;
    out(2, 1) = -(m(0, 0) * m(2, 1) - m(0, 1) * m(2, 0)) * inv;
    out(0, 2) = (m(0, 1) * m(1, 2) - m(0, 2) * m(1, 1)) * inv;
    out(1, 2) = -(m(0, 0) * m(1, 2) - m(0, 2) * m(1, 0)) * inv;
    out(2, 2) = (m(0, 0) * m(1, 1) - m(0, 1) * m(1, 0)) * inv;
    return out.AllFinite();
}

template <int M>
inline bool InvertSmall(const Mat<M, M>& m, Mat<M, M>& out, double eps = 1e-18);
template <>
inline bool InvertSmall<1>(const Mat<1, 1>& m, Mat<1, 1>& out, double eps) { return Invert1(m, out, eps); }
template <>
inline bool InvertSmall<2>(const Mat<2, 2>& m, Mat<2, 2>& out, double eps) { return Invert2(m, out, eps); }
template <>
inline bool InvertSmall<3>(const Mat<3, 3>& m, Mat<3, 3>& out, double eps) { return Invert3(m, out, eps); }

inline Vec3 MatVec(const Mat3& m, const Vec3& v) {
    return Vec3(
        m(0, 0) * v.x + m(0, 1) * v.y + m(0, 2) * v.z,
        m(1, 0) * v.x + m(1, 1) * v.y + m(1, 2) * v.z,
        m(2, 0) * v.x + m(2, 1) * v.y + m(2, 2) * v.z);
}

/**
 * 栈上定长环形缓冲区（零堆分配，适用于实时/嵌入式热路径）
 */
template <typename T, int N>
class RingBuf {
   public:
    void clear() {
        head_ = 0;
        count_ = 0;
    }
    bool empty() const { return count_ == 0; }
    int size() const { return count_; }
    const T& front() const { return buf_[head_]; }
    const T& back() const { return buf_[(head_ + count_ - 1) % N]; }
    const T& operator[](int i) const { return buf_[(head_ + i) % N]; }
    void pop_front() {
        if (count_ > 0) {
            head_ = (head_ + 1) % N;
            --count_;
        }
    }
    void push_back(const T& v) {
        if (count_ == N) {
            head_ = (head_ + 1) % N;
            --count_;
        }
        buf_[(head_ + count_) % N] = v;
        ++count_;
    }

   private:
    T buf_[N];
    int head_ = 0;
    int count_ = 0;
};

/**
 * 单位四元数表示的 SO(3) 旋转群（Hamilton 约定：w, x, y, z）
 */
struct SO3 {
    double w = 1.0;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    SO3() = default;
    SO3(double w_, double x_, double y_, double z_) : w(w_), x(x_), y(y_), z(z_) {}

    static SO3 Identity() { return SO3(1.0, 0.0, 0.0, 0.0); }

    SO3 Normalized() const {
        const double n = std::sqrt(w * w + x * x + y * y + z * z);
        if (!std::isfinite(n) || n < 1e-12) return Identity();
        const double inv = 1.0 / n;
        return SO3(w * inv, x * inv, y * inv, z * inv);
    }

    SO3 Inverse() const { return SO3(w, -x, -y, -z); }

    SO3 operator*(const SO3& o) const {
        return SO3(
            w * o.w - x * o.x - y * o.y - z * o.z,
            w * o.x + x * o.w + y * o.z - z * o.y,
            w * o.y - x * o.z + y * o.w + z * o.x,
            w * o.z + x * o.y - y * o.x + z * o.w).Normalized();
    }

    Vec3 operator*(const Vec3& v) const {
        const Vec3 qv(x, y, z);
        const Vec3 t = 2.0 * qv.Cross(v);
        return v + t * w + qv.Cross(t);
    }

    Mat3 Matrix() const {
        Mat3 m;
        const double xx = x * x, yy = y * y, zz = z * z;
        const double xy = x * y, xz = x * z, yz = y * z;
        const double wx = w * x, wy = w * y, wz = w * z;
        m(0, 0) = 1.0 - 2.0 * (yy + zz);
        m(0, 1) = 2.0 * (xy - wz);
        m(0, 2) = 2.0 * (xz + wy);
        m(1, 0) = 2.0 * (xy + wz);
        m(1, 1) = 1.0 - 2.0 * (xx + zz);
        m(1, 2) = 2.0 * (yz - wx);
        m(2, 0) = 2.0 * (xz - wy);
        m(2, 1) = 2.0 * (yz + wx);
        m(2, 2) = 1.0 - 2.0 * (xx + yy);
        return m;
    }

    static Mat3 Hat(const Vec3& v) {
        Mat3 m;
        m(0, 1) = -v.z;
        m(0, 2) = v.y;
        m(1, 0) = v.z;
        m(1, 2) = -v.x;
        m(2, 0) = -v.y;
        m(2, 1) = v.x;
        return m;
    }

    static SO3 Exp(const Vec3& omega) {
        const double theta = omega.Norm();
        double s, c;
        if (theta < 1e-8) {
            const double t2 = theta * theta;
            s = 0.5 - t2 / 48.0;
            c = 1.0 - t2 / 8.0;
        } else {
            const double half = 0.5 * theta;
            s = std::sin(half) / theta;
            c = std::cos(half);
        }
        return SO3(c, omega.x * s, omega.y * s, omega.z * s).Normalized();
    }

    static Mat3 LeftJacobian(const Vec3& phi) {
        const double theta = phi.Norm();
        const Mat3 K = Hat(phi);
        const Mat3 K2 = K * K;
        if (theta < 1e-6) {
            return Mat3::Identity() + K * 0.5 + K2 * (1.0 / 6.0);
        }
        const double t2 = theta * theta;
        const double t3 = t2 * theta;
        return Mat3::Identity() + K * ((1.0 - std::cos(theta)) / t2) +
               K2 * ((theta - std::sin(theta)) / t3);
    }

    static SO3 RotX(double a) {
        const double h = 0.5 * a;
        return SO3(std::cos(h), std::sin(h), 0.0, 0.0);
    }

    static SO3 RotY(double a) {
        const double h = 0.5 * a;
        return SO3(std::cos(h), 0.0, std::sin(h), 0.0);
    }

    static SO3 RotZ(double a) {
        const double h = 0.5 * a;
        return SO3(std::cos(h), 0.0, 0.0, std::sin(h));
    }

    static SO3 FromRPY(double roll, double pitch, double yaw) {
        return RotZ(yaw) * RotY(pitch) * RotX(roll);
    }

    void ToRPY(double& roll, double& pitch, double& yaw) const {
        const Mat3 m = Matrix();
        const double sinp = Clamp(-m(2, 0), -1.0, 1.0);
        pitch = std::asin(sinp);
        if (std::fabs(m(2, 0)) < 0.999999) {
            roll = std::atan2(m(2, 1), m(2, 2));
            yaw = std::atan2(m(1, 0), m(0, 0));
        } else {
            roll = 0.0;
            yaw = std::atan2(-m(0, 1), m(1, 1));
        }
    }
};

/**
 * 零依赖精确 WGS84 大地坐标 (lat/lon deg, alt m) -> 局部切平面 ENU (m) 转换器
 */
class GeoConverter {
   public:
    void Reset() {
        origin_set_ = false;
        e0_ = Vec3::Zero();
        sin_lat0_ = sin_lon0_ = 0.0;
        cos_lat0_ = cos_lon0_ = 1.0;
    }

    bool HasOrigin() const { return origin_set_; }

    void SetOrigin(double lat_deg, double lon_deg, double alt_m) {
        e0_ = LlaToEcef(lat_deg, lon_deg, alt_m);
        const double lat = lat_deg * kDeg2Rad;
        const double lon = lon_deg * kDeg2Rad;
        sin_lat0_ = std::sin(lat);
        cos_lat0_ = std::cos(lat);
        sin_lon0_ = std::sin(lon);
        cos_lon0_ = std::cos(lon);
        origin_set_ = true;
    }

    bool ToEnu(double lat_deg, double lon_deg, double alt_m, Vec3& enu_out) const {
        if (!origin_set_ || !std::isfinite(lat_deg) || !std::isfinite(lon_deg) || !std::isfinite(alt_m)) {
            return false;
        }
        const Vec3 e = LlaToEcef(lat_deg, lon_deg, alt_m) - e0_;
        enu_out.x = -sin_lon0_ * e.x + cos_lon0_ * e.y;
        enu_out.y = -sin_lat0_ * cos_lon0_ * e.x - sin_lat0_ * sin_lon0_ * e.y + cos_lat0_ * e.z;
        enu_out.z = cos_lat0_ * cos_lon0_ * e.x + cos_lat0_ * sin_lon0_ * e.y + sin_lat0_ * e.z;
        return enu_out.AllFinite();
    }

   private:
    static Vec3 LlaToEcef(double lat_deg, double lon_deg, double alt_m) {
        constexpr double kA = 6378137.0;
        constexpr double kF = 1.0 / 298.257223563;
        constexpr double kE2 = kF * (2.0 - kF);
        const double lat = lat_deg * kDeg2Rad;
        const double lon = lon_deg * kDeg2Rad;
        const double sl = std::sin(lat), cl = std::cos(lat);
        const double so = std::sin(lon), co = std::cos(lon);
        const double N = kA / std::sqrt(1.0 - kE2 * sl * sl);
        return Vec3((N + alt_m) * cl * co,
                    (N + alt_m) * cl * so,
                    (N * (1.0 - kE2) + alt_m) * sl);
    }

    bool origin_set_ = false;
    Vec3 e0_;
    double sin_lat0_ = 0.0;
    double cos_lat0_ = 1.0;
    double sin_lon0_ = 0.0;
    double cos_lon0_ = 1.0;
};

}  // namespace pose_fusion

#endif  // POSE_FUSION_MATH_HPP
