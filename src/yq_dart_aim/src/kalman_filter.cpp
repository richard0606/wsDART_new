#include "yq_dart_aim/kalman_filter.hpp"

#include <algorithm>
#include <cmath>

namespace yq_dart_aim {

namespace {
// 首次初始化时速度方差给一个比 R 大的值，让滤波器不要过度相信"速度为 0"。
// 对首帧之后的少量量测，速度仍能较快收敛；R 本身描述的是位置量测噪声。
constexpr double kInitialVelocityVariance = 100.0;
}  // namespace

KalmanFilter::KalmanFilter(double q, double gate_chi2) : q_(q), gate_chi2_(gate_chi2) {}

void KalmanFilter::setProcessNoise(double q) {
    // 负的谱密度没有物理意义，直接钳到 0，避免参数误设把协方差算成负定
    q_ = std::max(0.0, q);
}

void KalmanFilter::setGateChi2(double chi2) {
    gate_chi2_ = std::max(0.0, chi2);
}

void KalmanFilter::reset(double z, double r) {
    x_ = z;
    vx_ = 0.0;
    const double rr = std::max(0.0, r);
    p00_ = rr;
    p01_ = 0.0;
    p10_ = 0.0;
    p11_ = std::max(rr, kInitialVelocityVariance);
    initialized_ = true;
}

void KalmanFilter::clear() {
    x_ = 0.0;
    vx_ = 0.0;
    p00_ = 1.0;
    p01_ = 0.0;
    p10_ = 0.0;
    p11_ = 1.0;
    initialized_ = false;
    rejected_count_ = 0;
}

void KalmanFilter::predict(double dt) {
    if (!initialized_) return;

    // 契约：dt clamp 到 [0, 0.5] 秒。异常大的 dt（例如系统卡顿后恢复）
    // 不能把协方差一步推到离谱的量级。
    dt = std::clamp(dt, 0.0, 0.5);
    if (dt <= 0.0) return;

    // 状态转移：x' = x + vx*dt, vx' = vx
    x_ += vx_ * dt;

    // P = F P F^T + Q
    const double f_p00 = p00_ + dt * p10_;
    const double f_p01 = p01_ + dt * p11_;
    const double f_p10 = p10_;
    const double f_p11 = p11_;

    const double new_p00 = f_p00 + dt * f_p01;
    const double new_p01 = f_p01;
    const double new_p10 = f_p10 + dt * f_p11;
    const double new_p11 = f_p11;

    const double dt2 = dt * dt;
    const double dt3 = dt2 * dt;
    p00_ = new_p00 + q_ * dt3 / 3.0;
    p01_ = new_p01 + q_ * dt2 / 2.0;
    p10_ = new_p10 + q_ * dt2 / 2.0;
    p11_ = new_p11 + q_ * dt;
}

void KalmanFilter::inflateCovariance(double factor) {
    const double f = std::max(1.0, factor);
    p00_ = std::min(p00_ * f, 1e6);
    p11_ = std::min(p11_ * f, 1e6);
}

KalmanFilter::UpdateResult KalmanFilter::update(double z, double r) {
    UpdateResult result;

    if (!initialized_) {
        reset(z, r);
        result.accepted = true;
        result.innovation_var = std::max(0.0, r);
        return result;
    }

    const double rr = std::max(0.0, r);
    const double innovation = z - x_;
    const double s = p00_ + rr;
    const double mahalanobis_sq = s > 1e-12 ? innovation * innovation / s : 0.0;

    result.innovation = innovation;
    result.innovation_var = s;
    result.mahalanobis_sq = mahalanobis_sq;

    // chi² 门限：超过就把这一帧当离群点丢掉，状态和协方差都不动
    if (mahalanobis_sq > gate_chi2_) {
        ++rejected_count_;
        result.accepted = false;
        return result;
    }

    // 标准 KF 更新（H = [1, 0]）
    const double k0 = p00_ / s;
    const double k1 = p10_ / s;
    x_ += k0 * innovation;
    vx_ += k1 * innovation;

    // Joseph 形式，保证协方差数值上保持对称正定：
    // P = (I-KH)P(I-KH)^T + K R K^T
    const double a = 1.0 - k0;
    const double ap00 = a * p00_;
    const double ap01 = a * p01_;
    const double ap10 = -k1 * p00_ + p10_;
    const double ap11 = -k1 * p01_ + p11_;

    p00_ = ap00 * a + rr * k0 * k0;
    p01_ = ap01 + rr * k0 * k1;
    p10_ = ap10 * a + rr * k0 * k1;
    p11_ = ap11 + rr * k1 * k1;

    result.accepted = true;
    return result;
}

double KalmanFilter::mapWideMeasurement(double z_wide, double k, double b) {
    return k * z_wide + b;
}

double KalmanFilter::mapWideVariance(double r_wide, double k) {
    return k * k * r_wide;
}

}  // namespace yq_dart_aim