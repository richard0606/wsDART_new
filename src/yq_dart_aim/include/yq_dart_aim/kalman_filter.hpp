#pragma once

#include <cmath>
#include <cstdint>

namespace yq_dart_aim {

// 一维 CV（匀速）卡尔曼滤波器，状态 [位置 x, 速度 vx]。
//
// 这是纯 C++ 类，不依赖 rclcpp，方便单测。X 轴用于串口输出；
// Y 轴用第二个实例，参数/更新方式完全一致，仅用于调试。
//
// 更新顺序（async）：预测与量测更新分开调用，调用方按处理帧节奏先 predict(dt)，
// 再把当前帧可用的量测依次 update(z, R)。
class KalmanFilter {
public:
    // update() 的结果：accepted=false 表示 Mahalanobis 距离超过 chi² 门限，
    // 量测被拒收，状态保持不变。innovation / innovation_var 仍然给出，
    // 方便上层把"被拒收的偏差"发布到调试图。
    struct UpdateResult {
        bool accepted = false;
        double innovation = 0.0;      // z - Hx（预测残差）
        double innovation_var = 0.0;  // S = HPH^T + R
        double mahalanobis_sq = 0.0;  // innovation² / S，与 gate_chi2 比较
    };

    // q: 加速度谱密度（默认 50 px/s²，契约值）
    // gate_chi2: 1 自由度卡方门限（默认 9.0，约 3σ）
    explicit KalmanFilter(double q = 50.0, double gate_chi2 = 9.0);

    // 运行期改参数（融合节点参数回调会实时更新）
    void setProcessNoise(double q);
    void setGateChi2(double chi2);
    double processNoise() const { return q_; }
    double gateChi2() const { return gate_chi2_; }

    // 用首个量测初始化：位置=z，速度=0，P=diag(R, 初始速度方差)。
    // 未初始化时调用 update() 会自动走这里并接受该量测。
    void reset(double z, double r);

    // 清空初始化状态（NO_DATA 超时后调用，下次量测重新起步，避免长期预测后 chi² 拒收）
    void clear();

    // 拒收后膨胀协方差（factor≥1）：真实目标跳变会被 chi² 门当野值拒收，
    // 膨胀后重试同一量测，几轮内必然接受，避免滤波器卡死在旧位置。
    // 只放大对角项，保持对称正定；状态 x/vx 不变。
    void inflateCovariance(double factor);

    bool initialized() const { return initialized_; }

    // 预测。dt 会被 clamp 到 [0, 0.5] 秒；未初始化时不改变状态。
    // 过程噪声按 CV 模型白噪声加速度假设：
    //   Q = q * [[dt³/3, dt²/2], [dt²/2, dt]]
    void predict(double dt);

    // 量测更新。未初始化时直接用 (z, r) 初始化并返回 accepted=true、innovation=0。
    // 已初始化时先算 Mahalanobis 距离，超过 gate_chi2 则拒收并累加 rejected_count。
    UpdateResult update(double z, double r);

    double x() const { return x_; }
    double vx() const { return vx_; }
    double positionVariance() const { return p00_; }
    double positionStd() const { return p00_ > 0.0 ? sqrt(p00_) : 0.0; }
    double covariance01() const { return p01_; }
    double velocityVariance() const { return p11_; }
    int rejectedCount() const { return rejected_count_; }

    // 宽焦量测映射到长焦帧：z_t = k * z_w + b，R_t = k² * R_w。
    // 单独做成静态函数，供节点与单测共用，避免映射公式散落两处。
    static double mapWideMeasurement(double z_wide, double k, double b);
    static double mapWideVariance(double r_wide, double k);

private:
    double x_ = 0.0;
    double vx_ = 0.0;
    double p00_ = 1.0;
    double p01_ = 0.0;
    double p10_ = 0.0;
    double p11_ = 1.0;
    double q_ = 50.0;
    double gate_chi2_ = 9.0;
    bool initialized_ = false;
    int rejected_count_ = 0;
};

}  // namespace yq_dart_aim