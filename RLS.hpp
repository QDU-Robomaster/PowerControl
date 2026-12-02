#pragma once

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <cstdint>

/**
 * @brief 递归最小二乘（RLS）估计器。
 *        Recursive least squares (RLS) estimator.
 *
 * @tparam dim 参数维度。
 *             Parameter dimension.
 */
template <uint32_t dim>
class RLS {
  static_assert(dim > 0, "RLS dimension must be greater than 0");

 public:
  /// 参数向量类型
  /// Parameter vector type
  using ParamVector = Eigen::Matrix<float, dim, 1>;
  /// 协方差矩阵类型
  /// Covariance matrix type
  using CovMatrix = Eigen::Matrix<float, dim, dim>;

  RLS() = delete;

  /**
   * @brief 构造 RLS 估计器。
   *        Construct the RLS estimator.
   *
   * @param delta 初始协方差缩放系数。
   *              Initial covariance scale factor.
   * @param lambda 遗忘因子，范围 (0, 1]。
   *               Forgetting factor, in (0, 1].
   * @param max_covariance 协方差矩阵对角线上限，防止弱激励下协方差爆炸。
   *                       Upper bound on covariance diagonal to prevent windup.
   * @param min_covariance 协方差矩阵对角线下限，防止长期运行后增益归零。
   *                       Lower bound on covariance diagonal to keep tracking
   * ability.
   */
  RLS(float delta, float lambda, float max_covariance = 1.0e4f,
      float min_covariance = 1.0e-6f)
      : lambda_(std::clamp(lambda, 0.1f, 1.0f)),
        delta_(std::max(delta, 1.0e-6f)),
        min_covariance_(std::max(min_covariance, 0.0f)),
        max_covariance_(std::max(max_covariance, delta_)),
        transmatrix_(CovMatrix::Identity() * delta_),
        gainvector_(ParamVector::Zero()),
        paramsvector_(ParamVector::Zero()),
        defaultparamsvector_(ParamVector::Zero()) {}

  /**
   * @brief 重置估计器状态，参数恢复为已设置的默认值。
   *        Reset the estimator state and restore parameters to default values.
   */
  void Reset() {
    transmatrix_ = CovMatrix::Identity() * delta_;
    gainvector_.setZero();
    paramsvector_ = defaultparamsvector_;
  }

  /**
   * @brief 执行一次 RLS 更新。
   *        Perform one RLS update.
   *
   * @param sample_vector 输入样本向量。
   *                      Input sample vector.
   * @param actual_output 实际输出。
   *                      Actual output.
   * @return 当前参数估计的引用。
   *         Reference to the current parameter estimate.
   */
  const ParamVector& Update(const ParamVector& sample_vector,
                            float actual_output) {
    if (!std::isfinite(actual_output) || !sample_vector.allFinite()) {
      return paramsvector_;
    }

    // 复用 P * phi，减少一次矩阵-向量乘法
    const ParamVector p_phi = transmatrix_ * sample_vector;
    const float denom = lambda_ + sample_vector.dot(p_phi);

    if (!std::isfinite(denom) || denom <= 1.0e-12f) {
      return paramsvector_;
    }

    gainvector_ = p_phi / denom;
    const float error = actual_output - sample_vector.dot(paramsvector_);
    paramsvector_ += gainvector_ * error;

    // 利用 P 对称性：phi^T * P = (P * phi)^T = p_phi^T
    transmatrix_ = (transmatrix_ - gainvector_ * p_phi.transpose()) / lambda_;

    // 数值异常兜底，防止单帧异常导致永久 NaN 锁死
    if (!transmatrix_.allFinite() || !paramsvector_.allFinite()) {
      transmatrix_ = CovMatrix::Identity() * delta_;
      paramsvector_ = defaultparamsvector_;
      return paramsvector_;
    }

    // 通过临时矩阵强制对称化，避免 Eigen 原地转置混叠（aliasing）
    const CovMatrix sym = 0.5f * (transmatrix_ + transmatrix_.transpose());
    transmatrix_ = sym;

    // 等比例缩放上限：防止协方差爆炸，同时严格保持矩阵正定
    float max_diag = 0.0f;
    for (uint32_t i = 0; i < dim; ++i) {
      if (transmatrix_(i, i) > max_diag) {
        max_diag = transmatrix_(i, i);
      }
    }
    if (max_diag > max_covariance_) {
      transmatrix_ *= (max_covariance_ / max_diag);
    }

    // 对角线下限保护：防止协方差过度坍缩导致丧失在线跟踪能力
    if (min_covariance_ > 0.0f) {
      for (uint32_t i = 0; i < dim; ++i) {
        if (transmatrix_(i, i) < min_covariance_) {
          transmatrix_(i, i) = min_covariance_;
        }
      }
    }

    return paramsvector_;
  }

  /**
   * @brief 对当前参数估计施加物理上下界限幅（不修改默认先验）。
   *        Clamp the current parameter vector to physical bounds without
   * altering the default prior.
   */
  void ClampParams(const ParamVector& min_val, const ParamVector& max_val) {
    for (uint32_t i = 0; i < dim; ++i) {
      paramsvector_(i, 0) =
          std::clamp(paramsvector_(i, 0), min_val(i, 0), max_val(i, 0));
    }
  }

  /**
   * @brief 手动设置参数向量及默认初值。
   *        Set the parameter vector and its default prior.
   *
   * @param updated_params 参数向量。
   *                       Parameter vector.
   */
  void SetParamVector(const ParamVector& updated_params) {
    paramsvector_ = updated_params;
    defaultparamsvector_ = updated_params;
  }

  /**
   * @brief 获取当前参数向量。
   *        Get the current parameter vector.
   */
  const ParamVector& GetParamVector() const { return paramsvector_; }

  /**
   * @brief 设置遗忘因子。
   *        Set the forgetting factor.
   */
  void SetLambda(float lambda) { lambda_ = std::clamp(lambda, 0.1f, 1.0f); }

  /**
   * @brief 设置协方差上限。
   *        Set the upper bound of covariance diagonal.
   */
  void SetMaxCovariance(float max_covariance) {
    max_covariance_ = std::max(max_covariance, min_covariance_);
  }

 private:
  float lambda_;
  float delta_;
  float min_covariance_;
  float max_covariance_;

  CovMatrix transmatrix_;
  ParamVector gainvector_;
  ParamVector paramsvector_;
  ParamVector defaultparamsvector_;
};
