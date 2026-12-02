#pragma once
// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: 底盘功率控制模块：按功率上限重新分配各电机的输出电流，支持全向轮、麦轮与舵轮底盘 / Chassis power control Module that redistributes the motor output currents under a power limit, for omni-wheel, mecanum and steering-wheel chassis
depends:
- id: QDU-Robomaster/SuperPower
  ref: same-or-dev
=== END MANIFEST === */
// clang-format on

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <cstdint>

#include "RLS.hpp"
#include "SuperPower.hpp"
#include "message.hpp"
#include "thread.hpp"

/// 速度误差总和高于该值时，功率全部按误差分配
/// Above this speed error sum, power is allocated entirely by error
#define ERROR_POWERDISTRIBUTION_SET 20
/// 速度误差总和低于该值时，功率全部按需求比例分配
/// Below this speed error sum, power is allocated entirely by demand ratio
#define POP_POWERDISTRIBUTION 15
/// 底盘限功率余量 (W)
/// Chassis power limit margin (W)
#define CHASSIS_POWER_LIMIT_MARGIN_W 4.0f

/**
 * @brief 计算单个电机的模型预测功率，不含底盘静态功耗。
 *        Compute the model-predicted power of one motor, excluding chassis
 * static loss.
 *
 * @param current 电机电流。
 *                Motor current.
 * @param rpm 转子转速 (rpm)。
 *            Rotor speed (rpm).
 * @param kt 机械功率系数。
 *           Mechanical power coefficient.
 * @param k1 电流平方项系数（铜损/导通损耗）。
 *           Coefficient of the squared current term (copper/conduction loss).
 * @param k_lin 转速一次项系数（库仑摩擦/磁滞损耗）。
 *              Coefficient of the linear speed term (Coulomb
 * friction/hysteresis loss).
 * @param k2 转速平方项系数（粘性阻尼/涡流损耗）。
 *           Coefficient of the squared speed term (viscous/eddy-current loss).
 * @param eta_regen 再生制动回馈效率折扣，范围 [0, 1]。
 *                  Regenerative braking efficiency factor, in [0, 1].
 * @return 预测功率 (W)。
 *         Predicted power (W).
 */
inline float calculate_motor_model_power(float current, float rpm, float kt,
                                         float k1, float k_lin, float k2,
                                         float eta_regen = 0.4f) {
  /* 电流为零时电机处于自由滑行状态，不从母线吸收电功率 */
  if (fabsf(current) <= 1.0e-3f) {
    return 0.0f;
  }

  float p_mech = kt * current * rpm;
  if (p_mech < 0.0f) {
    p_mech *= eta_regen;
  }

  return p_mech + (k1 * current * current) + (k_lin * fabsf(rpm)) +
         (k2 * rpm * rpm);
}

/**
 * @brief 由目标功率闭式反解电机电流，结果限幅到 ±max_current。
 *        Solve the motor current from a target power in closed form, clamped to
 *        ±max_current.
 *
 * @param target_power 目标功率 (W)。
 *                     Target power (W).
 * @param rpm 转子转速 (rpm)。
 *            Rotor speed (rpm).
 * @param kt 机械功率系数。
 *           Mechanical power coefficient.
 * @param k1 电流平方项系数。
 *           Coefficient of the squared current term.
 * @param k_lin 转速一次项系数。
 *              Coefficient of the linear speed term.
 * @param k2 转速平方项系数。
 *           Coefficient of the squared speed term.
 * @param original_current 原始期望电流，用于选择抛物线分支及防驱动反刹保护。
 *                         Original desired current, used for branch selection
 * and anti-reverse-braking protection.
 * @param eta_regen 再生制动回馈效率折扣。
 *                  Regenerative braking efficiency factor.
 * @param max_current 电流输出限幅幅值。
 *                    Maximum output current magnitude.
 * @return 反解得到的电流。
 *         Solved current.
 */
inline float solve_current_for_power(float target_power, float rpm, float kt,
                                     float k1, float k_lin, float k2,
                                     float original_current,
                                     float eta_regen = 0.4f,
                                     float max_current = 16384.0f) {
  if (fabsf(original_current) <= 1.0e-3f) {
    return 0.0f;
  }

  const float a = std::max(k1, 1.0e-9f);
  const bool is_regen = (original_current * rpm) < 0.0f;
  const float b = (is_regen ? eta_regen : 1.0f) * kt * rpm;
  const float p_speed_loss = (k_lin * fabsf(rpm)) + (k2 * rpm * rpm);
  const float c = p_speed_loss - target_power;

  const float inv_2a = 1.0f / (2.0f * a);
  const float x_vertex = -b * inv_2a;
  const float delta = b * b - 4.0f * a * c;

  float final_current = 0.0f;
  if (delta <= 1.0e-9f) {
    final_current = x_vertex;
  } else {
    const float half_width = sqrtf(delta) * inv_2a;
    final_current = (original_current >= x_vertex) ? (x_vertex + half_width)
                                                   : (x_vertex - half_width);
  }

  /* 防止驱动工况下因配额低于转速损耗而反解出反向制动电流导致底盘顿挫 */
  if (!is_regen && (final_current * original_current < 0.0f)) {
    final_current = 0.0f;
  }

  return std::clamp(final_current, -max_current, max_current);
}

/// 最大电机数量
/// Maximum number of motors
static constexpr int POWER_CONTROL_MAX_MOTOR_COUNT = 6;

/**
 * @brief 功率限制后的输出。
 *        Output after the power limit.
 */
struct PowerControlData {
  /// 3508 功率限制后的电流
  /// Currents of the 3508 motors after the power limit
  float new_output_current_3508[POWER_CONTROL_MAX_MOTOR_COUNT] = {};
  /// 6020 功率限制后的电流
  /// Currents of the 6020 motors after the power limit
  float new_output_current_6020[POWER_CONTROL_MAX_MOTOR_COUNT] = {};
  /// 是否触发了功率限制
  /// Whether the power limit was applied
  bool is_power_limited = false;
};

/**
 * @brief
 * 底盘功率控制模块：按功率上限重新分配各电机的输出电流，支持全向轮、麦轮与舵轮
 *        底盘。
 *        Chassis power control Module that redistributes the motor output
 * currents under a power limit, for omni-wheel, mecanum and steering-wheel
 * chassis.
 */
class PowerControl {
 public:
  SuperPower* superpower_;
  /// 最大电机数量
  /// Maximum number of motors
  static constexpr int MAX_MOTOR_COUNT = POWER_CONTROL_MAX_MOTOR_COUNT;

  /**
   * @brief 3508 组的分配偏置：先按保底池分配，再分剩余功率。
   *        Allocation bias of the 3508 group: distribute a reserve pool first,
   * then the remaining power.
   */
  struct AllocationBias3508 {
    /// 是否启用
    /// Whether enabled
    bool enabled = false;
    /// 可用功率中作为保底池的比例，范围 [0, 1]
    /// Fraction of the available power used as the reserve pool, in [0, 1]
    float reserve_fraction = 0.0f;
    /// 保底池分配权重
    /// Reserve pool allocation weights
    float reserve_weight[MAX_MOTOR_COUNT] = {};
    /// 剩余功率权重的缩放，未配置或不大于 0 时为 1
    /// Scale of the remaining-power weights, 1 when unset or not greater than 0
    float allocation_weight_scale[MAX_MOTOR_COUNT] = {};
  };

  /**
   * @brief 构造 PowerControl。
   *        Construct PowerControl.
   *
   * @param super_power SuperPower 实例，提供实测底盘功率与超级电容在线状态。
   *                    SuperPower instance that provides the measured chassis
   * power and the supercapacitor online state.
   * @param is_helm true 为舵轮底盘，同时限制 6020；false 为全向轮或麦轮底盘。
   *                True for a steering-wheel chassis, which also limits the
   * 6020; false for an omni-wheel or mecanum chassis.
   * @param chassis_static_power_loss 底盘静态功耗初始值 (W)。
   *                                  Initial chassis static power loss (W).
   * @param motor_count_3508 3508 电机数量，最大 `MAX_MOTOR_COUNT`。
   *                         Number of 3508 motors, at most `MAX_MOTOR_COUNT`.
   * @param motor_count_6020 6020 电机数量，最大 `MAX_MOTOR_COUNT`。
   *                         Number of 6020 motors, at most `MAX_MOTOR_COUNT`.
   */
  PowerControl(SuperPower& super_power, bool is_helm = false,
               float chassis_static_power_loss = 0.0f, int motor_count_3508 = 4,
               int motor_count_6020 = 4)
      : superpower_(&super_power),
        is_helm_(is_helm),
        rls_(10.0f, 0.995f, 1.0e3f, 1.0e-6f),
        k3_chassis_(std::clamp(chassis_static_power_loss, 0.0f, 50.0f)),
        motor_count_3508_(std::clamp(motor_count_3508, 0, MAX_MOTOR_COUNT)),
        motor_count_6020_(std::clamp(motor_count_6020, 0, MAX_MOTOR_COUNT)) {
    /* 归一化参数先验 [c1, c_lin, c2, P0] (单位: W, 量级 O(10)) */
    params_norm_3508_ << 50.0f, 8.0f, 15.0f, k3_chassis_;
    rls_.SetParamVector(params_norm_3508_);
    SyncParamsFromNormalized();
  }

  /**
   * @brief 写入 3508
   * 电机本周期的期望电流、转子转速、可选的速度跟踪误差与实际反馈电流。 Write
   * the desired current, rotor speed, optional speed tracking error and
   *        optional measured feedback current of the 3508 motors for this
   * cycle.
   *
   * @param output_current 期望电流数组，长度为 3508 电机数量。
   *                       Desired current array with one entry per 3508 motor.
   * @param rotorspeed_rpm 转子转速数组 (rpm)，长度为 3508 电机数量。
   *                       Rotor speed array (rpm) with one entry per 3508
   * motor.
   * @param speed_error 速度跟踪误差数组，取绝对值使用；为空时保持上一次的值。
   *                    Speed tracking error array, used as absolute values; the
   * previous values are kept when null.
   * @param feedback_current 电调 CAN 反馈的实际力矩电流数组（强烈建议传入供 RLS
   * 使用）； 为空时自动回退为上一周期限幅后的下发电流。 Actual motor feedback
   * current array for RLS identification; falls back to the previous limited
   * output current when null.
   */
  void SetMotorData3508(const float* output_current,
                        const float* rotorspeed_rpm,
                        const float* speed_error = nullptr,
                        const float* feedback_current = nullptr) {
    if (!output_current || !rotorspeed_rpm) {
      return;
    }
    LibXR::Mutex::LockGuard lock(mutex_);
    has_feedback_current_3508_ = (feedback_current != nullptr);
    for (int i = 0; i < motor_count_3508_; i++) {
      output_current_3508_[i] = output_current[i];
      rotorspeed_rpm_3508_[i] = rotorspeed_rpm[i];
      if (speed_error) {
        speed_error_3508_[i] = fabsf(speed_error[i]);
      }
      if (feedback_current) {
        feedback_current_3508_[i] = feedback_current[i];
      }
    }
  }

  /**
   * @brief 写入 6020
   * 电机本周期的期望电流、转子转速、可选的速度跟踪误差与实际反馈电流。 Write
   * the desired current, rotor speed, optional speed tracking error and
   *        optional measured feedback current of the 6020 motors for this
   * cycle.
   *
   * @param output_current 期望电流数组，长度为 6020 电机数量。
   *                       Desired current array with one entry per 6020 motor.
   * @param rotorspeed_rpm 转子转速数组 (rpm)，长度为 6020 电机数量。
   *                       Rotor speed array (rpm) with one entry per 6020
   * motor.
   * @param speed_error 速度跟踪误差数组，取绝对值使用；为空时保持上一次的值。
   *                    Speed tracking error array, used as absolute values; the
   * previous values are kept when null.
   * @param feedback_current 电调 CAN
   * 反馈的实际力矩电流数组；为空时自动回退为限幅后电流。 Actual motor feedback
   * current array; falls back to the previous limited output current when null.
   */
  void SetMotorData6020(const float* output_current,
                        const float* rotorspeed_rpm,
                        const float* speed_error = nullptr,
                        const float* feedback_current = nullptr) {
    if (!output_current || !rotorspeed_rpm) {
      return;
    }
    LibXR::Mutex::LockGuard lock(mutex_);
    has_feedback_current_6020_ = (feedback_current != nullptr);
    for (int i = 0; i < motor_count_6020_; i++) {
      output_current_6020_[i] = output_current[i];
      rotorspeed_rpm_6020_[i] = rotorspeed_rpm[i];
      if (speed_error) {
        speed_error_6020_[i] = fabsf(speed_error[i]);
      }
      if (feedback_current) {
        feedback_current_6020_[i] = feedback_current[i];
      }
    }
  }

  /**
   * @brief 设置 3508 组的分配偏置，仅全向轮与麦轮路径使用。
   *        Set the allocation bias of the 3508 group, used by the omni-wheel
   * and mecanum path.
   *
   * @param bias 分配偏置。
   *             Allocation bias.
   */
  void SetAllocationBias3508(const AllocationBias3508& bias) {
    LibXR::Mutex::LockGuard lock(mutex_);
    allocation_bias_3508_.enabled = bias.enabled;
    allocation_bias_3508_.reserve_fraction =
        std::clamp(bias.reserve_fraction, 0.0f, 1.0f);
    for (int i = 0; i < MAX_MOTOR_COUNT; i++) {
      allocation_bias_3508_.reserve_weight[i] =
          std::max(0.0f, bias.reserve_weight[i]);
      const float WEIGHT_SCALE = bias.allocation_weight_scale[i];
      /* 未配置时保持 1.0 */
      allocation_bias_3508_.allocation_weight_scale[i] =
          WEIGHT_SCALE > 0.0f ? WEIGHT_SCALE : 1.0f;
    }
  }

  /**
   * @brief 读取实测底盘功率，并用归一化 RLS<4> 在线辨识 `k1`、`k_lin`、`k2`
   * 与静态功耗 `P0`。 Read the measured chassis power and identify `k1`,
   * `k_lin`, `k2` and static loss `P0` online with normalized RLS<4>.
   */
  void CalculatePowerControlParam() {
    LibXR::Mutex::LockGuard lock(mutex_);
    const bool online = superpower_->IsOnline();
    const float new_measured_power = superpower_->GetChassisPower();

    if (!online || !std::isfinite(new_measured_power)) {
      return;
    }

    /* 仅在实测功率帧刷新时执行 RLS，减少 CPU 占用并防止重复样本导致协方差坍缩
     */
    if (has_measured_power_ &&
        fabsf(new_measured_power - measured_power_) < 1.0e-4f) {
      return;
    }
    measured_power_ = new_measured_power;
    has_measured_power_ = true;

    Eigen::Matrix<float, 4, 1> phi = Eigen::Matrix<float, 4, 1>::Zero();
    float mechanical_power = 0.0f;

    for (int i = 0; i < motor_count_3508_; i++) {
      /* 优先使用实际反馈电流，其次使用限幅后下发电流，避免限幅前期望电流污染辨识
       */
      const float curr =
          has_feedback_current_3508_
              ? feedback_current_3508_[i]
              : (has_output_limit_
                     ? powercontrol_data_.new_output_current_3508[i]
                     : output_current_3508_[i]);
      const float rpm = rotorspeed_rpm_3508_[i];
      const float u = curr * INV_I_SCALE;
      const float v = rpm * INV_RPM_SCALE;

      phi(0, 0) += u * u;
      phi(1, 0) += fabsf(v);
      phi(2, 0) += v * v;

      float p_mech = kt_3508_ * curr * rpm;
      if (p_mech < 0.0f) {
        p_mech *= eta_regen_3508_;
      }
      mechanical_power += p_mech;
    }
    phi(3, 0) = 1.0f; /* 静态功耗偏置项 P0 */

    mechanical_ = mechanical_power;

    float target_loss = measured_power_ - mechanical_power;

    if (is_helm_) {
      float power_6020 = 0.0f;
      for (int i = 0; i < motor_count_6020_; i++) {
        const float curr_6020 =
            has_feedback_current_6020_
                ? feedback_current_6020_[i]
                : (has_output_limit_
                       ? powercontrol_data_.new_output_current_6020[i]
                       : output_current_6020_[i]);
        power_6020 += calculate_motor_model_power(
            curr_6020, rotorspeed_rpm_6020_[i], kt_6020_, k1_6020_, k_lin_6020_,
            k2_6020_, eta_regen_6020_);
      }
      target_loss -= power_6020;
    }

    /* 仅在有效激励区间更新，排除低功率噪声与异常回馈尖峰 */
    if (measured_power_ > 5.0f && target_loss > 0.0f &&
        (phi(0, 0) > 1.0e-4f || phi(1, 0) > 1.0e-3f)) {
      rls_.Update(phi, target_loss);

      Eigen::Matrix<float, 4, 1> min_params;
      Eigen::Matrix<float, 4, 1> max_params;
      min_params << 5.0f, 0.0f, 0.0f, 0.0f;
      max_params << 300.0f, 60.0f, 100.0f, 50.0f;
      rls_.ClampParams(min_params, max_params);

      params_norm_3508_ = rls_.GetParamVector();
      SyncParamsFromNormalized();
    }
  }

  /**
   * @brief 按功率上限计算限制后的输出电流，结果由 `GetPowerControlData()`
   * 取回。 Compute the limited output currents under the power limit; the
   * result is fetched with `GetPowerControlData()`.
   *
   * @param max_power 底盘功率上限 (W)。
   *                  Chassis power limit (W).
   */
  void OutputLimit(float max_power) {
    LibXR::Mutex::LockGuard lock(mutex_);
    if (is_helm_) {
      OutputLimitHelm(max_power);
    } else {
      OutputLimitOmni(max_power);
    }
    has_output_limit_ = true;
  }

  /**
   * @brief 取回功率限制后的输出。
   *        Fetch the output after the power limit.
   *
   * @return 功率限制后的输出。
   *         Output after the power limit.
   */
  PowerControlData GetPowerControlData() {
    LibXR::Mutex::LockGuard lock(mutex_);
    return powercontrol_data_;
  }

  /**
   * @brief 获取最近一次 `CalculatePowerControlParam()` 读到的实测功率。
   *        Get the measured power read by the latest
   * `CalculatePowerControlParam()`.
   *
   * @return 实测功率 (W)。
   *         Measured power (W).
   */
  float GetMeasuredPower() const {
    LibXR::Mutex::LockGuard lock(mutex_);
    return measured_power_;
  }

  /**
   * @brief 转发 `SuperPower::GetCapEnergy()`。
   *        Forward `SuperPower::GetCapEnergy()`.
   *
   * @return 超级电容能量。
   *         Supercapacitor energy.
   */
  float GetCapEnergy() { return superpower_->GetCapEnergy(); }

  /**
   * @brief 转发 `SuperPower::IsOnline()`。
   *        Forward `SuperPower::IsOnline()`.
   *
   * @return 超级电容在线为 true。
   *         True when the supercapacitor is online.
   */
  bool IsOnline() { return superpower_->IsOnline(); }

 private:
  static constexpr float INV_I_SCALE = 1.0f / 16384.0f;
  static constexpr float INV_RPM_SCALE = 1.0f / 10000.0f;
  static constexpr float INV_I_SCALE_SQ = INV_I_SCALE * INV_I_SCALE;
  static constexpr float INV_RPM_SCALE_SQ = INV_RPM_SCALE * INV_RPM_SCALE;

  /* 将归一化参数换算回原始物理量纲，避免 1 kHz 控制环额外除法开销 */
  void SyncParamsFromNormalized() {
    k1_3508_ = params_norm_3508_(0, 0) * INV_I_SCALE_SQ;
    k_lin_3508_ = params_norm_3508_(1, 0) * INV_RPM_SCALE;
    k2_3508_ = params_norm_3508_(2, 0) * INV_RPM_SCALE_SQ;
    k3_chassis_ = params_norm_3508_(3, 0);
  }

  void OutputLimitOmni(float max_power) {
    float required_power_3508_sum = 0.0f;
    float available_power =
        max_power - k3_chassis_ - CHASSIS_POWER_LIMIT_MARGIN_W;

    /* 正功率参与分配，经 eta_regen 折扣后的负功率等效增加可用功率 */
    sum_error_ = 0.0f;
    for (int i = 0; i < motor_count_3508_; i++) {
      motor_power_3508_[i] = calculate_motor_model_power(
          output_current_3508_[i], rotorspeed_rpm_3508_[i], kt_3508_, k1_3508_,
          k_lin_3508_, k2_3508_, eta_regen_3508_);

      if (motor_power_3508_[i] > 0.0f) {
        required_power_3508_sum += motor_power_3508_[i];
        sum_error_ += speed_error_3508_[i];
      } else {
        available_power -= motor_power_3508_[i];
      }
    }

    available_power = std::max(0.0f, available_power);

    if (required_power_3508_sum > available_power) {
      powercontrol_data_.is_power_limited = true;

      /* 计算误差置信度: sum_error 越大，越倾向按误差分配功率 */
      if (sum_error_ > ERROR_POWERDISTRIBUTION_SET) {
        error_confidence_ = 1.0f;
      } else if (sum_error_ > POP_POWERDISTRIBUTION) {
        error_confidence_ = std::clamp(
            (sum_error_ - static_cast<float>(POP_POWERDISTRIBUTION)) /
                static_cast<float>(ERROR_POWERDISTRIBUTION_SET -
                                   POP_POWERDISTRIBUTION),
            0.0f, 1.0f);
      } else {
        error_confidence_ = 0.0f;
      }

      if (!allocation_bias_3508_.enabled) {
        /* 默认按误差/需求混合权重分配 */
        for (int i = 0; i < motor_count_3508_; i++) {
          if (motor_power_3508_[i] > 0.0f && required_power_3508_sum > 1e-6f) {
            const float power_weight_error =
                (sum_error_ > 1e-6f) ? (speed_error_3508_[i] / sum_error_)
                                     : 0.0f;
            const float power_weight_prop =
                motor_power_3508_[i] / required_power_3508_sum;
            const float power_weight =
                error_confidence_ * power_weight_error +
                (1.0f - error_confidence_) * power_weight_prop;
            /* 单轮配额不超过自身请求，避免误差权重反向放大电流 */
            const float power_quota =
                std::min(motor_power_3508_[i], available_power * power_weight);

            powercontrol_data_.new_output_current_3508[i] =
                solve_current_for_power(power_quota, rotorspeed_rpm_3508_[i],
                                        kt_3508_, k1_3508_, k_lin_3508_,
                                        k2_3508_, output_current_3508_[i],
                                        eta_regen_3508_);
          } else {
            powercontrol_data_.new_output_current_3508[i] =
                output_current_3508_[i];
          }
        }
      } else {
        /* 偏置路径: 先保底，再分剩余功率 */
        float reserve_power_3508[MAX_MOTOR_COUNT] = {};
        float residual_power_3508[MAX_MOTOR_COUNT] = {};
        float weighted_residual_3508[MAX_MOTOR_COUNT] = {};
        const float RESERVE_POWER_POOL =
            available_power * allocation_bias_3508_.reserve_fraction;
        float reserve_weight_sum = 0.0f;
        float reserved_power_sum = 0.0f;

        for (int i = 0; i < motor_count_3508_; i++) {
          if (motor_power_3508_[i] > 0.0f) {
            reserve_weight_sum += allocation_bias_3508_.reserve_weight[i];
          }
        }

        if (RESERVE_POWER_POOL > 1e-6f && reserve_weight_sum > 1e-6f) {
          /* 保底池只分给正功率电机 */
          for (int i = 0; i < motor_count_3508_; i++) {
            if (motor_power_3508_[i] <= 0.0f) {
              continue;
            }
            const float RESERVE_QUOTA =
                RESERVE_POWER_POOL * allocation_bias_3508_.reserve_weight[i] /
                reserve_weight_sum;
            reserve_power_3508[i] =
                std::min(motor_power_3508_[i], RESERVE_QUOTA);
            reserved_power_sum += reserve_power_3508[i];
          }
        }

        /* 剩余功率再走普通分配 */
        const float REMAINING_AVAILABLE_POWER =
            std::max(0.0f, available_power - reserved_power_sum);
        float residual_required_power_sum = 0.0f;
        for (int i = 0; i < motor_count_3508_; i++) {
          residual_power_3508[i] =
              std::max(0.0f, motor_power_3508_[i] - reserve_power_3508[i]);
          residual_required_power_sum += residual_power_3508[i];
        }

        /* 剩余功率权重仍基于误差/需求，再叠加偏置缩放 */
        float weighted_residual_sum = 0.0f;
        if (residual_required_power_sum > 1e-6f) {
          for (int i = 0; i < motor_count_3508_; i++) {
            if (residual_power_3508[i] <= 0.0f) {
              continue;
            }
            const float POWER_WEIGHT_ERROR =
                (sum_error_ > 1e-6f) ? (speed_error_3508_[i] / sum_error_)
                                     : 0.0f;
            const float POWER_WEIGHT_PROP =
                residual_power_3508[i] / residual_required_power_sum;
            const float POWER_WEIGHT =
                error_confidence_ * POWER_WEIGHT_ERROR +
                (1.0f - error_confidence_) * POWER_WEIGHT_PROP;
            weighted_residual_3508[i] =
                POWER_WEIGHT * allocation_bias_3508_.allocation_weight_scale[i];
            weighted_residual_sum += weighted_residual_3508[i];
          }
        }

        for (int i = 0; i < motor_count_3508_; i++) {
          if (motor_power_3508_[i] > 0.0f && required_power_3508_sum > 1e-6f) {
            float residual_quota = 0.0f;
            if (residual_power_3508[i] > 0.0f &&
                REMAINING_AVAILABLE_POWER > 1e-6f) {
              if (weighted_residual_sum > 1e-6f) {
                residual_quota = REMAINING_AVAILABLE_POWER *
                                 weighted_residual_3508[i] /
                                 weighted_residual_sum;
              } else if (residual_required_power_sum > 1e-6f) {
                residual_quota = REMAINING_AVAILABLE_POWER *
                                 residual_power_3508[i] /
                                 residual_required_power_sum;
              }
            }
            /* 单路电机的最终配额 = 保底配额 + 剩余池配额，但不超过自身请求 */
            const float POWER_QUOTA = std::min(
                motor_power_3508_[i], reserve_power_3508[i] + residual_quota);
            powercontrol_data_.new_output_current_3508[i] =
                solve_current_for_power(POWER_QUOTA, rotorspeed_rpm_3508_[i],
                                        kt_3508_, k1_3508_, k_lin_3508_,
                                        k2_3508_, output_current_3508_[i],
                                        eta_regen_3508_);
          } else {
            powercontrol_data_.new_output_current_3508[i] =
                output_current_3508_[i];
          }
        }
      }
    } else {
      powercontrol_data_.is_power_limited = false;
      for (int i = 0; i < motor_count_3508_; i++) {
        powercontrol_data_.new_output_current_3508[i] = output_current_3508_[i];
      }
    }
  }

  void OutputLimitHelm(float max_power) {
    float required_power_3508_sum = 0.0f;
    float required_power_6020_sum = 0.0f;
    float sum_error_3508 = 0.0f;
    float sum_error_6020 = 0.0f;

    /* 舵轮需要给模型误差和控制延迟留余量 */
    float available_power =
        max_power - k3_chassis_ - CHASSIS_POWER_LIMIT_MARGIN_W;

    for (int i = 0; i < motor_count_3508_; i++) {
      motor_power_3508_[i] = calculate_motor_model_power(
          output_current_3508_[i], rotorspeed_rpm_3508_[i], kt_3508_, k1_3508_,
          k_lin_3508_, k2_3508_, eta_regen_3508_);

      if (motor_power_3508_[i] > 0.0f) {
        required_power_3508_sum += motor_power_3508_[i];
        sum_error_3508 += speed_error_3508_[i];
      } else {
        available_power -= motor_power_3508_[i];
      }
    }

    for (int i = 0; i < motor_count_6020_; i++) {
      motor_power_6020_[i] = calculate_motor_model_power(
          output_current_6020_[i], rotorspeed_rpm_6020_[i], kt_6020_, k1_6020_,
          k_lin_6020_, k2_6020_, eta_regen_6020_);

      if (motor_power_6020_[i] > 0.0f) {
        required_power_6020_sum += motor_power_6020_[i];
        sum_error_6020 += speed_error_6020_[i];
      } else {
        available_power -= motor_power_6020_[i];
      }
    }

    available_power = std::max(0.0f, available_power);
    const float total_required_power =
        required_power_3508_sum + required_power_6020_sum;

    if (total_required_power > available_power) {
      powercontrol_data_.is_power_limited = true;

      /* 计算 6020 组的总功率限额（舵向优先，最多占用 80% 可用功率） */
      const float limit_power_6020_total =
          std::min(required_power_6020_sum, available_power * 0.8f);

      /* 计算 3508 组的总功率限额（剩余全部） */
      const float limit_power_3508_total =
          std::max(0.0f, available_power - limit_power_6020_total);

      /* 6020 组: 误差置信度 + 混合权重分配 */
      float ec_6020 = 0.0f;
      if (sum_error_6020 > ERROR_POWERDISTRIBUTION_SET) {
        ec_6020 = 1.0f;
      } else if (sum_error_6020 > POP_POWERDISTRIBUTION) {
        ec_6020 = std::clamp(
            (sum_error_6020 - static_cast<float>(POP_POWERDISTRIBUTION)) /
                static_cast<float>(ERROR_POWERDISTRIBUTION_SET -
                                   POP_POWERDISTRIBUTION),
            0.0f, 1.0f);
      }

      for (int i = 0; i < motor_count_6020_; i++) {
        if (motor_power_6020_[i] > 0.0f && required_power_6020_sum > 1e-6f) {
          const float pw_err = (sum_error_6020 > 1e-6f)
                                   ? (speed_error_6020_[i] / sum_error_6020)
                                   : 0.0f;
          const float pw_prop = motor_power_6020_[i] / required_power_6020_sum;
          const float pw = ec_6020 * pw_err + (1.0f - ec_6020) * pw_prop;
          const float power_quota =
              std::min(motor_power_6020_[i], limit_power_6020_total * pw);

          powercontrol_data_.new_output_current_6020[i] =
              solve_current_for_power(power_quota, rotorspeed_rpm_6020_[i],
                                      kt_6020_, k1_6020_, k_lin_6020_, k2_6020_,
                                      output_current_6020_[i], eta_regen_6020_);
        } else {
          powercontrol_data_.new_output_current_6020[i] =
              output_current_6020_[i];
        }
      }

      /* 3508 组: 误差置信度 + 混合权重分配 */
      float ec_3508 = 0.0f;
      if (sum_error_3508 > ERROR_POWERDISTRIBUTION_SET) {
        ec_3508 = 1.0f;
      } else if (sum_error_3508 > POP_POWERDISTRIBUTION) {
        ec_3508 = std::clamp(
            (sum_error_3508 - static_cast<float>(POP_POWERDISTRIBUTION)) /
                static_cast<float>(ERROR_POWERDISTRIBUTION_SET -
                                   POP_POWERDISTRIBUTION),
            0.0f, 1.0f);
      }

      for (int i = 0; i < motor_count_3508_; i++) {
        if (motor_power_3508_[i] > 0.0f && required_power_3508_sum > 1e-6f) {
          const float pw_err = (sum_error_3508 > 1e-6f)
                                   ? (speed_error_3508_[i] / sum_error_3508)
                                   : 0.0f;
          const float pw_prop = motor_power_3508_[i] / required_power_3508_sum;
          const float pw = ec_3508 * pw_err + (1.0f - ec_3508) * pw_prop;
          const float power_quota =
              std::min(motor_power_3508_[i], limit_power_3508_total * pw);

          powercontrol_data_.new_output_current_3508[i] =
              solve_current_for_power(power_quota, rotorspeed_rpm_3508_[i],
                                      kt_3508_, k1_3508_, k_lin_3508_, k2_3508_,
                                      output_current_3508_[i], eta_regen_3508_);
        } else {
          powercontrol_data_.new_output_current_3508[i] =
              output_current_3508_[i];
        }
      }
    } else {
      /* 功率充足，不限制 */
      powercontrol_data_.is_power_limited = false;
      for (int i = 0; i < motor_count_3508_; i++) {
        powercontrol_data_.new_output_current_3508[i] = output_current_3508_[i];
      }
      for (int i = 0; i < motor_count_6020_; i++) {
        powercontrol_data_.new_output_current_6020[i] = output_current_6020_[i];
      }
    }
  }

  mutable LibXR::Mutex mutex_;

  bool is_helm_;
  RLS<4> rls_; /* 在线辨识归一化参数 [c1, c_lin, c2, P0] */
  PowerControlData powercontrol_data_;
  float k3_chassis_; /* 底盘静态功耗 (W) */

  int motor_count_3508_; /* 3508 电机数目 */
  int motor_count_6020_; /* 6020 电机数目 */

  float mechanical_ = 0.0f;
  float error_confidence_ = 0.0f; /* 误差置信度 */
  float sum_error_ = 0.0f;

  float speed_error_3508_[MAX_MOTOR_COUNT] = {}; /* 3508 速度跟踪误差 */
  float speed_error_6020_[MAX_MOTOR_COUNT] = {}; /* 6020 速度跟踪误差 */
  AllocationBias3508 allocation_bias_3508_{};    /* 3508 组动态分配偏置 */

  float kt_3508_ = 1.99688994e-6f;
  float k1_3508_ = 0.0f;
  float k_lin_3508_ = 0.0f;
  float k2_3508_ = 0.0f;
  float eta_regen_3508_ = 0.4f;
  Eigen::Matrix<float, 4, 1> params_norm_3508_ =
      Eigen::Matrix<float, 4, 1>::Zero();

  float output_current_3508_[MAX_MOTOR_COUNT] = {};
  float feedback_current_3508_[MAX_MOTOR_COUNT] = {};
  float rotorspeed_rpm_3508_[MAX_MOTOR_COUNT] = {};
  float motor_power_3508_[MAX_MOTOR_COUNT] = {};
  bool has_feedback_current_3508_ = false;

  float kt_6020_ = 1.42074505e-5f;
  float k1_6020_ = 6.4276e-7f;
  float k_lin_6020_ = 0.0f;
  float k2_6020_ = 1.0e-10f;
  float eta_regen_6020_ = 0.4f;

  float output_current_6020_[MAX_MOTOR_COUNT] = {};
  float feedback_current_6020_[MAX_MOTOR_COUNT] = {};
  float rotorspeed_rpm_6020_[MAX_MOTOR_COUNT] = {};
  float motor_power_6020_[MAX_MOTOR_COUNT] = {};
  bool has_feedback_current_6020_ = false;

  float measured_power_ = 0.0f;
  bool has_measured_power_ = false;
  bool has_output_limit_ = false;
};
