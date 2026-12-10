/**
 * @file px4lite_imu_lab.h
 * @brief IMU 通用测量。估计任务独占工作区，界面只经业务层请求操作和复制快照。
 * @details 不改变生产姿态、显示基准、传感器、通信或存储。角度单位度，时间为开机毫秒。
 */
#ifndef PX4LITE_IMU_LAB_H
#define PX4LITE_IMU_LAB_H

#include "px4lite_attitude.h"

#define IMULAB_RECORD_CAPACITY 10U /**< 本机 RAM 记录上限，满后不覆盖。 */

/** @brief 测量组。前四组各三轴，后三组各为横滚与俯仰。 */
typedef enum {
  IMULAB_ACCEL, IMULAB_GYRO, IMULAB_CORR, IMULAB_SYSTEM,
  IMULAB_TILT, IMULAB_INTEGRAL, IMULAB_FUSION, IMULAB_GROUPS
} Px4Lite_ImuLabGroup_t;

/** @brief 锁存、实时、统计与独立解算命令，记录的启动、停止和清除互相独立。 */
typedef enum {
  IMULAB_LATCH, IMULAB_LIVE, IMULAB_START, IMULAB_STOP, IMULAB_CLEAR,
  IMULAB_INIT, IMULAB_TAU, IMULAB_RECORD, IMULAB_RECORD_STOP, IMULAB_RECORD_CLEAR
} Px4Lite_ImuLabAction_t;

/** @brief 定时测量生命周期，PARTIAL 保留中断前的有效结果。 */
typedef enum {
  IMULAB_IDLE, IMULAB_WAIT, IMULAB_RUNNING, IMULAB_DONE, IMULAB_PARTIAL
} Px4Lite_ImuLabPhase_t;

/** @brief 统计停止原因，独立于锁存、记录等操作的回执。 */
typedef enum {
  IMULAB_END_NONE, IMULAB_END_NO_START_SAMPLE, IMULAB_END_TIMEOUT,
  IMULAB_END_SOURCE_RESET, IMULAB_END_BIAS_CHANGED, IMULAB_END_SAMPLE_LIMIT
} Px4Lite_ImuLabEndReason_t;

/** @brief 单槽命令。延时用于锁存、统计和采集。时长 0 表示手动停止统计。 */
typedef struct {
  uint8_t action;       /**< Px4Lite_ImuLabAction_t。 */
  uint8_t delay_s;      /**< 0、3、5 或 10 秒。 */
  uint16_t duration_s;  /**< 0、5、10、30、60 或 180 秒。 */
  uint16_t tau_ms;      /**< 教学融合时间常数，100～2000 ms，默认 490。 */
  uint8_t interval_s;   /**< 记录间隔秒数，取 1、2、5、10、15、30、60，单次可填 0。 */
  uint8_t samples;      /**< 本次追加记录数，1～10。 */
} Px4Lite_ImuLabRequest_t;

/** @brief 一帧同步结果，所有角度均不扣主屏 ZERO。 */
typedef struct {
  uint32_t sequence, sample_ms; /**< 样本序号及采集时刻 ms。 */
  float accel[3], gyro[3], corr[3], bias[3]; /**< mg，原始/校正/偏置均为度每秒。 */
  float system[3], tilt[2], integral[2], fusion[2]; /**< 系统 RPY、重力角、积分角及教学融合角，度。 */
  float norm_g, trust, alpha; /**< 加速度模长 g、重力可信权重和教学陀螺权重 0～1。 */
  int16_t temp_cdeg;  /**< IMU 温度，百分之一摄氏度。 */
  uint16_t period_us, tau_ms; /**< 采样间隔 us 和教学时间常数 ms。 */
  uint8_t still, bias_valid, valid; /**< 静止准入、零偏有效和该帧有效标志。 */
  uint8_t bias_mode; /**< 该帧采集时的补偿模式，回看时不读取当前值。 */
} Px4Lite_ImuLabFrame_t;

/** @brief 单个通道统计。内部 sd 暂存 M2，读取快照时转为总体标准差。 */
typedef struct {
  float first, last, min, max, mean, sd, max_dev; /**< 与对应通道相同的物理单位，max_dev 相对于初值。 */
} Px4Lite_ImuLabStat_t;

/** @brief 选中一组统计及当前（或锁存）帧；计时和统计独立于锁存。 */
typedef struct {
  Px4Lite_ImuLabFrame_t frame; /**< 数据和解算页只显示该帧。 */
  Px4Lite_ImuLabStat_t stat[3]; /**< 当前统计组 2 或 3 路。 */
  float net[3], travel[3]; /**< 补偿角速度单轴净积分、绝对值积分，度。 */
  uint32_t count, elapsed_ms, remaining_ms; /**< 有效帧数、实测时长、等待倒计时 ms。 */
  uint32_t gap_count; /**< 统计期间被跳过积分的短缺口次数。 */
  uint16_t max_interval_ms; /**< 已计入样本之间的最大间隔。 */
  uint8_t end_reason; /**< Px4Lite_ImuLabEndReason_t。 */
  uint16_t duration_s, tau_ms, measured_tau_ms; /**< 设定时长 s、当前和该轮统计采用的教学时间常数 ms。 */
  uint8_t phase, held, latch_pending, partial; /**< 阶段、锁存、锁存待执行、不完整。 */
  uint8_t pending, result; /**< 队列有命令、最近操作 Px4Lite_Result_t。 */
  uint8_t record_phase, record_count, record_target; /**< 记录阶段、已存总数、完成后总数。 */
  uint8_t record_interval_s, record_result; /**< 记录间隔秒数和最近记录操作结果。 */
  uint32_t record_remaining_ms; /**< 距下一个计划采样时刻的毫秒数。 */
} Px4Lite_ImuLabView_t;

/** @brief 估计任务私有工作区。 */
typedef struct {
  Px4Lite_ImuLabFrame_t live, hold; /**< 最新有效采样及独立锁存副本。 */
  Px4Lite_ImuLabStat_t stat[18]; /**< 7 组同步统计，角度按相邻最短差展开。 */
  float net[3], travel[3]; /**< 补偿角速度三轴有符号与绝对积分，度。 */
  float net_residual[3], travel_residual[3]; /**< 单精度累加舍入残差，只在测量期间更新。 */
  uint32_t count; /**< 测量有效样本数，首帧只建立积分基准。 */
  uint32_t gap_count; /**< 本轮短缺口次数。 */
  uint16_t max_interval_ms; /**< 本轮已计入样本之间的最大间隔。 */
  uint8_t end_reason; /**< Px4Lite_ImuLabEndReason_t。 */
  uint32_t start_ms, end_ms; /**< 首末有效样本时刻 ms。 */
  uint32_t due_ms, latch_ms; /**< 开始测量及单帧锁存的目标时刻 ms。 */
  uint16_t duration_s, tau_ms, measured_tau_ms; /**< 时长 s、当前与测量时的教学时间常数 ms。 */
  uint8_t phase, held, latch_pending, partial, result; /**< 测量阶段、锁存、待锁存、不完整与命令执行结果。 */
  uint8_t record_phase, record_count, record_target; /**< 采集阶段、已存总数和目标总数。 */
  uint8_t record_interval_s, record_result; /**< 记录间隔秒数和独立状态码。 */
  uint32_t record_due_ms; /**< 下次采样截止时刻，开机毫秒。 */
  Px4Lite_ImuLabFrame_t records[IMULAB_RECORD_CAPACITY]; /**< 同帧快照，仅追加，断电清除。 */
} Px4Lite_ImuLabState_t;

/** @brief 冷启动清零。 */
void Px4Lite_ImuLabInit(Px4Lite_ImuLabState_t *s);
/** @brief 在估计任务串行处理命令，返回实际执行结果。 */
Px4Lite_Result_t Px4Lite_ImuLabCommand(Px4Lite_ImuLabState_t *s, const Px4Lite_ImuLabRequest_t *r, uint32_t now);
/** @brief 只接受生产估计成功的同一帧 IMU 与算法状态。 */
void Px4Lite_ImuLabPush(Px4Lite_ImuLabState_t *s, const Px4Lite_SensorImu_t *imu, const Px4Lite_AttitudeState_t *att);
/** @brief 每个估计周期维护超时；reset 非零表示数据源撤销。 */
void Px4Lite_ImuLabService(Px4Lite_ImuLabState_t *s, uint32_t now, uint8_t reset);
/** @brief 提取一组展示快照。 */
Px4Lite_Result_t Px4Lite_ImuLabRead(const Px4Lite_ImuLabState_t *s, uint8_t group, Px4Lite_ImuLabView_t *out, uint32_t now);
/** @brief 按从 0 开始的索引读取一条记录；未写入的槽不返回旧帧。 */
Px4Lite_Result_t Px4Lite_ImuLabRecord(const Px4Lite_ImuLabState_t *s, uint8_t index, Px4Lite_ImuLabFrame_t *out);
#endif
