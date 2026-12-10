#pragma once
/**
 * 视觉模块公共类型。
 *
 * 与业务解耦: 这里只描述"一帧里检测到了什么", 不含任何飞行/云台语义。
 * 参考实现: M400-parking-monitor 的 framework/detection/vehicle_types.hpp。
 */
#include <cstdint>
#include <string>
#include <vector>

namespace maicro {

/**
 * 单个检测框(像素坐标, 原点为图像左上角)。
 *
 * 用中心点+宽高而非左上右下: PSDK 的 T_DjiLiveViewBoundingBox 就是中心式,
 * 保持一致可避免来回换算时把 x/y 当成左上角(那样框会整体偏移半个框)。
 */
struct VisionDetection {
  float cx = 0.0f;          ///< 框中心 x(像素)
  float cy = 0.0f;          ///< 框中心 y(像素)
  float width = 0.0f;       ///< 框宽(像素)
  float height = 0.0f;      ///< 框高(像素)
  float confidence = 0.0f;  ///< 置信度 0~1
  int classId = -1;         ///< 模型原始类别号(未映射)
  /// 映射后的 DJI 目标类型。**必须 uint8_t**: PSDK 的
  /// T_DjiLiveViewBoundingBox::type 是 uint8_t, 用更宽类型会在赋值处窄化。
  uint8_t djiType = 0;
  std::string label;        ///< 可读标签, 仅日志/回传用
  int imageWidth = 0;       ///< 该框所在帧的宽, 归一化时必须用同帧尺寸
  int imageHeight = 0;      ///< 该框所在帧的高
  std::vector<float> feature; ///< Lightweight color descriptor for identity association.
};

/// 一帧的检测结果。frameId 用于和图传帧对齐, 便于排查"框滞后于画面"。
struct VisionFrameResult {
  uint32_t frameId = 0;
  int imageWidth = 0;
  int imageHeight = 0;
  std::vector<VisionDetection> detections;
  int64_t costMs = 0;  ///< 本帧推理耗时, 用于性能观测
  uint64_t captureMs = 0; ///< Aircraft monotonic receive/decode timestamp, never UI time.
};

/**
 * 视觉服务状态。
 * PAUSED 与 STOPPED 的区别: PAUSED 会停掉图传订阅以省带宽/CPU, 但保留模型;
 * STOPPED 释放模型。取证等需要独占带宽的阶段用 PAUSED, 退出用 STOPPED。
 */
enum class VisionState {
  UNINITIALIZED,  ///< 尚未加载模型
  READY,          ///< 模型已加载, 未拉流
  RUNNING,        ///< 正在拉流并检测
  PAUSED,         ///< 已停流, 模型仍在
  STOPPED         ///< 已释放
};

/**
 * DJI Pilot 端 AI 目标标签表。
 *
 * **注册顺序即 index**: DjiLiveview_RegUserAiTargetLableList 把"标签字符串->下标"
 * 记录在 Pilot 侧, 之后 metaData 里的 type 就是这个下标。所以此表一旦发布就不要
 * 重排或插入, 否则 Pilot 上显示的标签会全部错位。
 *
 * 数值参考 DJI 官方目标类型约定(车/人等), 这里只保留当前模型能产出的类别。
 */
struct VisionLabels {
  // 与 third_party 模型类别映射后的固定表, 顺序不可变。
  // 类型用 uint8_t 与 PSDK 的 box.type 一致。
  static constexpr uint8_t TYPE_CAR = 0;
  static constexpr uint8_t TYPE_TRUCK = 1;
  static constexpr uint8_t TYPE_BUS = 2;
  static constexpr uint8_t TYPE_PERSON = 3;
  static constexpr uint8_t TYPE_BICYCLE = 4;
};

}  // namespace maicro
