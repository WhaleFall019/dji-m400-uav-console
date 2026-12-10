#pragma once
/**
 * 目标检测器抽象接口。
 *
 * **接口刻意不出现 cv::Mat**: 交叉编译工具链里没有 OpenCV(实测 nx_toolchains
 * 下无 opencv2 头与 libopencv_*), 若接口暴露 cv::Mat, 整个工程在开发机上就编不过。
 * 因此这里只传裸像素指针+尺寸, OpenCV 仅出现在具体实现的 .cc 内部, 由
 * 独立原生运行库提供推理和H264解码，主程序不链接GPU/OpenCV。
 *
 * 帧格式固定 BGR888(与 OpenCV 默认一致)。图传给的是 RGB, 转换在拉流侧完成,
 * 检测器不再二次转换 —— 参考实现里回调做 RGB2BGR, 检测器直接用, 这里沿用。
 */
#include <cstdint>
#include <string>
#include <vector>

#include "vision/VisionTypes.h"

namespace maicro {

class VisionDetectorBase {
 public:
  virtual ~VisionDetectorBase() {}

  /**
   * 加载模型并预热。
   * @param enginePath TensorRT engine 文件绝对路径
   * @param labelsPath 类别名文件绝对路径(每行一个)
   * @return 0 成功; 非 0 失败(调用方应降级为"不检测", 不要影响飞行功能)
   */
  virtual int Init(const std::string &enginePath,
                   const std::string &labelsPath) = 0;

  /// 释放模型资源。可重复调用。
  virtual void Shutdown() = 0;

  /// 模型是否可用。未 Init 或 Init 失败时为 false。
  virtual bool Ready() const = 0;

  /**
   * 对一帧做检测。
   * @param bgr 连续存储的 BGR888 像素, 行无填充(stride == width*3)
   * @param width/height 帧尺寸
   * @param frameId 图传帧号, 原样带回结果里便于对齐
   *
   * 实现方**不得阻塞过久**: 拉流侧只保留最新帧, 推理慢就丢帧, 不排队。
   */
  virtual VisionFrameResult Detect(const uint8_t *bgr, int width, int height,
                                   uint32_t frameId) = 0;

  /// 置信度阈值, 运行时可调(小目标场景需要调低)
  virtual void SetConfThreshold(float v) = 0;
  virtual void SetNmsThreshold(float v) = 0;

  /**
   * 把检测结果转成 PSDK 图传叠加数据。
   *
   * 返回的指针由 malloc 分配, **调用方负责 free**(与参考实现一致:
   * T_DjiLiveViewStandardMetaData 是变长结构, boxData[1] 后按 boxCount 续接)。
   * 无检测时返回 nullptr。
   *
   * 放在检测器里而非拉流服务里: type 映射依赖具体模型的类别表, 属实现细节。
   */
  virtual void *BuildPilotMeta(const VisionFrameResult &result) = 0;

  /// 该实现是否具备真实推理能力(无 TensorRT 时为 false, 用于日志与降级判断)
  virtual bool HasInference() const = 0;
  virtual VisionFrameResult DetectH264(const uint8_t*,uint32_t,uint32_t,uint64_t){return {};}
  virtual void ResetDecoder(){}
};

}  // namespace maicro
