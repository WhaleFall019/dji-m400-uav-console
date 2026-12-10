# person_detect

在 UAV 运行时通过主仓库 VisionService / YoloTrtDetector 开启或关闭人员识别。返回人员框和稳定编号，飞机不移动。

输入：`enabled` 为布尔值，默认 true。输出只描述请求受理；是否完成加载、是否有新鲜帧，以视觉状态为准。

调用链：Qwen skill 节点 → RuntimeSkills → VisionControl.detect → 本机 `VISION_DETECT 1/0`。

M400 无外接云台时使用机身 FPV。此技能不取得飞行控制权。
