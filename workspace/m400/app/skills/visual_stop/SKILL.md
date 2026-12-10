# visual_stop

停止人员跟踪或定向侦察，清除待执行的视觉计划和原操作会话。输入 args 为空对象。

调用链：Qwen skill 节点 → RuntimeSkills → VisionControl.stop → `VISION_STOP`。

停止不下发起飞、返航或降落，不抢占已经交给遥控器的控制权，也不覆盖待执行的降落指令。控制权释放是否确认，以机载状态为准。
