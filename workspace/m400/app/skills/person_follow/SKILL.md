# person_follow

通过大模型语音调用主仓库 VisualFollowMission 跟踪人员，不在技能层重新实现控制回路。

输入：`target_id` 可选，来自用户语音指定的当前人员编号；未说编号时只允许唯一有效目标，多人时要求用户语音说明。`speed_mps` 范围 0.2–2，`height_fraction` 范围 0.15–0.65。未给出的速度及比例使用运行时默认值 0.5 米/秒、35%，可通过语音明确指定。

调用链：Qwen skill 节点 → RuntimeSkills → VisionControl → `VISION_START epoch id speed scale`。

需要新鲜人员目标、匹配的画面 epoch、飞机已在空中、共享飞行任务空闲和底层所需的角度反馈。缺少任一条件则返回未启动。技能不补起飞或降落。

启动后仅原操作会话的心跳续期；心跳失效、目标过期或人工接管时退出。相机显示/检测支持 FPV 不等于已经验证其跟踪控制反馈。
