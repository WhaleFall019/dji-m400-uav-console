# directional_recon

调用主仓库 ReconPreparation / VisualFollowMission，朝指定方位原地寻找稳定人员目标，找到后进入跟踪。

输入：`heading_deg` 为 0–360 范围内的罗盘角度（不包含 360）；北为 0、东为 90。速度及画面比例参数同 person_follow。

调用链：Qwen skill 节点 → RuntimeSkills → VisionControl → `VISION_RECON heading speed scale`。

与人员跟踪共享飞行任务、会话和控制权管理。只在飞机已在空中且底层反馈就绪时启动，不自动起飞或降落。
