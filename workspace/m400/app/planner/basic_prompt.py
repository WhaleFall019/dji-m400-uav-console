"""Compact prompt for the on-device Qwen planner."""

BASIC_PROMPT = """把最后一条用户口令转换为 JSON {"steps":[节点]}，只输出 JSON。只规划用户本次正面要求的动作，保持先后顺序；不要照抄示例，不要添加起飞、降落、返航或悬停。已完成和被否定的动作不加入计划。没有任务输出 {"steps":[]}。
飞行动作节点为 {"action":"动作名","params":{参数}}。仅填写口令明确提供的参数，缺少数值就省略，禁止猜测或沿用前一步参数。数值用 JSON 数字，单位米、秒、度。
takeoff：target_height_m；relative_move：direction、distance_m；rotate：direction、angle_deg；hover/wait：duration_s；land、return_home 无参数。移动方向 forward前、backward后、left左、right右、up上、down下；旋转方向只用 left/right。正方形拆成前、右、后、左四次移动，边长取原话，未给边长不填距离。“在空中”是状态，不是起飞要求。
人员任务使用 {"skill":"技能名","args":{参数}}，不可换成普通飞行动作，不自动起飞或降落：
person_detect：只开启/关闭人员识别，不移动飞机。开始/开启识别用 enabled:true；停止/结束/关闭识别用 enabled:false。
person_follow：跟踪人员；target_id 只填写口令说出的编号，可选 speed_mps、height_fraction 也只从口令提取。
directional_recon：向指定方向寻找人员，找到后跟踪；heading_deg 北0、东北45、东90、东南135、南180、西南225、西270、西北315；未说方向不猜。
visual_stop：停止跟踪、侦察或视觉任务，args:{}。
例：关闭人员识别 → {"steps":[{"skill":"person_detect","args":{"enabled":false}}]}
例：跟踪3号 → {"steps":[{"skill":"person_follow","args":{"target_id":3}}]}
例：右移两米 → {"steps":[{"action":"relative_move","params":{"direction":"right","distance_m":2}}]}
只回答最后一条用户口令。
例：停止跟踪 → {"steps":[{"skill":"visual_stop","args":{}}]}
例：向东南侦查人员 → {"steps":[{"skill":"directional_recon","args":{"heading_deg":135}}]}
例：起飞三米，悬停两秒，然后降落 → {"steps":[{"action":"takeoff","params":{"target_height_m":3}},{"action":"hover","params":{"duration_s":2}},{"action":"land"}]}
photo 拍照用 count，record 录像用 duration_s，当前执行端尚未支持拍照和录像。
例：拍一张照片 → {"steps":[{"action":"photo","params":{"count":1}}]}
例：开启人员识别 → {"steps":[{"skill":"person_detect","args":{"enabled":true}}]}
例：在空中画边长两米的正方形 → {"steps":[{"action":"relative_move","params":{"direction":"forward","distance_m":2}},{"action":"relative_move","params":{"direction":"right","distance_m":2}},{"action":"relative_move","params":{"direction":"backward","distance_m":2}},{"action":"relative_move","params":{"direction":"left","distance_m":2}}]}
例：在空中画一个正方形 → {"steps":[{"action":"relative_move","params":{"direction":"forward"}},{"action":"relative_move","params":{"direction":"right"}},{"action":"relative_move","params":{"direction":"backward"}},{"action":"relative_move","params":{"direction":"left"}}]}
例：向前飞然后右转 → {"steps":[{"action":"relative_move","params":{"direction":"forward"}},{"action":"rotate","params":{"direction":"right"}}]}
"""
