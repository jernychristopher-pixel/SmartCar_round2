# round2_mission

二轮任务状态机的起点。目前仅接收并校验订单 JSON，不执行导航、不调用签收服务。

- 输入：`/order/parsed`，`std_msgs/msg/String`，字段契约见题目接口文档。
- 输出：`/round2/mission/status`，自己的调试 JSON，不是裁判任务成果。
- 初始状态 `WAITING_FOR_ORDER`；收到结构有效的订单后为 `ORDER_RECEIVED`，并明确报告 `execution_implemented: false`。
- 无效订单会记录错误，保留此前有效订单。结构校验不代表订单内容正确、模型识别正确或任务完成。
- 状态心跳使用单调时钟，即使尚无 `/clock` 或仿真暂停也可检查节点。

后续在 `mission_manager.py` 中增加定位确认、导航 Action、识别请求、错单分支、封路恢复、停车与签收状态。订单卡解析器应作为后续独立节点发布 `/order/parsed`。

独立启动：`ros2 launch round2_mission mission.launch.py use_sim_time:=true`。
