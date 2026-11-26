# 四机点击导航

```bash
CLICK_NAV_GUI=false bash scripts/start_click_navigation.sh fleet
```

在浏览器打开 [http://localhost:8765](http://localhost:8765)。四机模式默认使用 `CLICK_NAV_FLEET_MODE=concurrent`、`CLICK_NAV_DYNAMIC_SOURCE=sensor` 。可用 `CLICK_NAV_GUI=true` 打开 Gazebo 窗口。Go2 从 `(-4,-6)` 出发，UAV1、UAV2、UAV3 从 `(-4,-4)`、`(-7,-4)`、`(-1,-4)` 起飞，PX4 系统 ID 依次为 1、2、3。普通飞行目标的高度范围为 1.2–9.3 m，坐标系为 `map`。

## 四机验收

每种用例在新启动的仿真中执行。先等四机就绪，再在另一个终端运行 `source scripts/env.sh`。两边使用同一个 ROS 域和 Gazebo 分区。`$RUN_DIR` 取启动器打印的目录。用例会移动仿真机器人，部分用例会暂停节点或在 Gazebo 创建移动障碍。

| 用例 | 启动选项 | 验收命令 |
| --- | --- | --- |
| PX4 实例与命令隔离 | `CLICK_NAV_FLEET_MODE=serial CLICK_NAV_DYNAMIC_SOURCE=off` | `python3 -B scripts/test_click_navigation_fleet.py --output "$RUN_DIR/acceptance.json"` |
| 空地状态与断流保护 | `CLICK_NAV_FLEET_MODE=serial CLICK_NAV_DYNAMIC_SOURCE=off` | `python3 -B scripts/test_click_navigation_fleet_state.py --run-dir "$RUN_DIR"` |
| 传感器让行和改道 | 默认四机选项 | `python3 -B scripts/test_click_navigation_dynamic.py --source sensor --run-dir "$RUN_DIR"` |
| 持续堵塞或感知过期 | `CLICK_NAV_DYNAMIC_SOURCE=truth` | `python3 -B scripts/test_click_navigation_dynamic.py --source truth --run-dir "$RUN_DIR"` |
| 并发、排队和提前释放 | 默认四机选项 | `python3 -B scripts/test_click_navigation_coordination.py --run-dir "$RUN_DIR"`，另起一轮加 `--early-release` |
| 并发中的传感器改道 | 默认四机选项 | `python3 -B scripts/test_click_navigation_coordination.py --parallel-only --with-blockage --run-dir "$RUN_DIR"` |

可将 `CLICK_NAV_GUI=false` 加到启动命令前，通过浏览器和日志验收。更换入口端口时，给验收脚本传入匹配的 `--url`。浏览器直接读 `/<robot>/api/status` 可核对 `fleet_links`、`dynamic_obstacles`、`task.coordination` 和 `task.stop_confirmed`。当前链路和历史任务停止原因会分别显示。四机任务记录位于 `$RUN_DIR/tasks/<robot>/`。

## 冻结地图

`config/static_navigation_map.json` 绑定默认地图的已知网格、地面投影、净空保护层、来源元数据和世界文件。`map_id` 为 `c7b5a0af5ec6c199007cdf739e033bd567c82bf8be348e4c8673af2460069448`。三维栅格以 `(-52,-40,0)` 为原点，尺寸为 346 × 266 × 36，单元边长 0.30 m。Go2 使用 0.15–0.90 m 障碍高度带的地面投影。

变更世界或地图时，在候选目录运行 `scripts/build_world_navigation_grid.py` 生成数据。用 `scripts/audit_world_navigation_grid.py` 和 `scripts/audit_world_cell_clearance.py` 独立审核，然后用 `scripts/prepare_guarded_world_grid.py` 制作带净空保护层的版本。用 `scripts/activate_world_navigation_map.py --help` 查看发布检查和证据参数。最终运行 `python3 scripts/doctor.py --source-only` 核对清单，再启动新一轮仿真。

在线重规划以仿真感知净空和持续受阻时间触发，借鉴了 HUNTER 的事件触发思路。路线仍由本项目的地面与三维栅格求解。 [HUNTER](https://gitee.com/wyb22/hunter)
