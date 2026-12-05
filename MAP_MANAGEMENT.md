# 地图管理

在项目根目录的 Ubuntu 或 WSL 终端运行，环境安装见 [README](README.md)。

```bash
cd ~/work/click_navigation
python3 -B scripts/navigation_map.py build \
  '/path/to/chemical_plant_v8.world' \
  --name chemical_plant_v8
python3 -B scripts/navigation_map.py use chemical_plant_v8 --calm-wind
bash scripts/start_click_navigation.sh fleet
```

`build` 输出地图版本、覆盖范围和 PCD 路径。运行前可用 `list` 查看候选版本。若一个名称匹配多个版本，在 `use` 或 `--map` 中传入完整版本名。`use` 会运行四机候选验收，成功后才切换项目的默认地图。`use --dry-run` 只跑离线校验。

```bash
python3 -B scripts/navigation_map.py list
python3 -B scripts/navigation_map.py inspect chemical_plant_v8
python3 -B scripts/navigation_map.py spawn show --map chemical_plant_v8
python3 -B scripts/navigation_map.py spawn set --map chemical_plant_v8 \
  --robot dog --x 76 --y 76 --yaw 0 --dry-run
python3 -B scripts/navigation_map.py spawn set --map chemical_plant_v8 \
  --robot dog --x 76 --y 76 --yaw 0
python3 -B scripts/navigation_map.py spawn set --map chemical_plant_v8 \
  --robot uav2 --x 88 --y 76
python3 -B scripts/navigation_map.py rollback
```

坐标使用 `map` 世界坐标，长度为米，Go2 朝向为弧度。省略 `--map` 时选择当前默认地图。平移出生点时，短程验收目标一起平移。命令复核四机间距、Go2 地面净空、PX4 起飞柱和预定验收路径。 `--dry-run` 返回验证后的坐标。修改在下次启动生效，启动器会冻结本轮使用的地图及出生点。

## 输入与范围

首阶段接受 `.world` 和 `.sdf`。场景采用在 `z=0` 提供支撑的水平矩形地面，以及盒体和直立圆柱碰撞体。导入器按场景计算 0.30 m 的栅格范围，单图预算为 1,600 万体素。地面轮廓之外的空体素保持未知。网格碰撞体、斜坡、多楼层和仅有 PCD/PLY 的扫描地图需要独立的输入与通行验证流程。

对于位于世界层的 `model://名称` 引用，可以给 `build` 加 `--model-root /path/to/models`。命令会把该目录中的基础几何模型展开进候选场景，并记录依赖哈希。当前支持单层本地引用，模型几何仍遵循上述要求。

当场景中的地面存在多个候选时，使用 `--profile` 指定 `ground_collision`；用 `drop_visual_models` 明确列出仅供装饰的模型名。导入只会省略显式列出且无碰撞体的静态模型。可以在配置中提供 `sites`，也可以用 `--sites` 传入四机配置。v8 的内置配置只匹配已核对的原文件 SHA256。[v8 导入配置](config/chemical_plant_v8_import.json)

每个候选在 `maps/imported/<版本>/` 保存原始场景副本、用于运行的场景、调整清单、`occupied.pcd` 和完整净空审核。出生点编辑有独立配置，避免为挪动机器人重新生成点云。

未配置地理参考的场景在运行副本中补入模拟 ENU 参考和缺失的磁场，供 PX4 的 Gazebo 传感器使用。启动日志的世界清单记录补入的设置与几何比对结果。

导入时会将受支持的 Gazebo Classic 内置材质转换为 Gazebo Sim 可用的 SDF 颜色，并保留显式透明度。对于保留了原始场景的旧候选，启动时可补回导入早期丢失的内置颜色。

普通 `use` 使用场景风场。`use --calm-wind` 显式选择静风导航配置，验收及之后的普通启动都使用该配置。它用于测试地图与飞控在静风条件下能否正常配合；有风场景需按实际风力另验飞行。原始世界、碰撞几何和 PCD 保持一致。

默认地图的选择记录在本地的 config/static_navigation_map.json 中。提交代码时保留仓库随附的 v4 清单，导入生成物存放在本地 maps/imported/ 下。
