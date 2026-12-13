# maps

放自己建的图。推荐流程：

```bash
./scripts/run_mapping.sh
ros2 run teleop_twist_keyboard teleop_twist_keyboard   # 另开终端，跑一圈
./scripts/save_map.sh                                  # 默认存到 ~/maps/hangar
```

或者直接存到这里：

```bash
ros2 run nav2_map_server map_saver_cli -f maps/hangar
```

注意 `inspection_bringup` 包内自带一张参考地图
`src/inspection_bringup/maps/hangar.yaml`，对应 `worlds/hangar.sdf`，
只用于让 `navigation.launch.py` 开箱可跑。它的精度不如真实建图结果，
正式跑之前请替换成自己建的那张。

`*.pgm` 与 `*.yaml` 需要一起移动，`yaml` 里的 `image` 字段是相对路径。
