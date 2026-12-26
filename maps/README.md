# 实验地图

导航入口接收地图的 YAML 文件。每张地图的 YAML 和同名 PGM 图像要放在同一目录中。

课程源码包附有 `test_room`、`test_room_v2`、`test_room_v3` 和 `test_room_v4` 四组地图。最后一组用于 12 月 23 日的横穿避障复测。

Git 仓库默认忽略实测地图。通过 Git 获取源码后，可在建图期间从仓库根目录运行 `./scripts/save_map.sh my_room`，生成 `maps/my_room.yaml` 与 `maps/my_room.pgm`。
