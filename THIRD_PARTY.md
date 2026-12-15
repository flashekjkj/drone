# 第三方来源与修改

## Livox 激光雷达仿真插件

- 来源：https://github.com/Livox-SDK/livox_laser_simulation
- 导入的上游提交：`1cce1073633a062b92e30243a4c2920e45551bb5`
- 位置：`src/livox_laser_simulation/`
- MIT 许可证，原版权声明和许可全文保留在该目录 LICENSE 中。
- 本项目修改：修复移动雷达的 `world → parent → sensor` TF 发布；使用系统 Protobuf 库替代硬编码 `libprotobuf.so.9`，移除 Gazebo 7 的硬编码头文件路径，以便在 Ubuntu 18.04 / Gazebo 9 重建。

## IEA 15 MW 参考风机叶片

- 来源：https://github.com/IEAWindSystems/IEA-15-240-RWT
- 原始 STL、原始压缩文件与 Apache-2.0 许可保留在 `src/blade_inspection_sim/models/iea15mw_blade/source/`。
- 本项目基于该几何生成缺口、凹陷、鼓包、弯曲、扭转示例，并制作低面数版本用于轻量场景。具体参数见同目录 `defects.json`；场景默认按 0.1 缩放。
- `metadata.json` 为初次导入记录；当前缺陷参数以 `defects.json` 和生成程序为准。

上述许可证覆盖相应第三方文件及其衍生网格。项目自己的控制、采集程序和文档采用根目录 MIT 许可证。
