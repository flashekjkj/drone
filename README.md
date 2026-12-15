# 无人机风机叶片点云扫描仿真

ROS Melodic + Gazebo 9 + Livox MID-70 插件的课程设计项目。包含三叶片风机、雷达运动控制、上叶片四方位扫描、停稳点云融合、PCD 保存与表面三角化。

默认 1:10 轻量场景：轮毂高 15 m，叶片长 11.7001 m，名义转子直径约 24 m。三叶片初始呈倒 Y，上方为编号 1。支持健康、缺口、凹陷、鼓包、弯曲、扭转六种几何状态。

## 安装和构建

已验证环境：WSL2 Ubuntu 18.04、ROS Melodic、Gazebo 9。以下命令假定已经安装 ROS Melodic，仓库本身作为 catkin 工作空间；不要克隆到已有工作空间的 src 下面。

```bash
git clone https://github.com/flashekjkj/drone.git ~/drone
cd ~/drone
sudo apt update
sudo apt install ros-melodic-gazebo-ros-pkgs ros-melodic-xacro ros-melodic-rviz \
  ros-melodic-tf ros-melodic-gazebo-msgs ros-melodic-geometry-msgs \
  ros-melodic-sensor-msgs ros-melodic-std-srvs python-numpy python-rospkg \
  libpcl-dev libprotobuf-dev protobuf-compiler

# 避免 Windows/Anaconda 的工具或库干扰 Linux 构建
export PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin
source /opt/ros/melodic/setup.bash
catkin_make -j2 -DBoost_NO_BOOST_CMAKE=ON -DBOOST_ROOT=/usr
source devel/setup.bash
```

每个新终端均需加载所用工作空间的 `devel/setup.bash`。已有 `~/livox_ws` 用户继续使用原工作空间即可，不要同时加载两个工作空间的同名包。

## 启动并扫描

终端 1：

```bash
source ~/drone/devel/setup.bash
roslaunch blade_inspection_sim turbine.launch
# 无窗口运行：加 gui:=false rviz:=false
# 上方叶片凹陷：加 blade1:=dent
# 可选 healthy / notch / dent / bulge / bend / twist
```

终端 2：

```bash
source ~/drone/devel/setup.bash
rosrun blade_inspection_sim segment_survey.py
# 快速流程检查（站点较少）
rosrun blade_inspection_sim segment_survey.py --step 4 --dwell 1
```

扫描开始时停转并复位倒 Y，只扫描上方叶片。航线按以下顺序执行：

1. 正面 0°，从下到上。
2. 叶尖上方绕行到左侧 90°，从上到下。
3. 下方沿圆弧绕行到后方 180°，从下到上。
4. 叶尖上方绕行到右侧 270°，从上到下。
5. 下方沿后侧圆弧返回轮毂后方中心停止。

角度围绕世界 +Z，从 +X 向 +Y 计。默认四个扫描位置的水平坐标为 `(2,0)`、`(0,2)`、`(-2,0)`、`(0,-2)` m；雷达始终朝向叶片。只在每个站点停稳后采集，转场不采集。四方位有助于补齐侧面，但遮挡、薄边和采样密度仍可能造成空隙。

RViz 中 `/scan` 为实时原始点云，`/inspection/map` 为融合点云，固定坐标系为 `world`。自动保存目录可查询：

```bash
rosparam get /inspection/last_saved_dir
rosservice call /blade_mapper/status
```

默认数据目录仍为 `~/livox_ws/data/`，包括叶片局部坐标 XYZ 的 `blade_1.pcd`、`metadata.json`、`flight_plan.json`；本航线未扫描的另外两片保存为空点云。可用于后续健康/缺陷几何比较，缺陷分类器尚未实现。运动和融合采用 Gazebo 真值位姿，并非 SLAM 或真实飞控。

更多命令（手动飞行、旋转、重建、原始 bag 记录及数据说明）：[常用命令手册](src/blade_inspection_sim/README.md)。手册中加载环境的路径按实际工作空间替换。

## 结构和验证

```text
src/blade_inspection_sim/      风机场景、六种叶片网格、控制与点云程序
src/livox_laser_simulation/    Livox 开源插件及扫描模式（包含本项目 TF 修复）
tests/test_four_view.py       无界面 Gazebo 四方位航线集成检查
THIRD_PARTY.md                上游来源、版本、修改和许可证
```

已加载构建环境且没有其他 ROS/Gazebo 场景时，可运行：

```bash
python -u tests/test_four_view.py
```

检查初始倒 Y、自动停转、四个实测方位/朝向/升降顺序、最终后方位置及 PCD 保存。该检查使用稀疏站点，只验证流程，不能证明表面完整覆盖或真实雷达等效性。

运行不需要重新生成网格。修改缺陷网格的 `tools/generate_defects.py` 需要独立 Python 3.10+ 环境及旁边的 requirements.txt；不要在 ROS 的 Python 2 环境安装这些依赖。模型是预设几何变化，不能当作结构故障力学模型。
