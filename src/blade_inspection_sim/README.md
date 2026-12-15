# 三叶片风机扫描实验：常用命令

## 1. 启动与退出

每个新终端先执行：

```bash
source ~/livox_ws/devel/setup.bash
```

如果之前使用过指定端口的旧脚本，先执行 `unset ROS_MASTER_URI GAZEBO_MASTER_URI`，再加载环境。一次只启动一个场景。

```bash
# 默认1:10轻量场景，Gazebo + RViz
roslaunch blade_inspection_sim turbine.launch
# 不开窗口的后台测试
roslaunch blade_inspection_sim turbine.launch gui:=false rviz:=false
# 上方叶片指定缺陷（其他叶片默认健康）
roslaunch blade_inspection_sim turbine.launch blade1:=dent
# 可选 healthy / notch / dent / bulge / bend / twist
# 原尺寸；仍默认使用轻量网格和1/10采样量
roslaunch blade_inspection_sim turbine.launch scale:=1.0
# 高面数网格或完整扫描方向数量（负载增加）
roslaunch blade_inspection_sim turbine.launch lightweight:=false downsample:=1
```

在启动终端 Ctrl+C 退出。更换模型参数需先退出再启动。

默认比例1:10：叶片11.7001m，名义转子直径约24m，轮毂高15m。坐标X垂直转子盘，+X为前方，Y横向，Z向上。初始一片竖直向上、两片斜向下（倒Y）；上方固定编号1。雷达初始位于前方中心 `(2,0,15)m`，朝向-X。风机停止，融合采集关闭。

## 2. 转子控制

```bash
rosparam set /turbine/rpm 1.0
rosservice call /turbine/start
rosservice call /turbine/stop
# 停止，并将叶片复位为倒Y
rosservice call /turbine/prepare_scan
```

自动扫描期间拒绝启动转子。停止按钮保留当前角度；prepare_scan才复位。转动是运动学演示，无气动/结构动力学。

## 3. 扫描上方叶片：一条命令

```bash
rosrun blade_inspection_sim segment_survey.py
# 快速流程检查，站点少，不适合作为精细缺陷数据
rosrun blade_inspection_sim segment_survey.py --step 4 --dwell 1
# 自定义扫描距离、站间距、每站采集时间
rosrun blade_inspection_sim segment_survey.py --distance 2 --step 1.2 --dwell 3
# 完成后不自动保存
rosrun blade_inspection_sim segment_survey.py --no-save
rosrun blade_inspection_sim segment_survey.py --help
```

现在只扫描上方编号1的叶片；不再使用旧的 --blade、--side、--start、--end 参数。

执行顺序：停转并复位倒Y → 清空融合地图 → 前方中心 → 正面(0度)从下到上 → 叶尖上方绕至左侧(90度)从上到下 → 下方绕至后方(180度)从下到上 → 叶尖上方绕至右侧(270度)从上到下 → 下方沿后侧圆弧返回后方中心并自动保存。

角度围绕上叶片展向轴（世界+Z），从前方+X朝+Y计；左侧为+Y，右侧为-Y。四个位置为(d,0)、(0,d)、(-d,0)、(0,-d)，始终朝向叶片。默认d=2m。换位采用30度间隔的绕行航点，期间不采集。停转时，简化围栏允许在机舱上方、偏离叶片轴线的侧向区域进入转子平面，以便进行真正的左右侧扫描；该区域限制不等于完整避障。

默认各方向间距1.2m、每站停留3秒，完整任务需要数分钟。四个方向可改善侧面覆盖，但仍不保证遮挡区域或细窄边缘均有足够点。flight_plan.json记录scan_views_deg=[0,90,180,270]及实际航点。

每次开始会清空内存中的旧地图，但不会删除磁盘已保存的数据。Ctrl+C终止航线会关闭采集并急停，取消剩余目标。后续再次扫描可从后方自动绕至前方。

## 4. 手动雷达控制

```bash
rosrun blade_inspection_sim drone_console.py
# 指定世界坐标目标位置，yaw单位度
rosrun blade_inspection_sim drone_console.py --goto 2 0 20 --yaw 180
rosservice call /drone/emergency_stop
```

W/S 前后，A/D 左右（水平机体坐标），R/F 升降，J/L 偏航，I/K 俯仰，空格急停，X退出。默认速度上限约0.63m/s；松键命令超时0.35s后减速。围栏仅为简化限制，不是飞控或完整避障。自动航线期间不要同时使用手动目标。

## 5. 查看与保存结果

```bash
rosservice call /blade_mapper/status
rosservice call /blade_mapper/save
rosservice call /blade_mapper/reset
# 最近一次自动扫描的保存目录
rosparam get /inspection/last_saved_dir
# 当前航线阶段
rosparam get /inspection/phase
```

RViz原始点云话题 /scan，融合点云 /inspection/map，固定坐标 world。默认采样量为完整方向数量的1/10，体素1cm，每片最多10万个体素。

自动保存到 `~/livox_ws/data/survey_年月日_时分秒_微秒/`：

- blade_1.pcd：上叶片四方位融合后的XYZ点，单位米，叶根为原点，+Z沿叶片展向；不是原始STL。
- blade_2.pcd、blade_3.pcd：本航线不扫描这两片，通常为0点；空文件不代表无缺陷。
- metadata.json：坐标约定、比例、叶片尺寸、目标编号、各片缺陷参数名、轻量网格标记、体素尺寸、帧数和点数、TF丢帧统计等。
- flight_plan.json：自动航线的阶段、实际到达时间戳、位置和朝向及目标坐标（航点记录，不是连续轨迹）、距离/间距/停留时间。

手动调用save仅保存PCD与metadata，不补写飞行计划。未自动保存原始bag或完整逐帧时间序列。需要原始过程时另开终端：

```bash
rosbag record /scan /tf /drone/pose /turbine/angle /turbine/rotating
```

PCD可以用于健康/缺陷基准配准、截面比较和几何偏差量测。但它已经去除零点、裁剪、体素平均，只有XYZ；不是RGB/反射率/Tag数据。需用相同模型、比例、轻量设置、路线和采样参数采集健康与缺陷数据；没有扫描到的位置不能直接判为缺口。细分缺陷分类程序尚未实现。

融合使用Gazebo真值TF，只采停稳帧，不是SLAM；缩尺、简化几何及未校准噪声使其不能直接代表真机检出能力。

## 6. 点云表面重建（单独执行）

```bash
# 将路径改为实际保存目录
rosrun blade_inspection_sim reconstruct_mesh /实际目录/blade_1.pcd /tmp/blade_1.ply 0.01 0.15
```

输出PLY为点云三角化后的已观察表面，默认不会生成完整、封闭CAD；自动扫描不自动执行此步骤。三角化可能跨过小缺口，缺陷检测仍以原PCD为主要证据。

## 7. 代码位置

- launch/turbine.launch：主场景与采集参数。
- scripts/turbine_controller.py：转子旋转、停止、倒Y复位。
- scripts/segment_survey.py：上叶片四方位90度扫描。
- scripts/drone_controller.py、drone_console.py：雷达运动与键盘控制。
- scripts/blade_mapper.py：停稳采集、坐标变换、融合和保存。
- models/iea15mw_blade：原始模型/许可、缺陷网格与轻量网格。
- 原单叶片 blade.launch 和 switch_blade.py 为独立实验入口，不控制三叶片场景。

全尺寸模式返回轮毂高度前，会先向后移至至少x=-20m避开简化机舱；缩尺默认最终位置仍为(-2,0,15)m。
