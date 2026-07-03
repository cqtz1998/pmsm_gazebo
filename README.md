# PMSM Gazebo Simulation — IPMSM Motor Model

基于 Gazebo + ROS Noetic 的**内置式永磁同步电机 (IPMSM)** 仿真，支持 d-q 轴电压控制。

## 目录结构

```
pmsm_gazebo/
├── CMakeLists.txt              # 编译配置
├── package.xml                 # ROS 包清单
├── launch/
│   └── pmsm_sim.launch         # 主启动文件
├── urdf/
│   └── pmsm.urdf.xacro         # 电机 URDF 模型
├── src/
│   ├── pmsm_plugin.h           # Gazebo 插件头文件
│   └── pmsm_plugin.cpp         # Gazebo 插件实现 (IPMSM 物理引擎)
├── config/
│   └── pmsm_params.yaml        # 电机参数
├── worlds/
│   └── pmsm_world.world         # Gazebo 世界
├── scripts/
│   └── motor_commander.py      # 测试控制脚本
└── README.md
```

## 依赖

- Ubuntu 20.04
- ROS Noetic
- Gazebo 9.x (随 ROS Noetic 安装)

安装依赖：

```bash
sudo apt update
sudo apt install ros-noetic-gazebo-ros-pkgs ros-noetic-gazebo-ros-control
sudo apt install ros-noetic-urdf ros-noetic-xacro
```

## 编译

```bash
# 将 pmsm_gazebo 放入你的 catkin workspace src 目录
cd ~/catkin_ws/src
cp -r /path/to/pmsm_gazebo .

# 编译
cd ~/catkin_ws
catkin_make
# 或使用 catkin build
# catkin build pmsm_gazebo

# 加载环境
source devel/setup.bash
```

## 使用方法

### 1. 启动仿真

```bash
# 带 GUI 启动
roslaunch pmsm_gazebo pmsm_sim.launch

# 无头模式（无 GUI，适合远程/自动化）
roslaunch pmsm_gazebo pmsm_sim.launch gui:=false

# 暂停启动（方便设置初始条件）
roslaunch pmsm_gazebo pmsm_sim.launch paused:=true

# 自定义电机参数
roslaunch pmsm_gazebo pmsm_sim.launch Rs:=3.0 Ld:=0.01 Lq:=0.025 pole_pairs:=4
```

### 2. 发送控制指令

```bash
# 发送恒定电压指令 (vd=0, vq=10V)
rosrun pmsm_gazebo motor_commander.py --vd 0.0 --vq 10.0

# 电压斜坡 (0 → 50V, 5秒)
rosrun pmsm_gazebo motor_commander.py --ramp --vq-max 50.0 --ramp-time 5.0

# 交互模式
rosrun pmsm_gazebo motor_commander.py --interactive

# 运行指定时长后自动停止
rosrun pmsm_gazebo motor_commander.py --vd 0 --vq 20 --duration 10.0
```

### 3. 查看电机状态

```bash
# 查看实时状态数据
rostopic echo /pmsm/motor_state

# 绘制电流和速度曲线
rqt_plot /pmsm/motor_state/data[0]  # id
rqt_plot /pmsm/motor_state/data[1]  # iq
rqt_plot /pmsm/motor_state/data[9]  # speed_rpm

# 查看话题列表
rostopic list | grep pmsm
```

## ROS 接口

### 输入话题：`/pmsm/motor_cmd`

- 类型：`std_msgs/Float64MultiArray`
- 数据：`[vd, vq]` — d-q 轴电压 [V]

### 输出话题：`/pmsm/motor_state`

- 类型：`std_msgs/Float64MultiArray`
- 数据索引：

| 索引 | 名称 | 单位 | 描述 |
|------|------|------|------|
| 0 | id | A | d 轴电流 |
| 1 | iq | A | q 轴电流 |
| 2 | vd | V | d 轴电压指令 |
| 3 | vq | V | q 轴电压指令 |
| 4 | omega_m | rad/s | 机械角速度 |
| 5 | omega_e | rad/s | 电角速度 |
| 6 | theta_m | rad | 机械角度 |
| 7 | theta_e | rad | 电角度 |
| 8 | torque | N·m | 电磁转矩 |
| 9 | speed_rpm | RPM | 转速 |

## IPMSM 数学模型

### 电压方程 (d-q 旋转坐标系)

```
vd = Rs·id + Ld·(did/dt) - ωe·Lq·iq
vq = Rs·iq + Lq·(diq/dt) + ωe·(Ld·id + λpm)
```

### 电磁转矩

```
Te = 1.5 · P · [λpm·iq + (Ld - Lq)·id·iq]
        ↑ PM torque      ↑ Reluctance torque
```

对于 IPMSM，Ld < Lq，(Ld - Lq) < 0。要产生正向磁阻转矩，id 应为负值（弱磁区或 MTPA 控制）。

### 机械方程

```
J·(dωm/dt) = Te - Tl - B·ωm
ωe = P·ωm
```

## 默认参数

| 参数 | 值 | 单位 |
|------|-----|------|
| Rs | 2.875 | Ω |
| Ld | 8.5 | mH |
| Lq | 22.8 | mH |
| λpm | 0.175 | Wb |
| P | 4 | - |
| J | 0.0008 | kg·m² |
| B | 0.001 | N·m·s |
| Vdc | 300 | V |

## 数值方法

- 电气子系统采用 **RK4 (4阶龙格-库塔)** 方法求解，保证数值稳定性
- 机械子系统由 Gazebo 物理引擎 (ODE) 处理
- 插件内部更新频率：10 kHz（可配置）
- 电压限幅：Vdc/√3（SVPWM 线性区）
- 电流保护：软件限幅至 max_current

## 故障排查

### 编译错误
```bash
# 确保 Gazebo 开发包已安装
sudo apt install libgazebo9-dev
```

### 插件未加载
```bash
# 检查 GAZEBO_PLUGIN_PATH
echo $GAZEBO_PLUGIN_PATH
# 应包含 ~/catkin_ws/devel/lib

# 手动设置
export GAZEBO_PLUGIN_PATH=~/catkin_ws/devel/lib:$GAZEBO_PLUGIN_PATH
```

### ROS topic 无数据
```bash
# 检查话题是否存在
rostopic list

# 直接发送测试指令
rostopic pub /pmsm/motor_cmd std_msgs/Float64MultiArray \
  "{layout: {dim: [{size: 2, stride: 2}], data_offset: 0}, data: [0.0, 10.0]}"
```
