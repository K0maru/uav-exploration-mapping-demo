# Multi-Drone Autonomous Exploration & Mapping (ROS1)
    本项目基于ROS1 + PX4 + Gazebo实现多旋翼无人机在未知环境下的自主探索与建图。它融合了SLAM建图、RRT路径规划、前沿面检测（Information Gain）与轨迹平滑控制。

## 1.项目背景
本项目借助XTDrone提供的部分仿真环境，实现了**ORB_SLAM3 + 基于双目相机的稠密点云构建 + 前沿（Frontier）提取 + 信息增益评估 + RRT 路径规划 + 插值平滑**的自动探索流程，仅为Demo，旨在验证学习成果。

本仓库仅包含核心代码，并非完整项目结构。

## 2.核心功能模块 
| 模块                            | 功能                      | 技术要点                              |
| ----------------------------- | ----------------------- | --------------------------------- |
| **Exploration Planner**       | 前沿面检测+信息增益计算+局部路径规划+路径平滑 | RRT、信息增益（Information Gain）  |
| **Mapping (OctoMap)**         | 基于双目相机的占据栅格建图      | OctoMap |
| **KeyframePublisher** | 稠密点云构建+点云处理          | StereoSGBM+PCL点云处理                 |
| **OffboardFollower**             | Offboard控制无人机             | Mavros+Offboard控制                |
| **ORB_SLAM3**             | 通过双目相机估计位姿            | ORB特征匹配+位姿估计与转换                |

## 3.系统流程（基于PX4+XTDrone+Gazebo）

1. 启动仿真环境
2. SLAM发布VisionPose
3. KeyframePublisher构建发布稠密点云
4. OctoMap_server构建占据图
5. 基于信息增益+RRT自主探索规划并发布路径
6. Offboard控制无人机根据路径探索地图

## 4.核心算法说明

### Frontier Extraction  
- 遍历 OctoMap 叶节点，寻找**未知体素邻接的自由空间体素**；
- 提取这些边界点作为候选探索目标；
- 限制距离在 10m 内的目标以减少计算量。

### Information Gain  
- 在每个 frontier 周围随机采样；
- 统计未知体素数量作为信息增益；
- 选择信息增益最大的点作为目标点。

### RRT Path Planning  
- 从当前位姿出发，随机采样空间；
- 检测体素占据情况避免碰撞；
- 搜索到目标区域即终止；
- 回溯生成路径并下采样。

### Path Smoothing  
- 若路径首段与当前位姿相距较远，调用 `makeBridge()` 进行**线性插值过渡**；
- 生成平滑连接段，避免路径跳跃。