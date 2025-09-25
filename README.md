## HBA：全局一致且高效的大规模激光雷达建图模块

### 1. 简介
HBA 旨在解决仅采用位姿图优化（PGO）后，点云地图仍存在的残余漂移与不一致问题。PGO 计算高效，但并不直接优化地图一致性；LiDAR 的全局 BA 可提升一致性，但在大规模地图上计算代价过高。HBA 采用分层结构，将大问题拆解为多个小规模 BA，并配合 PGO 平滑更新整轨位姿，在显著降低计算开销的同时，达到接近完整 BA 的精度。

<div align="center">
  <div align="center">
    <img src="figure/lidar_frame.png" width="100%" />
  </div>
  <font color=#a0a0a0 size=2>层次化 LiDAR Bundle Adjustment 的金字塔结构</font>
</div>

### 2. 论文与视频
- 论文：IEEE RA-L（Early Access）  
  链接：[IEEE Xplore](https://ieeexplore.ieee.org/abstract/document/10024300)
- 演示视频：  
  Bilibili：[链接](https://www.bilibili.com/video/BV1Qg41127j9/?spm_id_from=333.999.0.0)  
  YouTube：[链接](https://youtu.be/CuLnTnXVujw)

如本工作对您的研究有帮助，请引用：
```bibtex
@ARTICLE{10024300,
  author={Liu, Xiyuan and Liu, Zheng and Kong, Fanze and Zhang, Fu},
  journal={IEEE Robotics and Automation Letters},
  title={Large-Scale LiDAR Consistent Mapping Using Hierarchical LiDAR Bundle Adjustment},
  year={2023},
  volume={8},
  number={3},
  pages={1523-1530},
  doi={10.1109/LRA.2023.3238902}}
```

### 3. 运行说明

#### 3.1 运行环境
- 操作系统：Ubuntu 20.04（ROS Noetic）或 Ubuntu 18.04（ROS Melodic）
- 依赖库：
  - PCL 1.10.0
  - Eigen 3.3.7
  - GTSAM 4.1.1

#### 3.2 数据文件组织
自测时请准备如下结构：`pcd` 文件夹存放点云，根目录下 `pose.json` 存放每帧 LiDAR 初始位姿（格式：`tx ty tz qw qx qy qz`）。
```text
.
├── pcd
│   ├── 0.pcd
│   └── 1.pcd
└── pose.json
```

#### 3.3 重要参数
- 在 `hba.launch` 中：
  - total_layer_num：HBA 分层数量（默认 3）
  - pcd_name_fill_num：pcd 文件名的前导零位数（例如 `00000.pcd` 则填 5，默认 0）
  - thread_num：CPU 并行线程数（默认 16）
- 在 `hba.hpp` 中：
  - downsample_size：每帧点云体素下采样叶子尺寸（默认 0.1）
  - voxel_size：BA 初始体素大小（默认 4.0）
  - eigen_ratio：判定体素是否包含有效平面特征的阈值，值越大越宽松（默认 0.1）
  - reject_ratio：优化时剔除残差最大的比例（默认 0.05）
- 在 `ba.hpp` 中：
  - WIN_SIZE：局部 BA 的窗口大小（默认 10）
  - GAP：相邻窗口起始帧间隔（默认 5）
  - layer_limit：LiDAR BA 中体素递归切分的最大次数（默认 2）

备注：在 `global_ba` 中默认使用稍大的 `eigen_ratio=0.2`，通常可加速收敛。也可在 `hba.cpp` 的 `cut_voxel` 中调整。较小的体素和较小的 eigen_ratio 往往带来更高精度，但会增加计算时间。

#### 3.4 试用数据
我们提供了自采集的 park 数据集与公开的 KITTI 07 数据集（包含 pcd 与初始位姿），可下载后直接按上述参数运行：  
- park 数据集（Google Drive）：`https://drive.google.com/file/d/1vjmTiNULlrZ_7FMSDDy7w2Xw0_B1oz8D/view?usp=sharing`  
- KITTI 07（Google Drive）：`https://drive.google.com/file/d/16Cck3c6ie_GT5HXHTy5VlxJc5vPC1O4r/view?usp=sharing`

提示：
- 启动 `hba.launch` 仅优化 LiDAR 位姿，不负责点云可视化；可用 `visualize.launch` 查看优化后的点云地图。
- 每次启动 `hba.launch` 只会优化一次；若结果不满意，可以再次执行以继续迭代。

#### 3.5 数据收集器使用方法
HBA提供了一个专用数据收集器，用于从FAST-LIVO2等SLAM系统中收集位姿和点云数据，并自动转换为HBA所需的格式。该收集器能够实时同步位姿和点云数据，确保数据的一致性。

##### 3.5.1 功能特性
- **实时数据同步**：自动同步SLAM系统的位姿和点云数据
- **坐标系转换**：支持将点云从世界坐标系转换到LiDAR坐标系
- **数据过滤**：可选的点云下采样和过滤功能
- **自动保存**：定时保存数据，支持断点续传
- **格式转换**：自动转换为HBA期望的PCD和JSON格式

##### 3.5.2 使用步骤
1. **启动SLAM系统**：
   ```bash
   # 启动LiDAR驱动（例如Livox MID360）
   roslaunch livox_ros_driver2 msg_MID360.launch

   # 启动FAST-LIVO2建图
   roslaunch fast_livo mapping_avia.launch
   ```

2. **启动数据收集器**：
   ```bash
   # 使用默认配置
   roslaunch hba collect.launch

   # 或使用FAST-LIVO2专用配置
   roslaunch hba collect.launch config:=collect_fastlivo2.yaml
   ```

3. **开始数据收集**：
   - 移动机器人或传感器采集数据
   - 收集器会自动同步并保存数据

4. **停止收集**：
   - 使用`Ctrl+C`停止ROS节点
   - 数据会自动保存到指定目录

##### 3.5.3 配置文件参数
在`collect_default.yaml`或`collect_fastlivo2.yaml`中配置：

- `output_dir`：输出目录路径（默认：`/navigation/src/hba-module/hba/map`）
- `save_interval`：保存间隔时间（秒，默认：0.1）
- `max_points_per_frame`：每帧最大点数（默认：10000）
- `enable_filtering`：是否启用点云过滤（默认：true）
- `pcd_name_fill_num`：PCD文件名前导零位数（默认：0）
- `lidar_pose_topic`：位姿话题名称（默认：`/aft_mapped_to_init`）
- `map_local_cloud_topic`：点云话题名称（默认：`/cloud_registered`）
- `enable_transform_cloud_to_lidar_frame_`：是否转换到LiDAR坐标系（默认：true）

##### 3.5.4 输出文件格式
收集器会在输出目录生成以下文件：

```
output_dir/
├── pcd/                    # 点云文件目录
│   ├── 0.pcd              # 第一帧点云
│   ├── 1.pcd              # 第二帧点云
│   └── ...
├── pose.json               # 同步位姿数据（格式：tx ty tz qw qx qy qz）
└── collection_info.json    # 收集统计信息
```

- **PCD文件**：包含x, y, z, intensity, normal_x, normal_y, normal_z, curvature字段
- **pose.json**：每行一个位姿，格式为`tx ty tz qw qx qy qz`
- **collection_info.json**：包含收集统计信息（帧数、点数、时间等）

##### 3.5.5 使用提示
- 确保SLAM系统正常运行并发布位姿和点云话题
- 建议在数据收集过程中保持稳定的运动速度
- 输出目录需要有足够的存储空间
- 收集完成后可直接使用HBA进行优化处理

### 4. 应用

#### 4.1 全局优化点云建图一致性
- 4.1.1 里程计闭环（KITTI 示例结果）
<div align="center"><img src="figure/kitti.gif" width="100%" /></div>
<div align="center"><img src="figure/kitti05.jpg" width="100%" /></div>

- 4.1.2 进一步提升地图一致性（自采集数据集示例）
<div align="center"><img src="figure/lg02.jpg" width="100%" /></div>

#### 4.2 提供厘米级精度的点云地图
- HBA 为 [MARSIM](https://github.com/hku-mars/MARSIM) 提供了十余份具备厘米级精度的真实场景点云地图。

### 5. 致谢
本项目参考并基于前沿工作 [BALM2](https://github.com/hku-mars/BALM)。

### 6. 许可证
源码基于 [GPLv2](LICENSE) 协议发布。

### 7. 联系方式
我们仍在持续改进性能与稳定性。技术问题请联系：xliuaa@connect.hku.hk  
商务合作请联系：Dr. Fu Zhang（fuzhang@hku.hk）

- 已提供 `src/HBA` 模块的中文说明文档：涵盖简介、论文与视频、环境依赖、数据与参数说明、试用数据、应用、致谢、许可证与联系方式。

---

# HBA: A Globally Consistent and Efficient Large-Scale LiDAR Mapping Module

## **1. Introduction**
**HBA** is developed to resolve the issue that the divergence within the point cloud map cannot be fully eliminated after pose graph optimization (PGO). Though PGO is time-efficient, it does not directly optimize the mapping consistency. LiDAR bundle adjustment (BA) could mitigate this issue; however, it is too time-consuming on large-scale maps. HBA proposes a hierarchical structure to divide the huge LidAR BA problem into multiple smaller BA problems and use the PGO to smoothly update the entire LiDAR poses. HBA could achieve similar accuracy compared with the original BA method but with much less computation time.

<div align="center">
  <div align="center">
    <img src="figure/lidar_frame.png"  width="100%" />
  </div>
  <font color=#a0a0a0 size=2>Pyramid structure of our proposed Hierarchical Bundle Adjustment.</font>
</div>

## **2. Paper and Video**
Our paper has been publised on [IEEE RA-L](https://ieeexplore.ieee.org/abstract/document/10024300) and the corresponding video could be watched on [Bilibili](https://www.bilibili.com/video/BV1Qg41127j9/?spm_id_from=333.999.0.0) or [YouTuBe](https://youtu.be/CuLnTnXVujw). If you find our work useful in your research, please consider citing:

```
@ARTICLE{10024300,
  author={Liu, Xiyuan and Liu, Zheng and Kong, Fanze and Zhang, Fu},
  journal={IEEE Robotics and Automation Letters}, 
  title={Large-Scale LiDAR Consistent Mapping Using Hierarchical LiDAR Bundle Adjustment}, 
  year={2023},
  volume={8},
  number={3},
  pages={1523-1530},
  doi={10.1109/LRA.2023.3238902}}
```

## **3. Run the Code**
### 3.1 Prerequisites
Our code is tested under [Ubuntu 20.04](https://releases.ubuntu.com/focal/) with [ROS Noetic](https://wiki.ros.org/noetic/Installation/Ubuntu) and [Ubuntu 18.04](https://releases.ubuntu.com/18.04/) with [ROS Melodic](https://wiki.ros.org/melodic/Installation/Ubuntu), [PCL 1.10.0](https://github.com/PointCloudLibrary/pcl/releases), [Eigen 3.3.7](https://gitlab.com/libeigen/eigen/-/releases/3.3.7), and [GTSAM 4.1.1](https://github.com/borglab/gtsam).

### 3.2 File Structure
To test on your own data, please prepare the file structure as follows: a folder named `pcd` containing point clouds and a `pose.json` file containing the initial poses of each LiDAR scan. Noted the format of the pose is `tx ty tz qw qx qy qz`.
```
.
├── pcd
│   ├── 0.pcd
│   └── 1.pcd
└── pose.json
```
### 3.3 Important Parameters
#### in `hba.launch` file
* `total_layer_num`: number of layers used in HBA. Default value is `3`.
* `pcd_name_fill_num`: number of prefix zeros in pcd file name (e.g., if pcd starts with `00000.pcd`, please fill in `5`). Default value is `0`.
* `thread_num`: number of threads used in cpu parallel computation. Default value is `16`.
#### in `hba.hpp` file
* `downsample_size`: leaf size used for point cloud downsampling of each LiDAR scan. Default value is `0.1`.
* `voxel_size`: initial voxel size used in LiDAR BA. Default value is `4.0`.
* `eigen_ratio`: threshold used to determine whether this voxel contains valid plane feature. Larger value means less strict threshold. Default value is `0.1`.
* `reject_ratio`: threshold used to reject the largest certain amount of voxels (residuals) used in optimization. Default value is `0.05`.
#### in `ba.hpp` file
* `WIN_SIZE`: window size used in local BA. Default value is `10`.
* `GAP`: stride size between the start of each two adjacent windows. Default value is `5`.
* `layer_limit`: the maximum number of voxel recut times in LiDAR BA. Default value is `2`.

Remark: in the `global_ba` function, we use a slightly larger `eigen_ratio=0.2` parameter than that in local BA, which usually leads to a faster convergence. However, you could adjust them in `cut_voxel` function from the `hba.cpp` file. Smaller voxel size and eigen ratio parameters usually lead to a better accuracy but a longer computation time.

### 3.4 Try Our Data
The zipped pcd files and their initial poses of our self-collected [park](https://drive.google.com/file/d/1vjmTiNULlrZ_7FMSDDy7w2Xw0_B1oz8D/view?usp=sharing) and the public [KITTI 07](https://drive.google.com/file/d/16Cck3c6ie_GT5HXHTy5VlxJc5vPC1O4r/view?usp=sharing) dataset have been uploaded to OneDrive. You could download them and directly run the code with the parameters provided.

Remark: `hba.launch` only optimizes the LiDAR poses but does not visualize the point cloud map and `visualize.launch` is used to view the point cloud map. One more thing, when you launch the `hba.launch`, when the launch completes, it only optimizes the poses once. So if you are not satisfied with the result, you could execute the launch again.

### 3.5 Data Collector Usage
HBA provides a dedicated data collector for gathering pose and point cloud data from SLAM systems like FAST-LIVO2, and automatically converts them to the format required by HBA. The collector can synchronize pose and point cloud data in real-time to ensure data consistency.

#### 3.5.1 Features
- **Real-time Data Synchronization**: Automatically synchronizes pose and point cloud data from SLAM systems
- **Coordinate System Transformation**: Supports transforming point clouds from world coordinate system to LiDAR coordinate system
- **Data Filtering**: Optional point cloud downsampling and filtering
- **Auto Saving**: Periodic data saving with resume capability
- **Format Conversion**: Automatic conversion to HBA-expected PCD and JSON formats

#### 3.5.2 Usage Steps
1. **Launch SLAM System**:
   ```bash
   # Launch LiDAR driver (e.g., Livox MID360)
   roslaunch livox_ros_driver2 msg_MID360.launch

   # Launch FAST-LIVO2 mapping
   roslaunch fast_livo mapping_avia.launch
   ```

2. **Launch Data Collector**:
   ```bash
   # Use default configuration
   roslaunch hba collect.launch

   # Or use FAST-LIVO2 specific configuration
   roslaunch hba collect.launch config:=collect_fastlivo2.yaml
   ```

3. **Start Data Collection**:
   - Move the robot or sensor to collect data
   - The collector will automatically synchronize and save data

4. **Stop Collection**:
   - Use `Ctrl+C` to stop ROS nodes
   - Data will be automatically saved to the specified directory

#### 3.5.3 Configuration Parameters
Configure in `collect_default.yaml` or `collect_fastlivo2.yaml`:

- `output_dir`: Output directory path (default: `/navigation/src/hba-module/hba/map`)
- `save_interval`: Save interval time in seconds (default: 0.1)
- `max_points_per_frame`: Maximum points per frame (default: 10000)
- `enable_filtering`: Enable point cloud filtering (default: true)
- `pcd_name_fill_num`: Number of leading zeros in PCD filenames (default: 0)
- `lidar_pose_topic`: Pose topic name (default: `/aft_mapped_to_init`)
- `map_local_cloud_topic`: Point cloud topic name (default: `/cloud_registered`)
- `enable_transform_cloud_to_lidar_frame_`: Transform to LiDAR frame (default: true)

#### 3.5.4 Output File Format
The collector will generate the following files in the output directory:

```
output_dir/
├── pcd/                    # Point cloud files directory
│   ├── 0.pcd              # First frame point cloud
│   ├── 1.pcd              # Second frame point cloud
│   └── ...
├── pose.json               # Synchronized pose data (format: tx ty tz qw qx qy qz)
└── collection_info.json    # Collection statistics
```

- **PCD files**: Contain x, y, z, intensity, normal_x, normal_y, normal_z, curvature fields
- **pose.json**: One pose per line in format `tx ty tz qw qx qy qz`
- **collection_info.json**: Contains collection statistics (frame count, point count, time, etc.)

#### 3.5.5 Usage Tips
- Ensure SLAM system is running properly and publishing pose and point cloud topics
- Maintain stable motion speed during data collection
- Ensure sufficient storage space in output directory
- Collected data can be directly used for HBA optimization processing

## **4. Applications**

### 4.1 Globally Optimize the Point Cloud Mapping Consistency

#### 4.1.1 Close the Loop in Odometry (See Our Results Below on KITTI Sequences)

<div align="center"><img src="figure/kitti.gif"  width="100%" /></div>
<div align="center"><img src="figure/kitti05.jpg"  width="100%" /></div>

#### 4.1.2 Further Optimize the Mapping Consistency (See Our Results on Self-Collected Dataset)
<div align="center"><img src="figure/lg02.jpg"  width="100%" /></div>

### 4.2 Provide a Point Cloud Map with Centimeter-Level of Precision

<!-- #### 3.2.1 HILTI SLAM Challenge
HBA has participated in [HILTI SLAM Challenge](https://hilti-challenge.com/) and achieved centimeter level of precision (millimeter level in some sequences). Currently, HBA ranked #1 on leaderboard of the [HILTI SLAM Challenge 2022](https://hilti-challenge.com/leader-board-2022.html) and #2 on leaderboard of HILTI SLAM Challenge 2023.

<!-- #### 3.2.2 MARSIM -->
[MARSIM](https://github.com/hku-mars/MARSIM) is a lightweight point-realistic simulator for LiDAR-based UAVs, to which **HBA** has contributed more than ten real-world point cloud maps with centimeter-level of precision.

## **5. Acknowledgements**
In the development of **HBA**, we stand on the state-of-the-art work: [BALM2](https://github.com/hku-mars/BALM).

## **6. License**
The source code is released under [GPLv2](LICENSE) license.

We are still working on improving the performance and reliability of our codes. For any technical issues, please contact us via email xliuaa@connect.hku.hk. For commercial use, please contact Dr. Fu Zhang fuzhang@hku.hk.
