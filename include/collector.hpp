/**
 * @file collector.hpp
 * @brief Data collector header file for HBA extension project
 *
 * This file is part of the HBA extension project, which is based on the
 * original HBA project by HKU-MARS Lab.
 *
 * Original authors:
 * - Xiyuan Liu (xliuaa@connect.hku.hk)
 * - Zheng Liu
 * - Fanze Kong
 * - Fu Zhang (fuzhang@hku.hk)
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 2 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program. If not, see <https://www.gnu.org/licenses/>.
 */

#ifndef COLLECTOR_HPP_
#define COLLECTOR_HPP_

#include <ros/ros.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/PointCloud2.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/io/pcd_io.h>
#include <pcl_conversions/pcl_conversions.h>
#include <Eigen/Dense>
#include <mutex>
#include <vector>
#include <string>
#include <deque>
#include <json/json.h>
#include <fstream>

namespace hba_collecter {

/**
 * @brief FAST-LIVO2数据收集器类
 *        用于收集FAST-LIVO2的位姿和点云数据，并转换为HBA格式
 */
class HBADataCollector {
 public:

  HBADataCollector();

  ~HBADataCollector();

  bool Initialize(ros::NodeHandle& nh);

  bool Run();

  bool SaveData();

 private:

  void PoseCallback(const nav_msgs::Odometry::ConstPtr& msg);

  void PointCloudCallback(const sensor_msgs::PointCloud2::ConstPtr& msg);

  void PeriodicSaveCallback(const ros::TimerEvent& event);

  bool SavePointCloudToPCD(const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud,
                          const std::string& filename);

  bool TransformPointCloudToLidarFrame(const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud_in,
                                       const std::vector<double>& pose_data,
                                       pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud_out);

  std::vector<Eigen::Vector3f> CalculateSimpleNormals(
      const std::vector<Eigen::Vector3f>& points);

  std::vector<float> CalculateSimpleCurvatures(
      const std::vector<Eigen::Vector3f>& points,
      const std::vector<Eigen::Vector3f>& normals);

  bool SavePosesToJson();

  bool SaveCollectionInfo();

  void PrintStatistics();

  // ROS相关
  ros::Subscriber pose_sub_;
  ros::Subscriber pointcloud_sub_;
  ros::Timer save_timer_;
  ros::NodeHandle nh_;

  // 参数
  std::string output_dir_;
  double save_interval_;
  int max_points_per_frame_;
  bool enable_filtering_;
  int pcd_name_fill_num_;
  std::string lidar_pose_topic_;
  std::string map_local_cloud_topic_;
  bool  enable_transform_cloud_to_lidar_frame_;

  // 数据存储
  std::vector<std::vector<double>> poses_;           // 原始位姿数据
  std::vector<std::vector<double>> sync_poses_;      // 与点云同步的位姿数据
  int frame_count_;
  ros::Time last_save_time_;
  ros::Time start_time_;

  // 同步相关
  struct PoseEntry {
    ros::Time timestamp;
    std::vector<double> pose_data;
  };
  std::deque<PoseEntry> pose_buffer_;
  size_t max_pose_buffer_size_;

  // 统计信息
  size_t total_points_collected_;
  size_t total_poses_collected_;

  // 线程安全
  std::mutex data_mutex_;

  // 常量
  static constexpr double kTimeSyncThreshold = 0.1;  // 时间同步阈值(秒)
  static constexpr size_t kMaxPoseBufferSize = 100;  // 最大位姿缓冲区大小
};

}  // namespace hba_collecter

#endif  // HBA_DATA_COLLECTOR_HPP_
