/**
 * @file collector.cpp
 * @brief Data collector implementation for HBA extension project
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

#include "collector.hpp"
#include <pcl/filters/random_sample.h>
#include <pcl/common/common.h>
#include <pcl/common/centroid.h>
#include <boost/filesystem.hpp>
#include <ctime>
#include <iomanip>
#include <algorithm>

namespace hba_collecter {

HBADataCollector::HBADataCollector()
    : frame_count_(0),
      max_pose_buffer_size_(kMaxPoseBufferSize),
      total_points_collected_(0),
      total_poses_collected_(0) {
}

HBADataCollector::~HBADataCollector() {
  // 保存最终数据
  SaveData();
}

bool HBADataCollector::Initialize(ros::NodeHandle& nh) {
  nh_ = nh;

  // 获取参数
  nh_.param<std::string>("config/output_dir", output_dir_, "/home/noetic_gpu/fast_livo2_hba_data");
  nh_.param<double>("config/save_interval", save_interval_, 2.0);
  nh_.param<int>("config/max_points_per_frame", max_points_per_frame_, 10000);
  nh_.param<bool>("config/enable_filtering", enable_filtering_, true);
  nh_.param<int>("config/pcd_name_fill_num", pcd_name_fill_num_, 0);
  nh_.param<std::string>("common/lidar_pose_topic", lidar_pose_topic_, "/aft_mapped_to_init");
  nh_.param<std::string>("common/map_local_cloud_topic", map_local_cloud_topic_, "/cloud_registered");
  nh_.param<bool>("config/enable_transform_cloud_to_lidar_frame_", enable_transform_cloud_to_lidar_frame_, true);

  // 创建输出目录
  try {
    boost::filesystem::create_directories(output_dir_);
    boost::filesystem::create_directories(output_dir_ + "/pcd");
  } catch (const boost::filesystem::filesystem_error& e) {
    ROS_ERROR("[ERROR] 创建输出目录失败: %s", e.what());
    return false;
  }

  // 初始化时间
  start_time_ = ros::Time::now();
  last_save_time_ = ros::Time::now();

  // 订阅话题
  pose_sub_ = nh_.subscribe(lidar_pose_topic_, 1000,
                           &HBADataCollector::PoseCallback, this);
  pointcloud_sub_ = nh_.subscribe(map_local_cloud_topic_, 1000,
                                 &HBADataCollector::PointCloudCallback, this);

  // 定时器
  save_timer_ = nh_.createTimer(ros::Duration(10.0),
                               &HBADataCollector::PeriodicSaveCallback, this);

  ROS_INFO("[INFO] FAST-LIVO2数据收集器已启动");
  ROS_INFO("[INFO] 输出目录: %s", output_dir_.c_str());
  ROS_INFO("[INFO] 保存间隔: %.1f秒", save_interval_);
  ROS_INFO("[INFO] 每帧最大点数: %d", max_points_per_frame_);
  ROS_INFO("[INFO] 启用滤波: %s", enable_filtering_ ? "true" : "false");

  return true;
}

void HBADataCollector::PoseCallback(const nav_msgs::Odometry::ConstPtr& msg) {
  try {
    std::lock_guard<std::mutex> lock(data_mutex_);

    // 提取位置和姿态
    const auto& position = msg->pose.pose.position;
    const auto& orientation = msg->pose.pose.orientation;

    // 转换为HBA格式: [tx, ty, tz, qw, qx, qy, qz]
    std::vector<double> pose_data = {
        static_cast<double>(position.x),
        static_cast<double>(position.y),
        static_cast<double>(position.z),
        static_cast<double>(orientation.w),
        static_cast<double>(orientation.x),
        static_cast<double>(orientation.y),
        static_cast<double>(orientation.z)
    };

    // 记录时间戳和位姿数据
    PoseEntry pose_entry;
    pose_entry.timestamp = msg->header.stamp;
    pose_entry.pose_data = pose_data;

    // 添加到缓冲区
    pose_buffer_.push_back(pose_entry);

    // 限制缓冲区大小
    if (pose_buffer_.size() > max_pose_buffer_size_) {
      pose_buffer_.pop_front();
    }

    poses_.push_back(pose_data);
    total_poses_collected_++;

    // 每100个位姿打印一次进度
    if (total_poses_collected_ % 100 == 0) {
      ROS_INFO("[INFO] 已收集 %lu 个位姿", total_poses_collected_);
    }

  } catch (const std::exception& e) {
    ROS_ERROR("[ERROR] 处理位姿数据时出错: %s", e.what());
  }
}

void HBADataCollector::PointCloudCallback(const sensor_msgs::PointCloud2::ConstPtr& msg) {
  try {
    ros::Time current_time = ros::Time::now();//获取当前的时间
    ros::Time pointcloud_time = msg->header.stamp;//获取点云的时间

    // 检查是否需要保存
    if ((current_time - last_save_time_).toSec() < save_interval_) {
      return;
    }

    // 寻找时间最接近的位姿
    PoseEntry best_pose;
    double min_time_diff = std::numeric_limits<double>::max();//初始化最小时间差为最大值，数值为
    bool found_pose = false;

    {
      std::lock_guard<std::mutex> lock(data_mutex_);
      for (const auto& pose_entry : pose_buffer_) {
        double time_diff = std::abs((pointcloud_time - pose_entry.timestamp).toSec());
        if (time_diff < min_time_diff) {
          min_time_diff = time_diff;
          best_pose = pose_entry;
          found_pose = true;
        }
      }
    }

    // 如果找到合适的位姿（时间差小于阈值）
    if (found_pose && min_time_diff < kTimeSyncThreshold) {
      // 转换ROS点云消息为PCL格式
      pcl::PointCloud<pcl::PointXYZI>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZI>);
      pcl::fromROSMsg(*msg, *cloud);

      if(enable_transform_cloud_to_lidar_frame_)
      {
        // 坐标系转换：将点云从世界坐标系转换到雷达坐标系
        pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_transformed(new pcl::PointCloud<pcl::PointXYZI>);
        if (TransformPointCloudToLidarFrame(cloud, best_pose.pose_data, cloud_transformed)) {
          *cloud = *cloud_transformed;  // 使用变换后的点云
        } else {
          ROS_WARN("[WARNING] 点云坐标变换失败，使用原始点云");
        }
      }

      char format[256];
      sprintf(format, "%%s/pcd/%%0%dd.pcd", pcd_name_fill_num_);

      char filename[256];
      sprintf(filename, format, output_dir_.c_str(), frame_count_);

      bool success = SavePointCloudToPCD(cloud, filename);

      if (success) {
        std::lock_guard<std::mutex> lock(data_mutex_);
        // 将同步的位姿添加到同步列表
        sync_poses_.push_back(best_pose.pose_data);
        frame_count_++;
        last_save_time_ = current_time;

        if (frame_count_ % 10 == 0) {
          double elapsed_time = (current_time - start_time_).toSec();
          double rate = static_cast<double>(frame_count_) / elapsed_time;
          ROS_INFO("[INFO] 已收集 %d 帧点云，速率: %.2f 帧/秒", frame_count_, rate);
          ROS_INFO("[INFO] 同步位姿数量: %lu", sync_poses_.size());
        }
      }
    } else {
      ROS_WARN("[WARNING] 未找到时间同步的位姿，时间差: %.3f秒", min_time_diff);
    }

  } catch (const std::exception& e) {
    ROS_ERROR("[ERROR] 处理点云数据时出错: %s", e.what());
  }
}

void HBADataCollector::PeriodicSaveCallback(const ros::TimerEvent& event) {
  try {
    std::lock_guard<std::mutex> lock(data_mutex_);
    if (!poses_.empty()) {
      SavePosesToJson();
      ROS_INFO("[INFO] 定期保存: %lu 个位姿", poses_.size());
    }
  } catch (const std::exception& e) {
    ROS_ERROR("[ERROR] 定期保存时出错: %s", e.what());
  }
}

bool HBADataCollector::SavePointCloudToPCD(const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud,
                                          const std::string& filename) {
  try {
    if (cloud->empty()) {
      ROS_WARN("[WARNING] 接收到一帧空的点云，跳过保存: %s", filename.c_str());
      return false;
    }

    pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_to_save(new pcl::PointCloud<pcl::PointXYZI>);

    // 限制点数（如果启用）
    if (enable_filtering_ && static_cast<int>(cloud->size()) > max_points_per_frame_) {
      // 随机采样
      pcl::RandomSample<pcl::PointXYZI> sample;
      sample.setInputCloud(cloud);
      sample.setSample(max_points_per_frame_);
      sample.filter(*cloud_to_save);
    } else {
      *cloud_to_save = *cloud;
    }

    // 转换为带法向量和曲率的点云
    std::vector<Eigen::Vector3f> points;
    for (const auto& point : cloud_to_save->points) {
      points.emplace_back(point.x, point.y, point.z);
    }

    // 计算法向量和曲率
    auto normals = CalculateSimpleNormals(points);
    auto curvatures = CalculateSimpleCurvatures(points, normals);

    // 保存为PCD格式
    std::ofstream pcd_file(filename, std::ios::binary);
    if (!pcd_file.is_open()) {
      ROS_ERROR("[ERROR] 无法打开PCD文件: %s", filename.c_str());
      return false;
    }

    // 写入ASCII头部
    pcd_file << "# .PCD v0.7 - Point Cloud Data file format\n";
    pcd_file << "VERSION 0.7\n";
    pcd_file << "FIELDS x y z intensity normal_x normal_y normal_z curvature\n";
    pcd_file << "SIZE 4 4 4 4 4 4 4 4\n";
    pcd_file << "TYPE F F F F F F F F\n";
    pcd_file << "COUNT 1 1 1 1 1 1 1 1\n";
    pcd_file << "WIDTH 0\n";
    pcd_file << "HEIGHT 0\n";
    pcd_file << "VIEWPOINT 0 0 0 1 0 0 0\n";
    pcd_file << "POINTS " << cloud_to_save->size() << "\n";
    pcd_file << "DATA binary\n";

    // 写入二进制数据
    for (size_t i = 0; i < cloud_to_save->size(); ++i) {
      const auto& point = cloud_to_save->points[i];
      const auto& normal = normals[i];
      float curvature = curvatures[i];

      // 按照FIELDS顺序写入：x, y, z, intensity, normal_x, normal_y, normal_z, curvature
      float data[8] = {
          point.x, point.y, point.z, point.intensity,
          normal.x(), normal.y(), normal.z(), curvature
      };
      pcd_file.write(reinterpret_cast<char*>(data), sizeof(data));
    }

    pcd_file.close();

    total_points_collected_ += cloud_to_save->size();
    return true;

  } catch (const std::exception& e) {
    ROS_ERROR("[ERROR] 保存PCD文件时出错: %s", e.what());
    return false;
  }
}

std::vector<Eigen::Vector3f> HBADataCollector::CalculateSimpleNormals(
    const std::vector<Eigen::Vector3f>& points) {
  try {
    std::vector<Eigen::Vector3f> normals(points.size(), Eigen::Vector3f(0, 0, 1));

    if (points.size() < 3) {
      // 如果点数太少，返回默认法向量
      return normals;
    }

    // 简化的法向量计算：使用相邻点
    for (size_t i = 0; i < points.size(); ++i) {
      Eigen::Vector3f v1, v2;

      if (i == 0) {
        // 第一个点使用下一个点
        if (points.size() > 1) {
          v1 = points[1] - points[0];
          v2 = Eigen::Vector3f(0, 0, 1);  // 默认向上向量
        } else {
          v1 = Eigen::Vector3f(1, 0, 0);
          v2 = Eigen::Vector3f(0, 1, 0);
        }
      } else if (i == points.size() - 1) {
        // 最后一个点使用前一个点
        v1 = points[i] - points[i-1];
        v2 = Eigen::Vector3f(0, 0, 1);
      } else {
        // 中间点使用前后两个点
        v1 = points[i+1] - points[i];
        v2 = points[i] - points[i-1];
      }

      // 计算叉积得到法向量
      Eigen::Vector3f normal = v1.cross(v2);
      float norm = normal.norm();
      if (norm > 1e-6f) {
        normal.normalize();
      } else {
        normal = Eigen::Vector3f(0, 0, 1);  // 默认向上
      }

      normals[i] = normal;
    }

    return normals;

  } catch (const std::exception& e) {
    ROS_WARN("[WARNING] 计算法向量时出错: %s", e.what());
    // 返回默认法向量
    return std::vector<Eigen::Vector3f>(points.size(), Eigen::Vector3f(0, 0, 1));
  }
}

std::vector<float> HBADataCollector::CalculateSimpleCurvatures(
    const std::vector<Eigen::Vector3f>& points,
    const std::vector<Eigen::Vector3f>& normals) {
  try {
    std::vector<float> curvatures(points.size(), 0.0f);

    if (points.size() < 3) {
      return curvatures;
    }

    // 简化的曲率计算：基于相邻点的距离变化
    for (size_t i = 0; i < points.size(); ++i) {
      if (i == 0 || i == points.size() - 1) {
        curvatures[i] = 0.0f;
      } else {
        // 计算当前点到相邻点的距离
        float dist_prev = (points[i] - points[i-1]).norm();
        float dist_next = (points[i+1] - points[i]).norm();

        // 简化的曲率估计
        if (dist_prev > 1e-6f && dist_next > 1e-6f) {
          // 基于距离变化的曲率估计
          float curvature = std::abs(dist_next - dist_prev) / std::max(dist_prev, dist_next);
          curvatures[i] = std::min(curvature, 1.0f);  // 限制在[0,1]范围内
        } else {
          curvatures[i] = 0.0f;
        }
      }
    }

    return curvatures;

  } catch (const std::exception& e) {
    ROS_WARN("[WARNING] 计算曲率时出错: %s", e.what());
    return std::vector<float>(points.size(), 0.0f);
  }
}

bool HBADataCollector::TransformPointCloudToLidarFrame(const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud_in,
                                                      const std::vector<double>& pose_data,
                                                      pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud_out) {
  try {
    if (pose_data.size() != 7) {
      ROS_ERROR("[ERROR] 位姿数据格式不正确，期望7个元素(tx,ty,tz,qw,qx,qy,qz)");
      return false;
    }

    if (cloud_in->empty()) {
      ROS_WARN("[WARNING] 输入点云为空，无法进行坐标变换");
      return false;
    }

    // 提取位姿数据: tx, ty, tz, qw, qx, qy, qz
    double tx = pose_data[0];
    double ty = pose_data[1];
    double tz = pose_data[2];
    double qw = pose_data[3];
    double qx = pose_data[4];
    double qy = pose_data[5];
    double qz = pose_data[6];

    // 构造旋转矩阵（从四元数）
    Eigen::Quaterniond q(qw, qx, qy, qz);
    Eigen::Matrix3d R = q.toRotationMatrix();

    // 构造平移向量
    Eigen::Vector3d t(tx, ty, tz);

    // 构造变换矩阵 T_world_to_lidar (世界坐标系到雷达坐标系的变换)
    Eigen::Matrix4d T_world_to_lidar = Eigen::Matrix4d::Identity();
    T_world_to_lidar.block<3,3>(0,0) = R;
    T_world_to_lidar.block<3,1>(0,3) = t;

    // 由于我们需要将点云从世界坐标系转换到雷达坐标系，需要使用变换矩阵的逆
    Eigen::Matrix4d T_lidar_to_world = T_world_to_lidar.inverse();

    // 初始化输出点云
    cloud_out->clear();
    cloud_out->header = cloud_in->header;
    cloud_out->is_dense = cloud_in->is_dense;
    cloud_out->resize(cloud_in->size());

    // 对每个点进行坐标变换
    for (size_t i = 0; i < cloud_in->size(); ++i) {
      const auto& point_in = cloud_in->points[i];
      auto& point_out = cloud_out->points[i];

      // 构造齐次坐标
      Eigen::Vector4d point_homogeneous(point_in.x, point_in.y, point_in.z, 1.0);

      // 应用变换
      Eigen::Vector4d transformed_point = T_lidar_to_world * point_homogeneous;

      // 保存变换后的点
      point_out.x = static_cast<float>(transformed_point.x());
      point_out.y = static_cast<float>(transformed_point.y());
      point_out.z = static_cast<float>(transformed_point.z());
      point_out.intensity = point_in.intensity;  // 强度保持不变
    }

    ROS_DEBUG("[DEBUG] 成功将 %lu 个点从世界坐标系转换到雷达坐标系", cloud_in->size());
    return true;

  } catch (const std::exception& e) {
    ROS_ERROR("[ERROR] 点云坐标变换时出错: %s", e.what());
    return false;
  }
}




/**
 * @brief 保存同步位姿数据到JSON文件
 *        将与点云一一对应的同步位姿数据（tx ty tz qw qx qy qz）保存为HBA期望的文本格式，并自动备份原有文件。
 *
 * @return bool 保存成功返回true，失败返回false
 */
bool HBADataCollector::SavePosesToJson() {
  try {
    std::string pose_filename = output_dir_ + "/pose.json";

    // 使用同步的位姿数据，确保与点云一一对应
    const auto& poses_to_save = sync_poses_;

    if (poses_to_save.empty()) {
      ROS_WARN("[WARNING] 没有成功同步的位姿数据可保存,需要检查同步是否成功;是否有发布位姿数据的话题;");
      return false;
    }

    // 创建备份文件
    std::string backup_filename = pose_filename + ".backup";
    if (boost::filesystem::exists(pose_filename)) {
      boost::filesystem::rename(pose_filename, backup_filename);
    }

    // 保存为HBA期望的文本格式: tx ty tz qw qx qy qz
    std::ofstream pose_file(pose_filename);
    if (!pose_file.is_open()) {
      ROS_ERROR("[ERROR] 无法打开位姿文件: %s", pose_filename.c_str());
      return false;
    }

    // 保存位姿数据
    for (const auto& pose : poses_to_save) {
      if (pose.size() == 7) {
        pose_file << std::fixed << std::setprecision(6)
                  << pose[0] << " " << pose[1] << " " << pose[2] << " "
                  << pose[3] << " " << pose[4] << " " << pose[5] << " " << pose[6] << "\n";
      }
      else {
        ROS_WARN("[WARNING] 位姿数据格式不正确,数量不为7");
      }
    }

    // 关闭文件
    pose_file.close();

    ROS_INFO("[OK] 同步位姿数据已保存到: %s", pose_filename.c_str());
    ROS_INFO("[INFO] 保存了 %lu 个同步位姿", poses_to_save.size());

    return true;

  } catch (const std::exception& e) {
    ROS_ERROR("[ERROR] 保存位姿数据时出错: %s", e.what());
    return false;
  }
}

bool HBADataCollector::SaveCollectionInfo() {
  try {
    Json::Value info;
    double elapsed_time = (ros::Time::now() - start_time_).toSec();

    info["collection_time"] = std::to_string(std::time(nullptr));
    info["total_frames"] = frame_count_;
    info["total_poses"] = static_cast<int>(poses_.size());
    info["total_points"] = static_cast<int>(total_points_collected_);
    info["elapsed_time_seconds"] = elapsed_time;
    info["save_interval"] = save_interval_;
    info["max_points_per_frame"] = max_points_per_frame_;
    info["enable_filtering"] = enable_filtering_;

    std::string info_filename = output_dir_ + "/collection_info.json";
    std::ofstream info_file(info_filename);
    if (!info_file.is_open()) {
      ROS_ERROR("[ERROR] 无法打开收集信息文件: %s", info_filename.c_str());
      return false;
    }

    Json::StyledWriter writer;
    info_file << writer.write(info);
    info_file.close();

    ROS_INFO("[OK] 收集信息已保存到: %s", info_filename.c_str());

    return true;

  } catch (const std::exception& e) {
    ROS_ERROR("[ERROR] 保存收集信息时出错: %s", e.what());
    return false;
  }
}

void HBADataCollector::PrintStatistics() {
  double elapsed_time = (ros::Time::now() - start_time_).toSec();
  double frame_rate = static_cast<double>(frame_count_) / elapsed_time;
  double pose_rate = static_cast<double>(poses_.size()) / elapsed_time;

  ROS_INFO("==================================================");
  ROS_INFO("数据收集统计信息:");
  ROS_INFO("  总运行时间: %.2f 秒", elapsed_time);
  ROS_INFO("  收集帧数: %d", frame_count_);
  ROS_INFO("  收集位姿数: %lu", poses_.size());
  ROS_INFO("  总点数: %lu", total_points_collected_);
  ROS_INFO("  平均帧率: %.2f 帧/秒", frame_rate);
  ROS_INFO("  平均位姿率: %.2f 位姿/秒", pose_rate);
  ROS_INFO("  输出目录: %s", output_dir_.c_str());
  ROS_INFO("==================================================");
}

bool HBADataCollector::Run() {
  ros::Rate rate(10);  // 10Hz

  try {
    while (ros::ok()) {
      ros::spinOnce();
      rate.sleep();
    }
  } catch (const std::exception& e) {
    ROS_INFO("[INFO] 收到中断信号，正在保存数据...");
  }

  return SaveData();
}

bool HBADataCollector::SaveData() {
  try {
    std::lock_guard<std::mutex> lock(data_mutex_);

    bool success = true;
    success &= SavePosesToJson();
    success &= SaveCollectionInfo();

    // 打印统计信息
    PrintStatistics();

    ROS_INFO("[OK] 数据收集完成！");
    ROS_INFO("[INFO] 共收集 %d 帧点云和 %lu 个同步位姿", frame_count_, sync_poses_.size());
    ROS_INFO("[INFO] 原始位姿数量: %lu", poses_.size());
    if (!poses_.empty()) {
      double sync_rate = static_cast<double>(sync_poses_.size()) / poses_.size() * 100.0;
      ROS_INFO("[INFO] 同步率: %.1f%%", sync_rate);
    }

    return success;

  } catch (const std::exception& e) {
    ROS_ERROR("[ERROR] 保存数据时出错: %s", e.what());
    return false;
  }
}

}  // namespace hba_collecter




/**
 * @brief 主函数
 *        程序的入口点，负责初始化ROS节点和启动数据收集器
 *
 * @param argc 命令行参数数量
 * @param argv 命令行参数数组
 * @return int 程序退出状态，0表示成功，非0表示失败
 */
int main(int argc, char** argv) {
  // 初始化ROS节点
  ros::init(argc, argv, "hba_data_creator");
  ros::NodeHandle nh("~");

  ROS_INFO("[INFO] 启动FAST-LIVO2数据收集器节点");

  try {
    // 创建数据收集器对象
    hba_collecter::HBADataCollector collector;

    // 初始化数据收集器
    if (!collector.Initialize(nh)) {
      ROS_ERROR("[ERROR] 数据收集器初始化失败");
      return EXIT_FAILURE;
    }

    ROS_INFO("[OK] 数据收集器初始化成功");

    // 启动数据收集
    if (!collector.Run()) {
      ROS_ERROR("[ERROR] 数据收集器运行失败");
      return EXIT_FAILURE;
    }

    ROS_INFO("[OK] 数据收集器启动成功");

    // 进入ROS消息循环
    ROS_INFO("[INFO] 进入ROS消息循环，等待数据...");
    ros::spin();

  } catch (const std::exception& e) {
    ROS_ERROR("[ERROR] 发生异常: %s", e.what());
    return EXIT_FAILURE;
  } catch (...) {
    ROS_ERROR("[ERROR] 发生未知异常");
    return EXIT_FAILURE;
  }

  ROS_INFO("[OK] 程序正常退出");
  return EXIT_SUCCESS;
}

