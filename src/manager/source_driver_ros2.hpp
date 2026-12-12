/************************************************************************************************
  Copyright(C)2023 Hesai Technology Co., Ltd.
  All code in this repository is released under the terms of the following [Modified BSD License.]
  Modified BSD License:
  Redistribution and use in source and binary forms,with or without modification,are permitted 
  provided that the following conditions are met:
  *Redistributions of source code must retain the above copyright notice,this list of conditions 
   and the following disclaimer.
  *Redistributions in binary form must reproduce the above copyright notice,this list of conditions and 
   the following disclaimer in the documentation and/or other materials provided with the distribution.
  *Neither the names of the University of Texas at Austin,nor Austin Robot Technology,nor the names of 
   other contributors maybe used to endorse or promote products derived from this software without 
   specific prior written permission.
  THIS SOFTWARE IS PROVIDED BY THE COPYRIGH THOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED 
  WARRANTIES,INCLUDING,BUT NOT LIMITED TO,THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A 
  PARTICULAR PURPOSE ARE DISCLAIMED.IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR 
  ANY DIRECT,INDIRECT,INCIDENTAL,SPECIAL,EXEMPLARY,OR CONSEQUENTIAL DAMAGES(INCLUDING,BUT NOT LIMITED TO,
  PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;LOSS OF USE,DATA,OR PROFITS;OR BUSINESS INTERRUPTION)HOWEVER 
  CAUSED AND ON ANY THEORY OF LIABILITY,WHETHER IN CONTRACT,STRICT LIABILITY,OR TORT(INCLUDING NEGLIGENCE 
  OR OTHERWISE)ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE,EVEN IF ADVISED OF THE POSSIBILITY OF 
  SUCHDAMAGE.
************************************************************************************************/

/*
 * File: source_driver_ros2.hpp
 * Author: Zhang Yu <zhangyu@hesaitech.com>
 * Description: Source Driver for ROS2
 * Created on June 12, 2023, 10:46 AM
 */

#pragma once
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/u_int8_multi_array.hpp>
#include <std_msgs/msg/float64.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rcl_interfaces/msg/integer_range.hpp>
#include <algorithm>
#include <sensor_msgs/msg/imu.hpp>
#include <sstream>
#include <hesai_ros_driver/msg/udp_frame.hpp>
#include <hesai_ros_driver/msg/udp_packet.hpp>
#include <hesai_ros_driver/msg/ptp.hpp>
#include <hesai_ros_driver/msg/firetime.hpp>
#include <hesai_ros_driver/msg/loss_packet.hpp>

#include <fstream>
#include <limits>
#include <memory>
#include <chrono>
#include <string>
#include <functional>
#include <mutex>
#include <vector>
#include <condition_variable>
#include <thread>
#include <utility>
#include <boost/thread.hpp>
#include "source_drive_common.hpp"

class SourceDriver
{
public:
  typedef std::shared_ptr<SourceDriver> Ptr;
  // Initialize some necessary configuration parameters, create ROS nodes, and register callback functions
  virtual void Init(const YAML::Node& config);
  // Start working
  virtual void Start();
  // Stop working
  virtual void Stop();
  virtual ~SourceDriver();
  SourceDriver(SourceType src_type) {};
  void SpinRos2(){rclcpp::spin(this->node_ptr_);}
  void SetExternalNode(std::shared_ptr<rclcpp::Node> node) { node_ptr_ = node; external_node_ = true; }
  // Live control of the JT128 noise gate (see DecoderParam::noise_level_filter):
  // ROS parameter "<ros_frame_id>.noise_level_filter", integer 0..64, 64 = off.
  void SetNoiseLevelFilter(int level);
  // The settings stored in the lidar, as (name, value) in the order of the PTC Get
  // Config Info payload: spin_rate, sync_enable, sync_angle, clock_source, udp_seq,
  // trigger_method, return_mode, standby_mode.
  typedef std::vector<std::pair<std::string, int>> LidarConfig;
  // False when the payload is shorter than these fields.
  static bool ParseLidarConfig(const u8Array_t& payload, LidarConfig& config);
  // The value of a setting, -1 when the config does not hold it.
  static int LidarConfigValue(const LidarConfig& config, const std::string& name);
  std::shared_ptr<rclcpp::Node> node_ptr_;
  // The cloud of the scan being received: the parser builds it when the scan ends
  // and it is published as it is (see ArmOrganizedTarget). Declared ahead of the
  // driver so that it outlives the thread that writes to it.
  std::vector<uint8_t> organized_cloud_;
  std::shared_ptr<HesaiLidarSdk<LidarPointXYZIRT>> driver_ptr_;

protected:
  // Save Correction file subscribed by "ros_recv_correction_topic"
  void RecieveCorrection(const std_msgs::msg::UInt8MultiArray::SharedPtr msg);
  // Save packets subscribed by 'ros_recv_packet_topic'
  void RecievePacket(const hesai_ros_driver::msg::UdpFrame::SharedPtr msg);
  // Used to publish point clouds through 'ros_send_point_cloud_topic'
  void SendPointCloud(const LidarDecodedFrame<LidarPointXYZIRT>& msg);
  void ArmOrganizedTarget(uint32_t n_rings, uint32_t n_cols);
  // Used to publish the original pcake through 'ros_send_packet_topic'
  void SendPacket(const UdpFrame_t&  ros_msg, double timestamp);
  // Used to publish the Correction file through 'ros_send_correction_topic'
  void SendCorrection(const u8Array_t& msg);
  // Used to publish the imu packet
  void SendImuConfig(const LidarImuData& msg);

  // Convert ptp lock offset, status into ROS message
  hesai_ros_driver::msg::Ptp ToRosMsg(const uint8_t& ptp_lock_offset, const u8Array_t& ptp_status);
  // Convert packet loss condition into ROS message
  hesai_ros_driver::msg::LossPacket ToRosMsg(const uint32_t& total_packet_count, const uint32_t& total_packet_loss_count);
  // Convert correction string into ROS messages
  std_msgs::msg::UInt8MultiArray ToRosMsg(const u8Array_t& correction_string);
  // Convert double[512] to float64[512]
  hesai_ros_driver::msg::Firetime ToRosMsg(const double *firetime_correction_);
  // Convert point clouds into ROS messages
  sensor_msgs::msg::PointCloud2 ToRosMsg(const LidarDecodedFrame<LidarPointXYZIRT>& frame, const std::string& frame_id);
  // Convert packets into ROS messages
  hesai_ros_driver::msg::UdpFrame ToRosMsg(const UdpFrame_t& ros_msg, double timestamp);
  // Convert imu, imu into ROS message
  sensor_msgs::msg::Imu ToRosMsg(const LidarImuData& firetime_correction_);
  // Convert Linear Acceleration from g to m/s^2
  double From_g_To_ms2(double g);
  // Convert Angular Velocity from degree/s to radian/s
  double From_degs_To_rads(double degree);
  std::string frame_id_;

  rclcpp::Subscription<std_msgs::msg::UInt8MultiArray>::SharedPtr crt_sub_;
  rclcpp::Subscription<hesai_ros_driver::msg::UdpFrame>::SharedPtr pkt_sub_;
  rclcpp::Publisher<hesai_ros_driver::msg::UdpFrame>::SharedPtr pkt_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8MultiArray>::SharedPtr crt_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;

  //spin thread while recieve data from ROS topic
  boost::thread* subscription_spin_thread_;
  bool external_node_ = false;
  std::string noise_level_param_name_;
  rclcpp::node_interfaces::PostSetParametersCallbackHandle::SharedPtr noise_level_cb_handle_;
  double ptp_utc_tai_offset = 0;

  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr delay_pub_;
  rclcpp::TimerBase::SharedPtr delay_timer_;
  std::vector<double> delay_samples_;
  std::mutex delay_mutex_;

  // Lidar settings the driver keeps as the launch file wants them. A lidar left at the
  // Hesai defaults (phase lock off, angle-based trigger) streams at the right rate, so
  // nothing shows it, but it scans every 100.3 ms and slides through the scans of the
  // lidars locked on the PTP clock. Over the driver's PTC session, once it is open and
  // then every lidar_config.poll_period seconds, the settings are read (Get Config
  // Info), the wanted ones that differ are written (Set Trigger Method, Set Sync
  // Angle) and read back, and the result is latched on ~/lidar_config.
  // ROS parameters, read at start, -1 leaves the lidar's setting as it is:
  //   lidar_config.sync_enable     phase lock, 0 off, 1 on
  //   lidar_config.sync_angle      phase lock angle, in 0.01 deg, 0 to 35999
  //   lidar_config.trigger_method  0 angle-based, 1 time-based
  //   lidar_config.poll_period     seconds between two reads, 0 or less turns them off
  void StartLidarConfigPoll(const DriverParam& driver_param);
  void StopLidarConfigPoll();
  void LidarConfigPollLoop();
  // The driver's PTC client once it is open, else null.
  std::shared_ptr<PtcClient> OpenPtcClient();
  // False when the PTC session is not open or the lidar did not answer.
  bool ReadLidarConfig(LidarConfig& config);
  // The wanted settings the lidar does not have, as "name=value (wanted value)".
  std::vector<std::string> LidarConfigDifferences(const LidarConfig& config) const;
  // Writes the wanted settings that differ from config to the lidar.
  void WriteLidarConfig(const LidarConfig& config);
  void PublishLidarConfig(bool read_ok, const LidarConfig& config, const std::vector<std::string>& differences);
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticStatus>::SharedPtr lidar_config_pub_;
  std::thread lidar_config_thread_;
  std::mutex lidar_config_mutex_;
  std::condition_variable lidar_config_cv_;
  bool lidar_config_stop_ = false;
  double lidar_config_poll_period_ = 60.0;
  int wanted_sync_enable_ = -1;
  int wanted_sync_angle_ = -1;
  int wanted_trigger_method_ = -1;
  std::string device_ip_address_;
};
inline void SourceDriver::Init(const YAML::Node& config)
{
  DriverParam driver_param;
  DriveYamlParam yaml_param;
  yaml_param.GetDriveYamlParam(config, driver_param);
  frame_id_ = driver_param.input_param.frame_id;
  ptp_utc_tai_offset = driver_param.input_param.ptp_utc_tai_offset;

  if (!node_ptr_) {
    node_ptr_.reset(new rclcpp::Node("hesai_ros_driver_node"));
  }
  if (driver_param.input_param.send_point_cloud_ros) {
    pub_ = node_ptr_->create_publisher<sensor_msgs::msg::PointCloud2>(driver_param.input_param.ros_send_point_topic, rclcpp::SensorDataQoS());
  }
  delay_pub_ = node_ptr_->create_publisher<std_msgs::msg::Float64>("~/delay", 10);
  delay_timer_ = node_ptr_->create_wall_timer(std::chrono::seconds(1), [this]() {
    std::lock_guard<std::mutex> lock(delay_mutex_);
    if (delay_samples_.empty()) return;
    double sum = 0.0;
    for (double s : delay_samples_) sum += s;
    std_msgs::msg::Float64 msg;
    msg.data = sum / delay_samples_.size();
    delay_pub_->publish(msg);
    delay_samples_.clear();
  });
  if (driver_param.input_param.source_type == DATA_FROM_LIDAR) {
    if (driver_param.input_param.ros_send_correction_topic != NULL_TOPIC) {
      crt_pub_ = node_ptr_->create_publisher<std_msgs::msg::UInt8MultiArray>(driver_param.input_param.ros_send_correction_topic, 10);
    }
  }
  if (driver_param.input_param.send_packet_ros && driver_param.input_param.source_type != DATA_FROM_ROS_PACKET) {
    pkt_pub_ = node_ptr_->create_publisher<hesai_ros_driver::msg::UdpFrame>(driver_param.input_param.ros_send_packet_topic, 10);
  }

  if (driver_param.input_param.source_type == DATA_FROM_ROS_PACKET) {
    pkt_sub_ = node_ptr_->create_subscription<hesai_ros_driver::msg::UdpFrame>(driver_param.input_param.ros_recv_packet_topic, 10, 
    std::bind(&SourceDriver::RecievePacket, this, std::placeholders::_1));
  if (driver_param.input_param.ros_recv_correction_topic != NULL_TOPIC) {    
    crt_sub_ = node_ptr_->create_subscription<std_msgs::msg::UInt8MultiArray>(driver_param.input_param.ros_recv_correction_topic, 10, 
    std::bind(&SourceDriver::RecieveCorrection, this, std::placeholders::_1));
  }
    driver_param.decoder_param.enable_udp_thread = false;
    if (!external_node_) {
      subscription_spin_thread_ = new boost::thread(boost::bind(&SourceDriver::SpinRos2,this));
    }
  }
  imu_pub_ = node_ptr_->create_publisher<sensor_msgs::msg::Imu>(driver_param.input_param.ros_send_imu_topic, 10);
  
  driver_ptr_.reset(new HesaiLidarSdk<LidarPointXYZIRT>());
  driver_param.decoder_param.enable_parser_thread = true;
  // driver_ptr_->RegRecvCallback(std::bind(&SourceDriver::SendPointCloud, this, std::placeholders::_1));
  driver_ptr_->RegRecvCallback([this](const hesai::lidar::LidarDecodedFrame<hesai::lidar::LidarPointXYZIRT>& frame) {  
    this->SendPointCloud(frame);  
  });  
  if(driver_param.input_param.send_packet_ros && driver_param.input_param.source_type != DATA_FROM_ROS_PACKET){
    driver_ptr_->RegRecvCallback(std::bind(&SourceDriver::SendPacket, this, std::placeholders::_1, std::placeholders::_2)) ;
  }
  if (driver_param.input_param.source_type == DATA_FROM_LIDAR) {
    if (driver_param.input_param.ros_send_correction_topic != NULL_TOPIC) {
      driver_ptr_->RegRecvCallback(std::bind(&SourceDriver::SendCorrection, this, std::placeholders::_1));
    }
  } 
  driver_ptr_->RegRecvCallback(std::bind(&SourceDriver::SendImuConfig, this, std::placeholders::_1));
  if (!driver_ptr_->Init(driver_param))
  {
    std::cout << "Driver Initialize Error...." << std::endl;
    exit(-1);
  }

  // Per-lidar ROS parameter for the noise gate. The YAML value seeds the
  // default; a launch-time override or a later `ros2 param set` takes effect on
  // the next packet without restarting the driver. The integer_range descriptor
  // makes rclcpp reject anything outside 0..64 before the post-set callback runs.
  noise_level_param_name_ = frame_id_ + ".noise_level_filter";
  {
    rcl_interfaces::msg::ParameterDescriptor desc;
    desc.description = "Drop returns whose sensor noiseLevel (JT128 weightFactor low 6 bits, 0..63) is >= this value; 64 disables the gate";
    rcl_interfaces::msg::IntegerRange range;
    range.from_value = 0; range.to_value = 64; range.step = 1;
    desc.integer_range.push_back(range);
    int level = driver_param.decoder_param.noise_level_filter;
    if (node_ptr_->has_parameter(noise_level_param_name_)) {
      level = static_cast<int>(node_ptr_->get_parameter(noise_level_param_name_).as_int());
    } else {
      level = static_cast<int>(node_ptr_->declare_parameter<int>(noise_level_param_name_, level, desc));
    }
    SetNoiseLevelFilter(level);
  }
  noise_level_cb_handle_ = node_ptr_->add_post_set_parameters_callback(
    [this](const std::vector<rclcpp::Parameter>& params) {
      for (const auto& p : params) {
        if (p.get_name() == noise_level_param_name_) SetNoiseLevelFilter(static_cast<int>(p.as_int()));
      }
    });

  StartLidarConfigPoll(driver_param);
}

inline void SourceDriver::StartLidarConfigPoll(const DriverParam& driver_param)
{
  // only a live lidar with a PTC session has settings to read
  if (driver_param.input_param.source_type != DATA_FROM_LIDAR || !driver_param.input_param.is_use_ptc) {
    return;
  }
  // an out-of-range wanted value is ignored: the driver must still start
  const auto wanted = [this](const std::string& name, int max) {
    if (!node_ptr_->has_parameter(name)) {
      rcl_interfaces::msg::ParameterDescriptor desc;
      desc.description = "Value the driver writes to the lidar when the lidar's differs; -1 leaves the lidar's";
      desc.read_only = true;
      node_ptr_->declare_parameter<int>(name, -1, desc);
    }
    const int value = static_cast<int>(node_ptr_->get_parameter(name).as_int());
    if (value < -1 || value > max) {
      RCLCPP_ERROR(node_ptr_->get_logger(), "%s: %s = %d is not in -1..%d, the lidar's setting is left as it is",
                   frame_id_.c_str(), name.c_str(), value, max);
      return -1;
    }
    return value;
  };
  wanted_sync_enable_ = wanted("lidar_config.sync_enable", 1);
  wanted_sync_angle_ = wanted("lidar_config.sync_angle", 35999);
  wanted_trigger_method_ = wanted("lidar_config.trigger_method", 1);
  const std::string period_param_name = "lidar_config.poll_period";
  if (!node_ptr_->has_parameter(period_param_name)) {
    rcl_interfaces::msg::ParameterDescriptor desc;
    desc.description = "Seconds between two reads of the lidar's stored settings (PTC Get Config Info), "
                       "published on ~/lidar_config; 0 or less turns the reads and the writes off";
    desc.read_only = true;
    node_ptr_->declare_parameter<double>(period_param_name, lidar_config_poll_period_, desc);
  }
  lidar_config_poll_period_ = node_ptr_->get_parameter(period_param_name).as_double();
  if (lidar_config_poll_period_ <= 0.0) {
    return;
  }
  device_ip_address_ = driver_param.input_param.device_ip_address;
  // latched: a node that starts after the driver still gets the last settings read
  lidar_config_pub_ = node_ptr_->create_publisher<diagnostic_msgs::msg::DiagnosticStatus>(
    "~/lidar_config", rclcpp::QoS(1).reliable().transient_local());
  lidar_config_thread_ = std::thread(&SourceDriver::LidarConfigPollLoop, this);
}

inline void SourceDriver::StopLidarConfigPoll()
{
  {
    std::lock_guard<std::mutex> lock(lidar_config_mutex_);
    lidar_config_stop_ = true;
  }
  lidar_config_cv_.notify_all();
  if (lidar_config_thread_.joinable()) {
    lidar_config_thread_.join();
  }
}

inline bool SourceDriver::ParseLidarConfig(const u8Array_t& payload, LidarConfig& config)
{
  // Get Config Info payload, big endian: ip, mask, gateway and destination ip (4 bytes
  // each), destination port and gnss port (2 each), then the fields below. Read on
  // JT128 firmware 15.AF.B0.00.02.Y; the same offsets are in the JT128 TCP API.
  constexpr size_t kSpinRate = 20, kSyncEnable = 22, kSyncAngle = 23, kClockSource = 29, kUdpSeq = 30,
                   kTriggerMethod = 31, kReturnMode = 32, kStandbyMode = 33;
  if (payload.size() <= kStandbyMode) {
    return false;
  }
  const auto u16 = [&payload](size_t at) { return (payload[at] << 8) | payload[at + 1]; };
  config = {
    {"spin_rate", u16(kSpinRate)},
    {"sync_enable", payload[kSyncEnable]},
    {"sync_angle", u16(kSyncAngle)},
    {"clock_source", payload[kClockSource]},
    {"udp_seq", payload[kUdpSeq]},
    {"trigger_method", payload[kTriggerMethod]},
    {"return_mode", payload[kReturnMode]},
    {"standby_mode", payload[kStandbyMode]},
  };
  return true;
}

inline int SourceDriver::LidarConfigValue(const LidarConfig& config, const std::string& name)
{
  for (const auto& setting : config) {
    if (setting.first == name) return setting.second;
  }
  return -1;
}

inline std::shared_ptr<PtcClient> SourceDriver::OpenPtcClient()
{
  // the SDK creates the PTC client on its init thread, before it sets this flag
  if (!driver_ptr_ || !driver_ptr_->lidar_ptr_ || !driver_ptr_->lidar_ptr_->init_finish_[FaultMessParse]) {
    return nullptr;
  }
  const std::shared_ptr<PtcClient> ptc = driver_ptr_->lidar_ptr_->ptc_client_;
  return ptc && ptc->IsOpen() ? ptc : nullptr;
}

inline bool SourceDriver::ReadLidarConfig(LidarConfig& config)
{
  const std::shared_ptr<PtcClient> ptc = OpenPtcClient();
  if (!ptc) {
    return false;
  }
  constexpr uint8_t kPTCGetConfigInfo = 0x08;
  u8Array_t request, payload;
  return ptc->QueryCommand(request, payload, kPTCGetConfigInfo) == 0 && ParseLidarConfig(payload, config);
}

inline std::vector<std::string> SourceDriver::LidarConfigDifferences(const LidarConfig& config) const
{
  std::vector<std::string> differences;
  const auto compare = [&](const std::string& name, int wanted) {
    const int value = LidarConfigValue(config, name);
    if (wanted >= 0 && value != wanted) {
      differences.push_back(name + "=" + std::to_string(value) + " (wanted " + std::to_string(wanted) + ")");
    }
  };
  compare("sync_enable", wanted_sync_enable_);
  compare("sync_angle", wanted_sync_angle_);
  compare("trigger_method", wanted_trigger_method_);
  return differences;
}

inline void SourceDriver::WriteLidarConfig(const LidarConfig& config)
{
  const std::shared_ptr<PtcClient> ptc = OpenPtcClient();
  if (!ptc) {
    return;
  }
  if (wanted_trigger_method_ >= 0 && LidarConfigValue(config, "trigger_method") != wanted_trigger_method_) {
    constexpr uint8_t kPTCSetTriggerMethod = 0x1B;
    u8Array_t request{static_cast<uint8_t>(wanted_trigger_method_)}, response;
    ptc->QueryCommand(request, response, kPTCSetTriggerMethod);
  }
  // Set Sync Angle writes the phase lock and its angle together: the one that is not
  // wanted keeps the lidar's value
  const int sync_enable = LidarConfigValue(config, "sync_enable");
  const int sync_angle = LidarConfigValue(config, "sync_angle");
  const int new_sync_enable = wanted_sync_enable_ >= 0 ? wanted_sync_enable_ : sync_enable;
  const int new_sync_angle = wanted_sync_angle_ >= 0 ? wanted_sync_angle_ : sync_angle;
  if (new_sync_enable != sync_enable || new_sync_angle != sync_angle) {
    ptc->SetSyncAngle(static_cast<uint8_t>(new_sync_enable), static_cast<uint16_t>(new_sync_angle));
  }
}

inline void SourceDriver::PublishLidarConfig(bool read_ok, const LidarConfig& config,
                                             const std::vector<std::string>& differences)
{
  diagnostic_msgs::msg::DiagnosticStatus msg;
  msg.name = frame_id_;
  msg.hardware_id = device_ip_address_;
  std::string summary;
  for (const auto& setting : config) {
    diagnostic_msgs::msg::KeyValue kv;
    kv.key = setting.first;
    kv.value = std::to_string(setting.second);
    msg.values.push_back(kv);
    summary += (summary.empty() ? "" : " ") + kv.key + "=" + kv.value;
  }
  if (!read_ok) {
    msg.level = diagnostic_msgs::msg::DiagnosticStatus::STALE;
    msg.message = "settings not read from the lidar (PTC)";
    RCLCPP_WARN(node_ptr_->get_logger(), "%s lidar config (%s): no answer to PTC Get Config Info",
                frame_id_.c_str(), device_ip_address_.c_str());
  } else if (!differences.empty()) {
    std::string kept;
    for (const auto& difference : differences) kept += (kept.empty() ? "" : ", ") + difference;
    msg.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
    msg.message = "the lidar keeps " + kept;
    RCLCPP_ERROR(node_ptr_->get_logger(), "%s lidar config (%s): %s; the lidar keeps %s",
                 frame_id_.c_str(), device_ip_address_.c_str(), summary.c_str(), kept.c_str());
  } else {
    msg.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
    msg.message = "settings read from the lidar";
    RCLCPP_INFO(node_ptr_->get_logger(), "%s lidar config (%s): %s",
                frame_id_.c_str(), device_ip_address_.c_str(), summary.c_str());
  }
  lidar_config_pub_->publish(msg);
}

inline void SourceDriver::LidarConfigPollLoop()
{
  // Until the first answer the lidar is asked every second (the PTC session opens
  // during the driver's init), and a lidar that has not answered after this many
  // tries is reported once. After that only a change or the result of a write is
  // published: a failed read keeps the last settings read, since the PTC session
  // does not reopen by itself.
  constexpr int kTriesBeforeReport = 30;
  // A lidar that keeps a setting after this many writes in a row is left alone, and
  // reported, until the setting is seen as wanted again.
  constexpr int kMaxWrites = 3;
  LidarConfig published;
  std::vector<std::string> published_differences;
  bool has_read = false;
  bool reported_unread = false;
  int tries = 0;
  int writes = 0;
  std::unique_lock<std::mutex> lock(lidar_config_mutex_);
  while (!lidar_config_stop_) {
    lock.unlock();
    LidarConfig config;
    const bool read_ok = ReadLidarConfig(config);
    if (read_ok) {
      std::vector<std::string> differences = LidarConfigDifferences(config);
      bool wrote = false;
      if (differences.empty()) {
        writes = 0;
      } else if (writes < kMaxWrites) {
        ++writes;
        wrote = true;
        std::string found;
        for (const auto& difference : differences) found += (found.empty() ? "" : ", ") + difference;
        RCLCPP_WARN(node_ptr_->get_logger(), "%s lidar config (%s): the lidar has %s; writing the wanted settings (write %d of %d)",
                    frame_id_.c_str(), device_ip_address_.c_str(), found.c_str(), writes, kMaxWrites);
        WriteLidarConfig(config);
        // what gets published is what the lidar reports after the write
        LidarConfig after;
        if (ReadLidarConfig(after)) {
          config = after;
          differences = LidarConfigDifferences(config);
        }
      }
      // a write is always followed by its result, also when it puts the lidar back
      // to the settings published before
      if (!has_read || wrote || config != published || differences != published_differences) {
        PublishLidarConfig(true, config, differences);
        published = config;
        published_differences = differences;
        has_read = true;
      }
    } else if (!has_read && !reported_unread && ++tries >= kTriesBeforeReport) {
      PublishLidarConfig(false, config, {});
      reported_unread = true;
    }
    lock.lock();
    const double wait_s = has_read ? lidar_config_poll_period_ : 1.0;
    lidar_config_cv_.wait_for(lock, std::chrono::duration<double>(wait_s), [this]() { return lidar_config_stop_; });
  }
}

inline void SourceDriver::SetNoiseLevelFilter(int level)
{
  if (!driver_ptr_ || !driver_ptr_->lidar_ptr_) return;
  level = std::max(0, std::min(64, level));
  driver_ptr_->lidar_ptr_->frame_.fParam.noise_level_filter = static_cast<uint8_t>(level);
  RCLCPP_INFO(node_ptr_->get_logger(), "%s: noise_level_filter = %d%s", frame_id_.c_str(), level, level >= 64 ? " (off)" : "");
}

inline void SourceDriver::Start()
{
  driver_ptr_->Start();
}

inline SourceDriver::~SourceDriver()
{
  Stop();
}

inline void SourceDriver::Stop()
{
  // the poll thread uses the driver's PTC client: end it before the driver goes
  StopLidarConfigPoll();
  driver_ptr_->Stop();
}

inline void SourceDriver::SendPacket(const UdpFrame_t& msg, double timestamp)
{
  pkt_pub_->publish(ToRosMsg(msg, timestamp));
}

inline void SourceDriver::SendPointCloud(const LidarDecodedFrame<LidarPointXYZIRT>& msg)
{
  auto ros_msg = std::make_unique<sensor_msgs::msg::PointCloud2>(ToRosMsg(msg, frame_id_));
  ArmOrganizedTarget(ros_msg->height, ros_msg->width);
  rclcpp::Time stamp(ros_msg->header.stamp);
  pub_->publish(std::move(ros_msg));
  double delay = (node_ptr_->now() - stamp).seconds();
  {
    std::lock_guard<std::mutex> lock(delay_mutex_);
    delay_samples_.push_back(delay);
  }
}

inline void SourceDriver::SendCorrection(const u8Array_t& msg)
{
  crt_pub_->publish(ToRosMsg(msg));
}

inline void SourceDriver::SendImuConfig(const LidarImuData& msg)
{
  imu_pub_->publish(ToRosMsg(msg));
}

// Asks the parser to build the cloud of the next scan itself, for as many columns
// as the scan that just ended had. Called from the scan callback, that is between
// two scans and on the thread that decodes.
inline void SourceDriver::ArmOrganizedTarget(uint32_t n_rings, uint32_t n_cols)
{
  auto& target = driver_ptr_->lidar_ptr_->frame_.organized;
  target = hesai::lidar::OrganizedCloudTarget();
  organized_cloud_.clear();
  if (n_rings == 0 || n_cols == 0) {
    return;
  }
  target.cloud = &organized_cloud_;
  target.rows = n_rings;
  target.cols = n_cols;
  target.time_offset = ptp_utc_tai_offset;
}

inline sensor_msgs::msg::PointCloud2 SourceDriver::ToRosMsg(const LidarDecodedFrame<LidarPointXYZIRT>& frame, const std::string& frame_id)
{
  sensor_msgs::msg::PointCloud2 ros_msg;

  // Reshape from flat column-major (parser emits [col0_ring0..ring127, col1_ring0..ring127, ...])
  // to 2D row-major (height=n_rings, width=n_cols) expected by the deskew node.
  const uint16_t n_rings = frame.laser_num;
  const uint32_t n_cols = (n_rings > 0) ? frame.points_num / n_rings : frame.points_num;

  int fields = 6;
  ros_msg.fields.clear();
  ros_msg.fields.reserve(fields);
  ros_msg.height = n_rings;
  ros_msg.width = n_cols;

  int offset = 0;
  offset = addPointField(ros_msg, "x", 1, sensor_msgs::msg::PointField::FLOAT32, offset);
  offset = addPointField(ros_msg, "y", 1, sensor_msgs::msg::PointField::FLOAT32, offset);
  offset = addPointField(ros_msg, "z", 1, sensor_msgs::msg::PointField::FLOAT32, offset);
  offset = addPointField(ros_msg, "intensity", 1, sensor_msgs::msg::PointField::FLOAT32, offset);
  offset = addPointField(ros_msg, "ring", 1, sensor_msgs::msg::PointField::UINT16, offset);
  offset = addPointField(ros_msg, "t", 1, sensor_msgs::msg::PointField::UINT32, offset);

  ros_msg.point_step = offset;
  ros_msg.row_step = n_cols * ros_msg.point_step;
  ros_msg.is_dense = false;
  // The parser built the first columns of the scan itself, in organized_cloud_
  // (see ArmOrganizedTarget): all of them when the scan is no longer than the one
  // before, which a JT128 scan is, give or take a lost packet.
  const size_t pt_size = ros_msg.point_step;
  const uint32_t direct_cols =
    (frame.organized.cloud == &organized_cloud_ && frame.organized.rows == n_rings &&
    frame.organized.cols_written <= n_cols &&
    organized_cloud_.size() == static_cast<size_t>(n_rings) * frame.organized.cols_written * pt_size) ?
    frame.organized.cols_written : 0u;
  if (direct_cols == n_cols && n_cols > 0) {
    ros_msg.data = std::move(organized_cloud_);
    organized_cloud_.clear();
  } else {
    // First scan, another lidar model, or a scan longer than the last one: the
    // columns the parser built are copied row by row, the others converted from
    // frame.points.
    ros_msg.data.resize(static_cast<size_t>(n_rings) * n_cols * pt_size);
    for (uint16_t ring = 0; ring < n_rings && direct_cols > 0; ++ring) {
      memcpy(
        ros_msg.data.data() + static_cast<size_t>(ring) * n_cols * pt_size,
        organized_cloud_.data() + static_cast<size_t>(ring) * direct_cols * pt_size,
        static_cast<size_t>(direct_cols) * pt_size);
    }

    // Compute scan-start timestamp (first point, converted to UTC)
    const double scan_start_s = frame.points[0].timestamp + ptp_utc_tai_offset;

    // Write points in row-major order: output[ring * n_cols + col]
    // Parser stores column-major: frame.points[col * n_rings + ring]
    uint8_t* out_data = ros_msg.data.data();
    const int pt_step = ros_msg.point_step;
    // The points of a packet share one timestamp: the offset is worked out when it
    // changes, not for every point.
    double last_timestamp = std::numeric_limits<double>::quiet_NaN();
    uint32_t t_ns = 0u;
    for (uint32_t col = direct_cols; col < n_cols; ++col) {
      for (uint16_t ring = 0; ring < n_rings; ++ring) {
        const size_t src_idx = static_cast<size_t>(col) * n_rings + ring;
        const size_t dst_idx = static_cast<size_t>(ring) * n_cols + col;
        const auto& point = frame.points[src_idx];

        uint8_t* dst = out_data + dst_idx * pt_step;
        *reinterpret_cast<float*>(dst + 0)  = point.x;
        *reinterpret_cast<float*>(dst + 4)  = point.y;
        *reinterpret_cast<float*>(dst + 8)  = point.z;
        *reinterpret_cast<float*>(dst + 12) = point.intensity;
        *reinterpret_cast<uint16_t*>(dst + 16) = ring;
        if (point.timestamp != last_timestamp) {
          last_timestamp = point.timestamp;
          const double offset_s = (point.timestamp + ptp_utc_tai_offset) - scan_start_s;
          t_ns = (offset_s > 0.0) ? static_cast<uint32_t>(offset_s * 1e9) : 0u;
        }
        *reinterpret_cast<uint32_t*>(dst + 18) = t_ns;
      }
    }
  }
  const double scan_start_s = frame.points[0].timestamp + ptp_utc_tai_offset;
  // printf("HesaiLidar Runing Status [standby mode:%u]  |  [speed:%u]\n", frame.work_mode, frame.spin_speed);
  std::cout.flush();
  double utc_time = scan_start_s;
  auto sec = (uint64_t)floor(utc_time);
  if (sec <= std::numeric_limits<int32_t>::max()) {
    ros_msg.header.stamp.sec = (uint32_t)floor(utc_time);
    ros_msg.header.stamp.nanosec = (uint32_t)round((utc_time - ros_msg.header.stamp.sec) * 1e9);
  } else {
    printf("does not support timestamps greater than 19 January 2038 03:14:07 (now %lf)\n", utc_time);
  }
  ros_msg.header.frame_id = frame_id_;
  return ros_msg;
}

inline hesai_ros_driver::msg::UdpFrame SourceDriver::ToRosMsg(const UdpFrame_t& ros_msg, double timestamp) {
  hesai_ros_driver::msg::UdpFrame rs_msg;
  for (size_t i = 0 ; i < ros_msg.size(); i++) {
    hesai_ros_driver::msg::UdpPacket rawpacket;
    rawpacket.size = ros_msg[i].packet_len;
    rawpacket.data.resize(ros_msg[i].packet_len);
    memcpy(&rawpacket.data[0], &ros_msg[i].buffer[0], ros_msg[i].packet_len);
    rs_msg.packets.push_back(rawpacket);
  }
  timestamp += ptp_utc_tai_offset;
  auto sec = (uint64_t)floor(timestamp);
  if (sec <= std::numeric_limits<int32_t>::max()) {
    rs_msg.header.stamp.sec = (uint32_t)floor(timestamp);
    rs_msg.header.stamp.nanosec = (uint32_t)round((timestamp - rs_msg.header.stamp.sec) * 1e9);
  } else {
    printf("does not support timestamps greater than 19 January 2038 03:14:07 (now %lf)\n", timestamp);
  }
  rs_msg.header.frame_id = frame_id_;
  return rs_msg;
}

inline std_msgs::msg::UInt8MultiArray SourceDriver::ToRosMsg(const u8Array_t& correction_string) {
  auto msg = std::make_shared<std_msgs::msg::UInt8MultiArray>();
  msg->data.resize(correction_string.size());
  std::copy(correction_string.begin(), correction_string.end(), msg->data.begin());
  return *msg;
}

inline hesai_ros_driver::msg::LossPacket SourceDriver::ToRosMsg(const uint32_t& total_packet_count, const uint32_t& total_packet_loss_count)
{
  hesai_ros_driver::msg::LossPacket msg;
  msg.total_packet_count = total_packet_count;
  msg.total_packet_loss_count = total_packet_loss_count;  
  return msg;
}

inline hesai_ros_driver::msg::Ptp SourceDriver::ToRosMsg(const uint8_t& ptp_lock_offset, const u8Array_t& ptp_status)
{
  hesai_ros_driver::msg::Ptp msg;
  msg.ptp_lock_offset = ptp_lock_offset;
  std::copy(ptp_status.begin(), ptp_status.begin() + std::min(16ul, ptp_status.size()), msg.ptp_status.begin());
  return msg;
}

inline hesai_ros_driver::msg::Firetime SourceDriver::ToRosMsg(const double *firetime_correction_)
{
  hesai_ros_driver::msg::Firetime msg;
  std::copy(firetime_correction_, firetime_correction_ + 512, msg.data.begin());
  return msg;
}

inline sensor_msgs::msg::Imu SourceDriver::ToRosMsg(const LidarImuData &imu_config_)
{
  sensor_msgs::msg::Imu ros_msg;
  double utc_time = imu_config_.timestamp + ptp_utc_tai_offset;
  auto sec = (uint64_t)floor(utc_time);
  if (sec <= std::numeric_limits<int32_t>::max()) {
    ros_msg.header.stamp.sec = (uint32_t)floor(utc_time);
    ros_msg.header.stamp.nanosec = (uint32_t)round((utc_time - ros_msg.header.stamp.sec) * 1e9);
  } else {
    printf("does not support timestamps greater than 19 January 2038 03:14:07 (now %lf)\n", utc_time);
  }
  ros_msg.header.frame_id = frame_id_;
  ros_msg.linear_acceleration.x = From_g_To_ms2(imu_config_.imu_accel_x);
  ros_msg.linear_acceleration.y = From_g_To_ms2(imu_config_.imu_accel_y);
  ros_msg.linear_acceleration.z = From_g_To_ms2(imu_config_.imu_accel_z);
  ros_msg.angular_velocity.x = From_degs_To_rads(imu_config_.imu_ang_vel_x);
  ros_msg.angular_velocity.y = From_degs_To_rads(imu_config_.imu_ang_vel_y);
  ros_msg.angular_velocity.z = From_degs_To_rads(imu_config_.imu_ang_vel_z);
  return ros_msg;
}

inline void SourceDriver::RecievePacket(const hesai_ros_driver::msg::UdpFrame::SharedPtr msg)
{
  for (size_t i = 0; i < msg->packets.size(); i++) {
    driver_ptr_->lidar_ptr_->origin_packets_buffer_.emplace_back(&msg->packets[i].data[0], msg->packets[i].size);
  }
}

inline void SourceDriver::RecieveCorrection(const std_msgs::msg::UInt8MultiArray::SharedPtr msg)
{
  driver_ptr_->lidar_ptr_->correction_string_.resize(msg->data.size());
  std::copy(msg->data.begin(), msg->data.end(), driver_ptr_->lidar_ptr_->correction_string_.begin());
  while (1) {
    if (! driver_ptr_->lidar_ptr_->LoadCorrectionFromROSbag()) {
      break;
    }
  }
}

inline double SourceDriver::From_g_To_ms2(double g)
{
  return g * 9.80665;
}

inline double SourceDriver::From_degs_To_rads(double degree)
{
  return degree * M_PI / 180.0;
}
