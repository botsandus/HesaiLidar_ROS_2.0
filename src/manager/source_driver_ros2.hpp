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
#include <cstdlib>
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
  // The settings stored in the lidar, as (name, value): those of the PTC Get Config
  // Info payload, in its order (spin_rate, sync_enable, sync_angle, clock_source,
  // udp_seq, trigger_method, return_mode, standby_mode), then the JT128 point cloud
  // config (pc_ultra_precise, pc_filter) when it is wanted and the lidar gives it.
  typedef std::vector<std::pair<std::string, int>> LidarConfig;
  // False when the payload is shorter than these fields.
  static bool ParseLidarConfig(const u8Array_t& payload, LidarConfig& config);
  // Adds pc_ultra_precise and pc_filter from the answer to the JT128 Get Point Cloud
  // Config sub-command. False when the payload is shorter than these fields.
  static bool ParseLidarPointCloudConfig(const u8Array_t& payload, LidarConfig& config);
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
  // Publishes the angle correction table the lidar served on 'ros_send_correction_topic'.
  // The topic is latched (transient local): a subscriber gets the table whenever it
  // joins, so the table is published once, before the first cloud, and again only if
  // it changes. Nothing is published while the driver has no table from the lidar
  // (not read yet, or the driver fell back to 'correction_file_path').
  void SendCorrection();
  // Used to publish the imu packet
  void SendImuConfig(const LidarImuData& msg);
  // False when 'max_allowed_stamp_offset_to_host_s' is set and the stamp is further than that from the host clock.
  bool StampNearHostClock(const rclcpp::Time& stamp) const;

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
  // The table last published on crt_pub_.
  u8Array_t sent_correction_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;

  //spin thread while recieve data from ROS topic
  boost::thread* subscription_spin_thread_;
  bool external_node_ = false;
  // With 'require_correction' the SDK starts decoding only once the lidar's angle
  // correction table is loaded, and its Start() waits for that: for ever when the
  // lidar does not answer. In a component container that would hold this node's
  // constructor, and with it the loading of every component after it, so the wait is
  // made on a timer of the node instead (see Start()).
  bool require_correction_ = false;
  rclcpp::TimerBase::SharedPtr start_timer_;
  int start_polls_ = 0;
  std::mutex start_mutex_;
  std::string noise_level_param_name_;
  rclcpp::node_interfaces::PostSetParametersCallbackHandle::SharedPtr noise_level_cb_handle_;
  double ptp_utc_tai_offset = 0;
  // The clock of a JT128 can be whole seconds off for some seconds, after power-on and
  // when its PTP master comes back after a fault.
  double max_allowed_stamp_offset_to_host_s_ = 0;
  // Scans not published in a row because of their stamp.
  uint32_t held_back_scans_ = 0;

  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr delay_pub_;
  rclcpp::TimerBase::SharedPtr delay_timer_;
  std::vector<double> delay_samples_;
  std::mutex delay_mutex_;

  // Lidar settings the driver keeps as the launch file wants them. A lidar left at the
  // Hesai defaults (phase lock off, angle-based trigger) streams at the right rate, so
  // nothing shows it, but it scans every 100.3 ms and slides through the scans of the
  // lidars locked on the PTP clock. Once, when the driver starts and its PTC session
  // is open, the settings are read, the wanted ones that differ are written and read
  // back, and the result is latched on ~/lidar_config. The lidar is not restarted,
  // and it is not asked again while the driver runs: a setting changed after that
  // stays until the driver next starts.
  // ROS parameters, read at start, -1 leaves the lidar's setting as it is:
  //   lidar_config.sync_enable       phase lock, 0 off, 1 on
  //   lidar_config.sync_angle        phase lock angle, in 0.01 deg, 0 to 35999
  //   lidar_config.trigger_method    0 angle-based, 1 time-based
  //   lidar_config.clock_source      0 GNSS, 1 PTP (written with the PTP config: IEEE
  //                                  1588v2, domain 0, a delay request every second)
  //   lidar_config.return_mode       0 last, 1 strongest, 2 last + strongest, 3 first,
  //                                  4 last + first, 5 first + strongest
  //   lidar_config.standby_mode      0 in operation, 1 standby
  //   lidar_config.pc_ultra_precise  0 low, 1 medium, 2 strong, 3 off
  //   lidar_config.pc_filter         strongest-level filter, 0 off, 1 medium, 2 strong,
  //                                  3 strongest
  // The commands are those of the JT128 (the same ones Dexory's commissioning tools
  // send); the trigger method, the clock source and the point cloud config are not in
  // the general Hesai SDK, so they must be left at -1 for another model. The point
  // cloud config needs JT128 firmware 15.AF.B0.00.02.Y: a lidar that does not give
  // it three times in a row, a second apart, runs an older one. Nothing is written to
  // it: the driver logs a fatal error with the lidar's firmware version and exits,
  // taking its process down, since its cloud would not be the one the stack is set for.
  void StartLidarConfigCheck(const DriverParam& driver_param);
  void StopLidarConfigCheck();
  void LidarConfigCheck();
  // The driver's PTC client once it is open, else null.
  std::shared_ptr<PtcClient> OpenPtcClient();
  // False when the PTC session is not open or the lidar did not answer.
  bool ReadLidarConfig(LidarConfig& config);
  // The wanted value of a setting, -1 when the lidar's is left as it is.
  int WantedLidarConfigValue(const std::string& name) const;
  // The wanted settings the lidar does not have, as "name=value (wanted value)", or
  // "name not read (wanted value)" for one the lidar did not give. writable tells
  // whether one of them was read, so can be written.
  std::vector<std::string> LidarConfigDifferences(const LidarConfig& config, bool& writable) const;
  // Writes the wanted settings that differ from config to the lidar.
  void WriteLidarConfig(const LidarConfig& config);
  // more_writes: the differences are not final, the driver writes again in a few seconds.
  void PublishLidarConfig(bool read_ok, const LidarConfig& config, const std::vector<std::string>& differences,
                          bool more_writes);
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticStatus>::SharedPtr lidar_config_pub_;
  std::thread lidar_config_thread_;
  std::mutex lidar_config_mutex_;
  std::condition_variable lidar_config_cv_;
  bool lidar_config_stop_ = false;
  // The wanted settings, without those left as the lidar has them.
  LidarConfig wanted_lidar_config_;
  // Reads of the point cloud config the lidar did not answer in a row, each just
  // after it answered Get Config Info: see FailOnLidarFirmware. Only counted until
  // the lidar has given the config once: its firmware then has it.
  int point_cloud_config_refusals_ = 0;
  bool point_cloud_config_read_ = false;
  // Logs that the lidar's firmware does not give the point cloud config, then exits.
  // error_code: the lidar's PTC error code, negative when the SDK got no valid answer,
  // 0 for an answer too short to hold the config.
  [[noreturn]] void FailOnLidarFirmware(const std::shared_ptr<PtcClient>& ptc, int error_code);
  std::string device_ip_address_;
};
inline void SourceDriver::Init(const YAML::Node& config)
{
  DriverParam driver_param;
  DriveYamlParam yaml_param;
  yaml_param.GetDriveYamlParam(config, driver_param);
  frame_id_ = driver_param.input_param.frame_id;
  ptp_utc_tai_offset = driver_param.input_param.ptp_utc_tai_offset;
  YamlRead<double>(config["ros"], "max_allowed_stamp_offset_to_host_s", max_allowed_stamp_offset_to_host_s_, 0);
  require_correction_ = driver_param.input_param.require_correction;
  device_ip_address_ = driver_param.input_param.device_ip_address;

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
      // Latched, see SendCorrection(). Kept out of intra-process comms, which do not
      // hold a latched message for a late subscriber on every ROS distribution.
      rclcpp::PublisherOptions crt_options;
      crt_options.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
      crt_pub_ = node_ptr_->create_publisher<std_msgs::msg::UInt8MultiArray>(
        driver_param.input_param.ros_send_correction_topic, rclcpp::QoS(1).reliable().transient_local(), crt_options);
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
    // the table first: a subscriber of both then has it before the first cloud is sent
    this->SendCorrection();
    this->SendPointCloud(frame);  
  });  
  if(driver_param.input_param.send_packet_ros && driver_param.input_param.source_type != DATA_FROM_ROS_PACKET){
    driver_ptr_->RegRecvCallback(std::bind(&SourceDriver::SendPacket, this, std::placeholders::_1, std::placeholders::_2)) ;
  }
  // The SDK's own correction callback (every 1000 scans) is not registered: the table
  // is published from the frame callback above, see SendCorrection().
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

  StartLidarConfigCheck(driver_param);
}

inline void SourceDriver::StartLidarConfigCheck(const DriverParam& driver_param)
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
  // the settings the driver can write, with their highest value
  const std::vector<std::pair<std::string, int>> settings = {
    {"sync_enable", 1},  {"sync_angle", 35999}, {"trigger_method", 1},   {"clock_source", 1},
    {"return_mode", 5},  {"standby_mode", 1},   {"pc_ultra_precise", 3}, {"pc_filter", 3},
  };
  wanted_lidar_config_.clear();
  for (const auto& setting : settings) {
    const int value = wanted("lidar_config." + setting.first, setting.second);
    if (value >= 0) {
      wanted_lidar_config_.emplace_back(setting.first, value);
    }
  }
  device_ip_address_ = driver_param.input_param.device_ip_address;
  // latched: a node that starts after the driver still gets the settings read
  lidar_config_pub_ = node_ptr_->create_publisher<diagnostic_msgs::msg::DiagnosticStatus>(
    "~/lidar_config", rclcpp::QoS(1).reliable().transient_local());
  lidar_config_thread_ = std::thread(&SourceDriver::LidarConfigCheck, this);
}

inline void SourceDriver::StopLidarConfigCheck()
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

inline bool SourceDriver::ParseLidarPointCloudConfig(const u8Array_t& payload, LidarConfig& config)
{
  // the ultra-precise level and the strongest-level filter, one byte each, after the
  // 4 bytes of the sub-command, which the lidar repeats at the start of its answer
  const u8Array_t sub_command{0x00, 0x00, 0x01, 0x22};
  const bool repeated = payload.size() >= sub_command.size() &&
                        std::equal(sub_command.begin(), sub_command.end(), payload.begin());
  const size_t ultra_precise = repeated ? sub_command.size() : 0, filter = ultra_precise + 1;
  if (payload.size() <= filter) {
    return false;
  }
  config.emplace_back("pc_ultra_precise", payload[ultra_precise]);
  config.emplace_back("pc_filter", payload[filter]);
  return true;
}

inline int SourceDriver::WantedLidarConfigValue(const std::string& name) const
{
  return LidarConfigValue(wanted_lidar_config_, name);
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
  if (ptc->QueryCommand(request, payload, kPTCGetConfigInfo) != 0 || !ParseLidarConfig(payload, config)) {
    return false;
  }
  // the point cloud config is only asked for when it is wanted
  if (WantedLidarConfigValue("pc_ultra_precise") >= 0 || WantedLidarConfigValue("pc_filter") >= 0) {
    constexpr uint8_t kPTCSubCommand = 0xFF;
    constexpr int kRefusalsBeforeFailure = 3;
    // Get Point Cloud Config, sub-command 0x00000122
    u8Array_t get_point_cloud_config{0x00, 0x00, 0x01, 0x22}, answer;
    const int result = ptc->QueryCommand(get_point_cloud_config, answer, kPTCSubCommand);
    if (result == 0 && ParseLidarPointCloudConfig(answer, config)) {
      point_cloud_config_refusals_ = 0;
      point_cloud_config_read_ = true;
    } else if (!point_cloud_config_read_ && ++point_cloud_config_refusals_ >= kRefusalsBeforeFailure) {
      // the lidar has just answered Get Config Info each time: it is not the link,
      // its firmware does not have the sub-command
      FailOnLidarFirmware(ptc, result == 0 ? 0 : ptc->ret_code_);
    }
  }
  return true;
}

inline void SourceDriver::FailOnLidarFirmware(const std::shared_ptr<PtcClient>& ptc, int error_code)
{
  // Get Inventory Info holds the firmware version as text
  constexpr uint8_t kPTCGetInventoryInfo = 0x07;
  constexpr size_t kFirmwareVersion = 72, kFirmwareVersionLength = 16;
  std::string firmware = "not read";
  u8Array_t request, inventory;
  if (ptc->QueryCommand(request, inventory, kPTCGetInventoryInfo) == 0 &&
      inventory.size() >= kFirmwareVersion + kFirmwareVersionLength) {
    firmware.assign(inventory.begin() + kFirmwareVersion, inventory.begin() + kFirmwareVersion + kFirmwareVersionLength);
    firmware = firmware.substr(0, firmware.find('\0'));
  }
  RCLCPP_FATAL(node_ptr_->get_logger(), "%s lidar config (%s): WRONG LIDAR FIRMWARE. The lidar does not answer Get Point "
               "Cloud Config (PTC error code %d), its firmware version is %s: the point cloud config wanted for it needs "
               "JT128 firmware 15.AF.B0.00.02.Y or later. Update the lidar's firmware (RobotStronger, Hesai Firmware "
               "Update). Nothing was written to the lidar. The driver exits.",
               frame_id_.c_str(), device_ip_address_.c_str(), error_code, firmware.c_str());
  // time for the log line to leave on /rosout; no destructor runs, this thread is one
  // of those they would join
  std::this_thread::sleep_for(std::chrono::milliseconds(500));
  std::_Exit(EXIT_FAILURE);
}

inline std::vector<std::string> SourceDriver::LidarConfigDifferences(const LidarConfig& config, bool& writable) const
{
  std::vector<std::string> differences;
  writable = false;
  for (const auto& setting : wanted_lidar_config_) {
    const int value = LidarConfigValue(config, setting.first);
    if (value == setting.second) {
      continue;
    }
    const std::string wanted = " (wanted " + std::to_string(setting.second) + ")";
    if (value < 0) {
      differences.push_back(setting.first + " not read" + wanted);
    } else {
      differences.push_back(setting.first + "=" + std::to_string(value) + wanted);
      writable = true;
    }
  }
  return differences;
}

inline void SourceDriver::WriteLidarConfig(const LidarConfig& config)
{
  const std::shared_ptr<PtcClient> ptc = OpenPtcClient();
  if (!ptc) {
    return;
  }
  // a setting is written when it is wanted, was read, and differs
  const auto differs = [&](const std::string& name) {
    const int wanted = WantedLidarConfigValue(name);
    const int value = LidarConfigValue(config, name);
    return wanted >= 0 && value >= 0 && value != wanted;
  };
  // two settings written by one command: the one that is not wanted keeps the lidar's value
  const auto value_to_write = [&](const std::string& name) {
    const int wanted = WantedLidarConfigValue(name);
    return static_cast<uint8_t>(wanted >= 0 ? wanted : LidarConfigValue(config, name));
  };
  const auto send = [&ptc](uint8_t command, u8Array_t request) {
    u8Array_t response;
    ptc->QueryCommand(request, response, command);
  };
  constexpr uint8_t kPTCSetTriggerMethod = 0x1B, kPTCSetClockSource = 0x1F, kPTCSetPtpConfig = 0x24,
                    kPTCSubCommand = 0xFF;
  if (differs("return_mode")) {
    ptc->SetReturnMode(static_cast<uint8_t>(WantedLidarConfigValue("return_mode")));
  }
  if (differs("pc_ultra_precise") || differs("pc_filter")) {
    // Set Point Cloud Config, sub-command 0x00000121
    send(kPTCSubCommand, {0x00, 0x00, 0x01, 0x21, value_to_write("pc_ultra_precise"), value_to_write("pc_filter")});
  }
  if (differs("trigger_method")) {
    send(kPTCSetTriggerMethod, {static_cast<uint8_t>(WantedLidarConfigValue("trigger_method"))});
  }
  if (differs("sync_enable") || differs("sync_angle")) {
    const int sync_angle = WantedLidarConfigValue("sync_angle");
    ptc->SetSyncAngle(value_to_write("sync_enable"),
                      static_cast<uint16_t>(sync_angle >= 0 ? sync_angle : LidarConfigValue(config, "sync_angle")));
  }
  if (differs("standby_mode")) {
    ptc->SetStandbyMode(static_cast<uint32_t>(WantedLidarConfigValue("standby_mode")));
  }
  if (differs("clock_source")) {
    constexpr int kClockSourcePtp = 1;
    const int clock_source = WantedLidarConfigValue("clock_source");
    send(kPTCSetClockSource, {static_cast<uint8_t>(clock_source)});
    if (clock_source == kClockSourcePtp) {
      // the PTP config cannot be read back, so it is written with the clock source:
      // profile 0 (IEEE 1588v2), domain 0, three reserved bytes, a delay request
      // interval of 2^0 s, one reserved byte
      send(kPTCSetPtpConfig, {0, 0, 0, 0, 0, 0, 0});
    }
  }
}

inline void SourceDriver::PublishLidarConfig(bool read_ok, const LidarConfig& config,
                                             const std::vector<std::string>& differences, bool more_writes)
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
    if (more_writes) {
      // e.g. a lidar that is starting reports standby for a while whatever it is told
      msg.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
      msg.message = "not as wanted after a write: " + kept;
      RCLCPP_WARN(node_ptr_->get_logger(), "%s lidar config (%s): %s; not as wanted after a write: %s",
                  frame_id_.c_str(), device_ip_address_.c_str(), summary.c_str(), kept.c_str());
    } else {
      msg.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
      msg.message = "not as wanted: " + kept;
      RCLCPP_ERROR(node_ptr_->get_logger(), "%s lidar config (%s): %s; not as wanted: %s",
                   frame_id_.c_str(), device_ip_address_.c_str(), summary.c_str(), kept.c_str());
    }
  } else {
    msg.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
    msg.message = "settings read from the lidar";
    RCLCPP_INFO(node_ptr_->get_logger(), "%s lidar config (%s): %s",
                frame_id_.c_str(), device_ip_address_.c_str(), summary.c_str());
  }
  lidar_config_pub_->publish(msg);
}

inline void SourceDriver::LidarConfigCheck()
{
  // Until the first answer the lidar is asked every second (the PTC session opens
  // during the driver's init), and a lidar that has not answered after this many
  // tries is reported once. The check ends, and the lidar is not asked again, once
  // its settings are as wanted or it has kept one after the last write.
  constexpr int kTriesBeforeReport = 30;
  // A lidar that keeps a setting after this many writes is left alone, and reported
  // as an error. Until then a setting kept after a write is a warning, and the
  // settings are read again this many seconds later, before the next write: a lidar
  // that is starting may report standby for a while whatever it is told.
  constexpr int kMaxWrites = 3;
  constexpr double kSecondsBetweenWrites = 5.0;
  bool has_read = false;
  bool reported_unread = false;
  int tries = 0;
  int writes = 0;
  std::unique_lock<std::mutex> lock(lidar_config_mutex_);
  while (!lidar_config_stop_) {
    lock.unlock();
    LidarConfig config;
    const bool read_ok = ReadLidarConfig(config);
    if (read_ok && point_cloud_config_refusals_ > 0) {
      // the firmware is in doubt: the lidar is asked again in a second, and nothing
      // is written or published before it has answered or the driver has exited
    } else if (read_ok) {
      bool writable = false;
      std::vector<std::string> differences = LidarConfigDifferences(config, writable);
      if (writable && writes < kMaxWrites) {
        ++writes;
        std::string found;
        for (const auto& difference : differences) found += (found.empty() ? "" : ", ") + difference;
        RCLCPP_WARN(node_ptr_->get_logger(), "%s lidar config (%s): the lidar has %s; writing the wanted settings (write %d of %d)",
                    frame_id_.c_str(), device_ip_address_.c_str(), found.c_str(), writes, kMaxWrites);
        WriteLidarConfig(config);
        // What gets published is what the lidar reports after the write. A JT128 told
        // to leave standby answers nothing to that command and an error to every other
        // one for about 14 s, so the read is tried again for a while.
        constexpr int kReadTriesAfterWrite = 30;
        LidarConfig after;
        bool read_after = false;
        for (int i = 0; i < kReadTriesAfterWrite && !read_after; ++i) {
          read_after = ReadLidarConfig(after);
          if (!read_after) {
            lock.lock();
            const bool stop = lidar_config_cv_.wait_for(lock, std::chrono::seconds(1), [this]() { return lidar_config_stop_; });
            lock.unlock();
            if (stop) break;
          }
        }
        if (read_after) {
          config = after;
          differences = LidarConfigDifferences(config, writable);
        }
      }
      const bool more_writes = writable && writes < kMaxWrites;
      // the settings as first read when they need no write, else the result of each
      // write, or the settings a lidar came to by itself between two writes
      PublishLidarConfig(true, config, differences, more_writes);
      has_read = true;
      if (!more_writes) {
        return;
      }
    } else if (!has_read && !reported_unread && ++tries >= kTriesBeforeReport) {
      PublishLidarConfig(false, config, {}, false);
      reported_unread = true;
    }
    lock.lock();
    const double wait_s = has_read && point_cloud_config_refusals_ == 0 ? kSecondsBetweenWrites : 1.0;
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
  if (!external_node_ || !require_correction_) {
    driver_ptr_->Start();
    return;
  }
  // see require_correction_
  start_timer_ = node_ptr_->create_wall_timer(std::chrono::milliseconds(50), [this]() {
    std::lock_guard<std::mutex> lock(start_mutex_);
    if (!start_timer_) return;  // stopped
    const auto* lidar = driver_ptr_->lidar_ptr_;
    const bool failed = lidar->init_finish_[FailInit];
    if (!failed && !lidar->init_finish_[PointCloudParse]) {
      // a lidar that answers has its table read well within a second: warn every 10 s (200 polls)
      if (++start_polls_ % 200 == 0) {
        RCLCPP_WARN(node_ptr_->get_logger(),
                    "%s: still waiting for the angle correction table of the lidar at %s after %d s, no cloud is published until then",
                    frame_id_.c_str(), device_ip_address_.c_str(), start_polls_ / 20);
      }
      return;
    }
    start_timer_->cancel();
    if (failed) {
      RCLCPP_FATAL(node_ptr_->get_logger(), "%s: the driver did not initialise (see its log above), no cloud will be published",
                   frame_id_.c_str());
      return;
    }
    // returns at once: what it waits for is there
    driver_ptr_->Start();
  });
}

inline SourceDriver::~SourceDriver()
{
  Stop();
}

inline void SourceDriver::Stop()
{
  // the settings check uses the driver's PTC client: end it before the driver goes
  StopLidarConfigCheck();
  {
    std::lock_guard<std::mutex> lock(start_mutex_);
    if (start_timer_) {
      start_timer_->cancel();
      start_timer_.reset();
    }
  }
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
  const bool stamp_near_host_clock = StampNearHostClock(stamp);
  if (stamp_near_host_clock) {
    pub_->publish(std::move(ros_msg));
  }
  // Also for a scan held back, so that ~/delay shows why there is no cloud.
  double delay = (node_ptr_->now() - stamp).seconds();
  {
    std::lock_guard<std::mutex> lock(delay_mutex_);
    delay_samples_.push_back(delay);
  }
  if (!stamp_near_host_clock) {
    if (held_back_scans_++ == 0) {
      RCLCPP_WARN(node_ptr_->get_logger(), "%s: the lidar's stamps are %.3f s %s the host clock, max_allowed_stamp_offset_to_host_s is %.3f: no cloud and no IMU is published until they agree",
                  frame_id_.c_str(), std::abs(delay), delay > 0 ? "behind" : "ahead of", max_allowed_stamp_offset_to_host_s_);
    }
  } else if (held_back_scans_ > 0) {
    RCLCPP_INFO(node_ptr_->get_logger(), "%s: the lidar's stamps agree with the host clock, publishing after %u scans held back",
                frame_id_.c_str(), held_back_scans_);
    held_back_scans_ = 0;
  }
}

inline bool SourceDriver::StampNearHostClock(const rclcpp::Time& stamp) const
{
  return max_allowed_stamp_offset_to_host_s_ <= 0 || std::abs((node_ptr_->now() - stamp).seconds()) <= max_allowed_stamp_offset_to_host_s_;
}

inline void SourceDriver::SendCorrection()
{
  if (!crt_pub_) return;
  const auto* lidar = driver_ptr_->lidar_ptr_;
  // The table is stored before this stage of the driver's start is reached, and not
  // written after it: it is never read here while it is written.
  if (!lidar->init_finish_[PointCloudParse]) return;
  const u8Array_t& table = lidar->correction_string_;
  if (table.empty() || table == sent_correction_) return;
  sent_correction_ = table;
  crt_pub_->publish(ToRosMsg(table));
  RCLCPP_INFO(node_ptr_->get_logger(), "%s: angle correction table of the lidar published (latched), %zu bytes",
              frame_id_.c_str(), table.size());
}

inline void SourceDriver::SendImuConfig(const LidarImuData& msg)
{
  const sensor_msgs::msg::Imu ros_msg = ToRosMsg(msg);
  if (StampNearHostClock(ros_msg.header.stamp)) {
    imu_pub_->publish(ros_msg);
  }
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
