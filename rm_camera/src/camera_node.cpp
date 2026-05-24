#include "MvCameraControl.h"
// ROS
#include <camera_info_manager/camera_info_manager.hpp>
#include <image_transport/image_transport.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/utilities.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
// C++
#include <atomic>

namespace rm_camera
{
class camera_node : public rclcpp::Node
{
public:
  explicit camera_node(const rclcpp::NodeOptions & options) : Node("rm_camera", options)
  {
    RCLCPP_INFO(this->get_logger(), "Starting CameraNode!");//输出字符

    MV_CC_DEVICE_INFO_LIST device_list;//定义一个用于存储 “海康威视工业相机设备信息列表” 的变量
    // enum device
    nRet = MV_CC_EnumDevices(MV_USB_DEVICE, &device_list);
    RCLCPP_INFO(this->get_logger(), "Found camera count = %d", device_list.nDeviceNum);//搜索并统计当前连接的 USB 相机设备数量。

    while (device_list.nDeviceNum == 0 && rclcpp::ok()) {
      RCLCPP_ERROR(this->get_logger(), "No camera found!");
      RCLCPP_INFO(this->get_logger(), "Enum state: [%x]", nRet);
      std::this_thread::sleep_for(std::chrono::seconds(1));
      nRet = MV_CC_EnumDevices(MV_USB_DEVICE, &device_list);
    }

    if (!rclcpp::ok()) {
      RCLCPP_ERROR(this->get_logger(), "Node shutdown requested before camera found");
      return;
    }

    nRet = MV_CC_CreateHandle(&camera_handle_, device_list.pDeviceInfo[0]);
    if (MV_OK != nRet) {
      RCLCPP_ERROR(this->get_logger(), "Failed to create camera handle: [%x]", nRet);
      return;
    }

    nRet = MV_CC_OpenDevice(camera_handle_);
    if (MV_OK != nRet) {
      RCLCPP_ERROR(this->get_logger(), "Failed to open camera: [%x]", nRet);
      MV_CC_DestroyHandle(&camera_handle_);
      camera_handle_ = nullptr;
      return;
    }

    // 先停止采集，确保相机处于空闲状态（解决插拔后才能运行的问题）
    nRet = MV_CC_StopGrabbing(camera_handle_);
    if (MV_OK == nRet) {
      RCLCPP_INFO(this->get_logger(), "Stopped previous grabbing to reset camera state");
    }

    // 设置触发模式为 off (连续采集模式)
    nRet = MV_CC_SetEnumValue(camera_handle_, "TriggerMode", MV_TRIGGER_MODE_OFF);
    if (MV_OK != nRet) {
      RCLCPP_WARN(this->get_logger(), "Failed to set trigger mode: [%x]", nRet);
    }

    // Get camera infomation
    MV_CC_GetImageInfo(camera_handle_, &img_info_);//获取图像的基本信息
    image_msg_.data.reserve(img_info_.nHeightMax * img_info_.nWidthMax * 3);//预分配内存

    // Init convert param
    convert_param_.nWidth = img_info_.nWidthValue;
    convert_param_.nHeight = img_info_.nHeightValue;
    convert_param_.enDstPixelType = PixelType_Gvsp_RGB8_Packed;//设置宽度高度和转换为RGB8格式

    bool use_sensor_data_qos = this->declare_parameter("use_sensor_data_qos", true);//声明并获取ROS参数
    auto qos = use_sensor_data_qos ? rmw_qos_profile_sensor_data : rmw_qos_profile_default;
    camera_pub_ = image_transport::create_camera_publisher(this, "image_raw", qos);//创建ROS头像发布器

    declareParameters();

    nRet = MV_CC_StartGrabbing(camera_handle_);
    if (MV_OK != nRet) {
      RCLCPP_ERROR(this->get_logger(), "Failed to start grabbing: [%x]", nRet);
      MV_CC_CloseDevice(camera_handle_);
      MV_CC_DestroyHandle(&camera_handle_);
      camera_handle_ = nullptr;
      return;
    }
    is_grabbing_.store(true);

    // Load camera info
    camera_name_ = this->declare_parameter("camera_name", "narrow_stereo");//获取相机名称参数
    camera_info_manager_ =
      std::make_unique<camera_info_manager::CameraInfoManager>(this, camera_name_);
    auto camera_info_url =
      this->declare_parameter("camera_info_url", "package://rm_camera/config/camera_info.yaml");
    if (camera_info_manager_->validateURL(camera_info_url)) {//加载配置文件
      camera_info_manager_->loadCameraInfo(camera_info_url);
      camera_info_msg_ = camera_info_manager_->getCameraInfo();
    } else {
      RCLCPP_WARN(this->get_logger(), "Invalid camera info URL: %s", camera_info_url.c_str());
    }
    //把节点参数被外部修改的事件注册一个回调函数；
    params_callback_handle_ = this->add_on_set_parameters_callback(
      std::bind(&camera_node::parametersCallback, this, std::placeholders::_1));//把成员函数转成可调用对象
    //创建一个图像采集线程
    capture_thread_ = std::thread{[this]() -> void {
      MV_FRAME_OUT out_frame;//海康 SDK 的帧数据结构体变量

      RCLCPP_INFO(this->get_logger(), "Publishing image!");

      image_msg_.header.frame_id = "camera_optical_frame";
      image_msg_.encoding = "rgb8";

      while (rclcpp::ok() && !stop_capture_.load()) {
        nRet = MV_CC_GetImageBuffer(camera_handle_, &out_frame, 1000);
        if (MV_OK == nRet) {
          convert_param_.pDstBuffer = image_msg_.data.data();
          convert_param_.nDstBufferSize = image_msg_.data.size();
          convert_param_.pSrcData = out_frame.pBufAddr;
          convert_param_.nSrcDataLen = out_frame.stFrameInfo.nFrameLen;
          convert_param_.enSrcPixelType = out_frame.stFrameInfo.enPixelType;

          MV_CC_ConvertPixelType(camera_handle_, &convert_param_);

          image_msg_.header.stamp = this->now();
          image_msg_.height = out_frame.stFrameInfo.nHeight;
          image_msg_.width = out_frame.stFrameInfo.nWidth;
          image_msg_.step = out_frame.stFrameInfo.nWidth * 3;
          image_msg_.data.resize(image_msg_.width * image_msg_.height * 3);

          camera_info_msg_.header = image_msg_.header;
          camera_pub_.publish(image_msg_, camera_info_msg_);

          MV_CC_FreeImageBuffer(camera_handle_, &out_frame);
          fail_conut_ = 0;
        } else {
          RCLCPP_WARN(this->get_logger(), "Get buffer failed! nRet: [%x]", nRet);
          fail_conut_++;
        }

        if (fail_conut_ > 5) {
          RCLCPP_FATAL(this->get_logger(), "Camera failed!");
          stop_capture_.store(true);
          break;
        }
      }

      RCLCPP_INFO(this->get_logger(), "Capture thread exiting");
    }};
  }

  ~camera_node() override
  {
    RCLCPP_INFO(this->get_logger(), "CameraNode destructor called");

    stop_capture_.store(true);

    if (capture_thread_.joinable()) {
      capture_thread_.join();
    }

    if (camera_handle_ && is_grabbing_.load()) {
      RCLCPP_INFO(this->get_logger(), "Stopping camera grabbing...");
      MV_CC_StopGrabbing(camera_handle_);
      is_grabbing_.store(false);

      RCLCPP_INFO(this->get_logger(), "Closing camera device...");
      MV_CC_CloseDevice(camera_handle_);

      RCLCPP_INFO(this->get_logger(), "Destroying camera handle...");
      MV_CC_DestroyHandle(&camera_handle_);
      camera_handle_ = nullptr;
    } else if (camera_handle_) {
      // Camera was opened but never started grabbing
      RCLCPP_INFO(this->get_logger(), "Closing camera device...");
      MV_CC_CloseDevice(camera_handle_);

      RCLCPP_INFO(this->get_logger(), "Destroying camera handle...");
      MV_CC_DestroyHandle(&camera_handle_);
      camera_handle_ = nullptr;
    }

    RCLCPP_INFO(this->get_logger(), "CameraNode destroyed!");
  }

private:
  void declareParameters()
  {
    MVCC_FLOATVALUE f_value;
    
    // Exposure time - 不使用范围限制
    MV_CC_GetFloatValue(camera_handle_, "ExposureTime", &f_value);
    RCLCPP_INFO(this->get_logger(), "ExposureTime range: min=%f, max=%f, current=%f", 
                f_value.fMin, f_value.fMax, f_value.fCurValue);
    
    double exposure_time = this->declare_parameter("exposure_time", 5000.0);
    if (exposure_time > 0) {
      MV_CC_SetFloatValue(camera_handle_, "ExposureTime", exposure_time);
    }
    RCLCPP_INFO(this->get_logger(), "Exposure time: %f", exposure_time);

    // Gain - 不使用范围限制
    MV_CC_GetFloatValue(camera_handle_, "Gain", &f_value);
    RCLCPP_INFO(this->get_logger(), "Gain range: min=%f, max=%f, current=%f", 
                f_value.fMin, f_value.fMax, f_value.fCurValue);
    
    double gain = this->declare_parameter("gain", 10.0);
    if (gain >= 0) {
      MV_CC_SetFloatValue(camera_handle_, "Gain", gain);
    }
    RCLCPP_INFO(this->get_logger(), "Gain: %f", gain);
  }

  rcl_interfaces::msg::SetParametersResult parametersCallback(//处理外部对相机参数（曝光时间、增益）的动态修改请
    const std::vector<rclcpp::Parameter> & parameters)
  {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;
    for (const auto & param : parameters) {
      if (param.get_name() == "exposure_time") {
        int status = MV_CC_SetFloatValue(camera_handle_, "ExposureTime", param.as_double());
        if (MV_OK != status) {
          result.successful = false;
          result.reason = "Failed to set exposure time, status = " + std::to_string(status);
        }
      } else if (param.get_name() == "gain") {
        int status = MV_CC_SetFloatValue(camera_handle_, "Gain", param.as_double());
        if (MV_OK != status) {
          result.successful = false;
          result.reason = "Failed to set gain, status = " + std::to_string(status);
        }
      } else {
        result.successful = false;
        result.reason = "Unknown parameter: " + param.get_name();
      }
    }
    return result;
  }

  sensor_msgs::msg::Image image_msg_;

  image_transport::CameraPublisher camera_pub_;

  int nRet = MV_OK;
  void * camera_handle_;
  MV_IMAGE_BASIC_INFO img_info_;

  MV_CC_PIXEL_CONVERT_PARAM convert_param_;

  std::string camera_name_;
  std::unique_ptr<camera_info_manager::CameraInfoManager> camera_info_manager_;
  sensor_msgs::msg::CameraInfo camera_info_msg_;

  int fail_conut_ = 0;
  std::thread capture_thread_;
  std::atomic<bool> stop_capture_{false};
  std::atomic<bool> is_grabbing_{false};

  OnSetParametersCallbackHandle::SharedPtr params_callback_handle_;
};
}  // namespace rm_camera

#include "rclcpp_components/register_node_macro.hpp"

RCLCPP_COMPONENTS_REGISTER_NODE(rm_camera::camera_node)
