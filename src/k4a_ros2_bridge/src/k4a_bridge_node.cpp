#include <k4a/k4a.h>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <opencv2/imgproc.hpp>

#include <array>
#include <atomic>
#include <cstring>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

class K4ABridge : public rclcpp::Node {
public:
  K4ABridge() : Node("k4a_bridge"), running_(false) {
    using ResPair = std::pair<k4a_color_resolution_t, std::pair<int, int>>;
    static const std::unordered_map<std::string, ResPair> res_map = {
      {"720P",  {K4A_COLOR_RESOLUTION_720P,  {1280, 720}}},
      {"1080P", {K4A_COLOR_RESOLUTION_1080P, {1920, 1080}}},
      {"1440P", {K4A_COLOR_RESOLUTION_1440P, {2560, 1440}}},
      {"1536P", {K4A_COLOR_RESOLUTION_1536P, {2048, 1536}}},
      {"2160P", {K4A_COLOR_RESOLUTION_2160P, {3840, 2160}}},
      {"3072P", {K4A_COLOR_RESOLUTION_3072P, {4096, 3072}}},
    };
    static const std::unordered_map<int, k4a_fps_t> fps_map = {
      {5, K4A_FRAMES_PER_SECOND_5},
      {15, K4A_FRAMES_PER_SECOND_15},
      {30, K4A_FRAMES_PER_SECOND_30},
    };

    this->declare_parameter<std::string>("color_resolution", "1080P");
    this->declare_parameter<int>("fps", 30);
    this->declare_parameter<std::string>("color_frame_id", "rgb_camera_link");

    auto res_str = this->get_parameter("color_resolution").as_string();
    int  fps_val = this->get_parameter("fps").as_int();
    frame_id_    = this->get_parameter("color_frame_id").as_string();

    auto it_r = res_map.find(res_str);
    if (it_r == res_map.end()) it_r = res_map.find("1080P");
    color_w_ = it_r->second.second.first;
    color_h_ = it_r->second.second.second;

    auto it_f = fps_map.find(fps_val);
    if (it_f == fps_map.end()) it_f = fps_map.find(30);

    k4a_device_configuration_t config = K4A_DEVICE_CONFIG_INIT_DISABLE_ALL;
    config.color_format            = K4A_IMAGE_FORMAT_COLOR_BGRA32;
    config.color_resolution        = it_r->second.first;
    config.depth_mode              = K4A_DEPTH_MODE_NFOV_UNBINNED;
    config.camera_fps              = it_f->second;
    config.synchronized_images_only = true;

    if (k4a_device_open(0, &device_) != K4A_RESULT_SUCCEEDED) {
      RCLCPP_ERROR(this->get_logger(), "Failed to open K4A device");
      return;
    }

    k4a_calibration_t calibration;
    if (k4a_device_get_calibration(device_, config.depth_mode,
                                    config.color_resolution, &calibration)
        != K4A_RESULT_SUCCEEDED) {
      RCLCPP_ERROR(this->get_logger(), "Failed to get calibration");
      k4a_device_close(device_);
      device_ = nullptr;
      return;
    }

    transformation_ = k4a_transformation_create(&calibration);
    if (!transformation_) {
      RCLCPP_ERROR(this->get_logger(), "Failed to create transformation");
      k4a_device_close(device_);
      device_ = nullptr;
      return;
    }

    {
      auto &ci = calibration.color_camera_calibration.intrinsics.parameters.param;
      K_ = {ci.fx, 0.0, ci.cx, 0.0, ci.fy, ci.cy, 0.0, 0.0, 1.0};
      D_.resize(5);
      D_[0] = ci.k1; D_[1] = ci.k2; D_[2] = ci.p1; D_[3] = ci.p2; D_[4] = ci.k3;
    }

    if (k4a_device_start_cameras(device_, &config) != K4A_RESULT_SUCCEEDED) {
      RCLCPP_ERROR(this->get_logger(), "Failed to start cameras");
      k4a_transformation_destroy(transformation_);
      transformation_ = nullptr;
      k4a_device_close(device_);
      device_ = nullptr;
      return;
    }

    color_pub_ = this->create_publisher<sensor_msgs::msg::Image>(
        "/camera/color/image_raw", 10);
    depth_pub_ = this->create_publisher<sensor_msgs::msg::Image>(
        "/camera/depth/image_raw", 10);
    color_ci_pub_ = this->create_publisher<sensor_msgs::msg::CameraInfo>(
        "/camera/color/camera_info", 10);
    depth_ci_pub_ = this->create_publisher<sensor_msgs::msg::CameraInfo>(
        "/camera/depth/camera_info", 10);

    info_timer_ = this->create_wall_timer(
        std::chrono::seconds(5),
        std::bind(&K4ABridge::publishCameraInfo, this));
    publishCameraInfo();

    RCLCPP_INFO(this->get_logger(), "K4A opened (%s, %dfps)  C++ native bridge",
                res_str.c_str(), fps_val);

    running_ = true;
    capture_thread_ = std::thread(&K4ABridge::captureLoop, this);
  }

  ~K4ABridge() override {
    running_ = false;
    if (device_) {
      k4a_device_stop_cameras(device_);
    }
    if (capture_thread_.joinable()) {
      capture_thread_.join();
    }
    if (device_) {
      k4a_device_close(device_);
    }
    if (transformation_) {
      k4a_transformation_destroy(transformation_);
    }
  }

private:
  void captureLoop() {
    while (running_) {
      k4a_capture_t capture = nullptr;
      auto res = k4a_device_get_capture(device_, &capture, 1000);
      if (res == K4A_WAIT_RESULT_TIMEOUT) continue;
      if (res != K4A_WAIT_RESULT_SUCCEEDED) break;

      auto now = this->now();
      publishColor(capture, now);
      publishDepth(capture, now);

      k4a_capture_release(capture);
    }
  }

  void publishColor(k4a_capture_t capture, rclcpp::Time stamp) {
    k4a_image_t img = k4a_capture_get_color_image(capture);
    if (!img) return;

    int w      = k4a_image_get_width_pixels(img);
    int h      = k4a_image_get_height_pixels(img);
    int stride = k4a_image_get_stride_bytes(img);

    auto msg          = std::make_unique<sensor_msgs::msg::Image>();
    msg->header.stamp = stamp;
    msg->header.frame_id = frame_id_;
    msg->height       = h;
    msg->width        = w;
    msg->encoding     = "bgra8";
    msg->is_bigendian = false;
    msg->step         = stride;
    // zero-copy: use k4a buffer directly; ROS serializes immediately after publish
    msg->data.assign(reinterpret_cast<uint8_t *>(k4a_image_get_buffer(img)),
                     reinterpret_cast<uint8_t *>(k4a_image_get_buffer(img)) + stride * h);
    color_pub_->publish(std::move(msg));

    k4a_image_release(img);
  }

  void publishDepth(k4a_capture_t capture, rclcpp::Time stamp) {
    k4a_image_t depth_img = k4a_capture_get_depth_image(capture);
    if (!depth_img) return;

    k4a_image_t out = nullptr;
    k4a_image_create(K4A_IMAGE_FORMAT_DEPTH16, color_w_, color_h_,
                     color_w_ * static_cast<int>(sizeof(uint16_t)), &out);
    if (!out) {
      k4a_image_release(depth_img);
      return;
    }

    if (k4a_transformation_depth_image_to_color_camera(
            transformation_, depth_img, out) != K4A_RESULT_SUCCEEDED) {
      k4a_image_release(out);
      k4a_image_release(depth_img);
      return;
    }

    int w    = k4a_image_get_width_pixels(out);
    int h    = k4a_image_get_height_pixels(out);
    auto *buf = reinterpret_cast<uint16_t *>(k4a_image_get_buffer(out));
    size_t sz = static_cast<size_t>(h) * w * sizeof(uint16_t);

    auto msg          = std::make_unique<sensor_msgs::msg::Image>();
    msg->header.stamp = stamp;
    msg->header.frame_id = frame_id_;
    msg->height       = h;
    msg->width        = w;
    msg->encoding     = "16UC1";
    msg->is_bigendian = false;
    msg->step         = w * static_cast<int>(sizeof(uint16_t));
    msg->data.assign(reinterpret_cast<uint8_t *>(buf),
                     reinterpret_cast<uint8_t *>(buf) + sz);
    depth_pub_->publish(std::move(msg));

    k4a_image_release(out);
    k4a_image_release(depth_img);
  }

  void publishCameraInfo() {
    auto ci              = std::make_unique<sensor_msgs::msg::CameraInfo>();
    ci->header.stamp     = this->now();
    ci->header.frame_id  = frame_id_;
    ci->height           = color_h_;
    ci->width            = color_w_;
    ci->k                = K_;
    ci->distortion_model = "plumb_bob";
    ci->d                = D_;

    color_ci_pub_->publish(*ci);
    depth_ci_pub_->publish(*ci);
  }

  k4a_device_t             device_         = nullptr;
  k4a_transformation_t     transformation_ = nullptr;
  std::string              frame_id_;
  int                      color_w_ = 1920;
  int                      color_h_ = 1080;
  std::array<double, 9> K_{};
  std::vector<double>      D_;

  std::atomic<bool>        running_;
  std::thread              capture_thread_;

  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr      color_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr      depth_pub_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr color_ci_pub_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr depth_ci_pub_;
  rclcpp::TimerBase::SharedPtr info_timer_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<K4ABridge>());
  rclcpp::shutdown();
  return 0;
}
