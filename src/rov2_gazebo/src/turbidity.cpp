#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <deque>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <vector>

#include <gz/math/Quaternion.hh>
#include <gz/msgs/double.pb.h>
#include <gz/msgs/image.pb.h>
#include <gz/transport/Node.hh>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>

namespace
{
using Image = gz::msgs::Image;
using Channels = std::array<float, 3>;
using Point = gz::math::Vector3d;

struct Lamp
{
  Point origin;
  Point axis;
};

struct Illumination
{
  Channels direct{};
  Channels scatter{};
};
constexpr int kLinearLevels = 4096;
constexpr float kBinsPerMetre = 100.f;

struct Optics
{
  Channels transmission;
  Channels backscatter;
};

struct Frames
{
  Image rgb;
  Image depth;
};

// a ray parameter of 1 corresponds to one metre along the optical axis.
float water_distance(float axial, float ray_length, double camera_z, double vertical)
{
  const double end_z = camera_z + axial * vertical;
  if (camera_z <= 0 && end_z <= 0) {
    return axial * ray_length;
  }
  if (camera_z >= 0 && end_z >= 0) {
    return 0.f;
  }
  const double submerged_z = std::min(camera_z, end_z);
  return static_cast<float>(axial * ray_length * (submerged_z / -std::abs(end_z - camera_z)));
}

bool same_time(const Image &a, const Image &b)
{
  const auto &x = a.header().stamp();
  const auto &y = b.header().stamp();
  return x.sec() == y.sec() && x.nsec() == y.nsec();
}

bool valid_image(const Image &image, unsigned int bytes, gz::msgs::PixelFormatType type)
{
  return image.width() > 0 && image.height() > 0 && image.pixel_format_type() == type &&
         image.step() >= static_cast<std::size_t>(image.width()) * bytes &&
         image.data().size() >= static_cast<std::size_t>(image.step()) * image.height();
}
}  // namespace

class Turbidity : public rclcpp::Node
{
public:
  Turbidity() : Node("rov2_turbidity")
  {
    rcl_interfaces::msg::ParameterDescriptor range;
    range.description = "Nephelometric turbidity (NTU)";
    rcl_interfaces::msg::IntegerRange interval;
    interval.from_value = 0;
    interval.to_value = 500;
    interval.step = 1;
    range.integer_range.push_back(interval);
    declare_parameter("ntu", 0, range);
    declare_parameter("enabled", true);

    attenuation_ = calibration("attenuation_per_ntu", 1.0);
    scattering_ = calibration("backscatter_per_ntu", 1.0);
    ambient_ = calibration("backscatter_linear_rgb", 1.0);
    auto offset = calibration("camera_offset", 10.0);
    offset_.Set(offset[0], offset[1], offset[2]);
    rcl_interfaces::msg::ParameterDescriptor fixed;
    fixed.read_only = true;
    const double fov = declare_parameter("horizontal_fov", 1.919862177, fixed);
    far_ = declare_parameter("far_clip", 100.0, fixed);
    if (!std::isfinite(fov) || fov <= 0 || fov >= std::acos(-1.0) ||
      !std::isfinite(far_) || far_ <= 0 || far_ > 200)
    {
      throw std::invalid_argument("Invalid turbidity camera optics");
    }
    tangent_ = std::tan(fov / 2.0);
    load_lamps(fixed);

    for (unsigned int code = 0; code < srgb_to_linear_.size(); ++code) {
      const float c = static_cast<float>(code) / 255.f;
      srgb_to_linear_[code] = c <= .04045f ? c / 12.92f : std::pow((c + .055f) / 1.055f, 2.4f);
    }
    for (unsigned int index = 0; index < linear_to_srgb_.size(); ++index) {
      const float c = static_cast<float>(index) / (kLinearLevels - 1);
      const float srgb = c <= .0031308f ? 12.92f * c : 1.055f * std::pow(c, 1.f / 2.4f) - .055f;
      linear_to_srgb_[index] = static_cast<unsigned char>(std::lround(srgb * 255.f));
    }

    odometry_ = create_subscription<nav_msgs::msg::Odometry>(
      "/odom", rclcpp::SensorDataQoS(), [this](const nav_msgs::msg::Odometry &msg) {
        const auto &pose = msg.pose.pose;
        position_z_ = pose.position.z;
        attitude_.Set(pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z);
        have_pose_ = true;
      });
    if (!output_ ||
        !transport_.Subscribe("/rov2/camera/clean_image", &Turbidity::rgb, this) ||
        !transport_.Subscribe("/rov2/camera/turbidity_depth/depth_image", &Turbidity::depth, this) ||
        !transport_.Subscribe("/rov2/camera/tilt_cmd", &Turbidity::tilt, this) ||
        (!lamps_.empty() && !transport_.Subscribe("/rov2/camera/lights1", &Turbidity::lights, this)))
    {
      throw std::runtime_error("Cannot connect to Gazebo's turbidity camera topics");
    }
    timer_ = create_wall_timer(std::chrono::milliseconds(5), [this]() { publish(); });
  }

  ~Turbidity() override
  {
    transport_.Unsubscribe("/rov2/camera/clean_image");
    transport_.Unsubscribe("/rov2/camera/turbidity_depth/depth_image");
    transport_.Unsubscribe("/rov2/camera/tilt_cmd");
    if (!lamps_.empty()) { transport_.Unsubscribe("/rov2/camera/lights1"); }
  }

private:
  Channels calibration(const std::string &name, double maximum)
  {
    rcl_interfaces::msg::ParameterDescriptor fixed;
    fixed.read_only = true;
    const auto values = declare_parameter(name, rclcpp::PARAMETER_DOUBLE_ARRAY, fixed).get<std::vector<double>>();
    if (values.size() != 3 || std::any_of(values.begin(), values.end(), [maximum](double value) {
          return !std::isfinite(value) || value < 0 || value > maximum;
        }))
    {
      throw std::invalid_argument(name + " must have three finite values in range");
    }
    return {static_cast<float>(values[0]), static_cast<float>(values[1]), static_cast<float>(values[2])};
  }

  void load_lamps(const rcl_interfaces::msg::ParameterDescriptor &fixed)
  {
    const auto poses = declare_parameter("lamp_poses", std::vector<double>{}, fixed);
    if (poses.empty()) {
      return;
    }
    if (poses.size() != 30 || std::any_of(poses.begin(), poses.end(), [](double n) {
          return !std::isfinite(n);
        }))
    {
      throw std::invalid_argument("Expected six finite Lumen poses");
    }
    for (std::size_t i = 0; i < poses.size(); i += 5) {
      const gz::math::Quaterniond rotation(0, poses[i + 3], poses[i + 4]);
      lamps_.push_back({Point(poses[i], poses[i + 1], poses[i + 2]) - offset_,
          rotation.RotateVector(Point::UnitX)});
    }
    inner_cos_ = declare_parameter("lamp_inner_cos", .89, fixed);
    outer_cos_ = declare_parameter("lamp_outer_cos", .38, fixed);
    direct_gain_ = declare_parameter("direct_gain", 2.8, fixed);
    scatter_gain_ = declare_parameter("scatter_gain", .2, fixed);
    shadow_bias_ = declare_parameter("shadow_bias_m", .09, fixed);
    shadows_ = declare_parameter("light_shadows", false, fixed);
    if (!(-1 <= outer_cos_ && outer_cos_ < inner_cos_ && inner_cos_ <= 1) ||
      !std::isfinite(direct_gain_) || direct_gain_ < 0 ||
      !std::isfinite(scatter_gain_) || scatter_gain_ < 0 ||
      !std::isfinite(shadow_bias_) || shadow_bias_ < 0)
    {
      throw std::invalid_argument("Invalid Lumen optics");
    }
  }

  void lights(const gz::msgs::Double &message)
  {
    if (std::isfinite(message.data())) {
      // Blue Robotics specifies an exponential PWM response. This curve is an approximation.
      const double level = std::clamp(message.data(), 0.0, 1.0);
      brightness_ = std::expm1(3.0 * level) / std::expm1(3.0);
      last_lights_ = std::chrono::steady_clock::now().time_since_epoch().count();
    }
  }

  void rgb(const Image &image)
  {
    receive(image, rgb_queue_, depth_queue_, true);
  }

  void depth(const Image &image)
  {
    receive(image, depth_queue_, rgb_queue_, false);
  }

  void tilt(const gz::msgs::Double &message)
  {
    const double angle = message.data();
    if (std::isfinite(angle)) {
      tilt_ = std::clamp(angle, -GZ_PI / 2, GZ_PI / 2);
    }
  }

  void receive(const Image &image, std::deque<Image> &queue, std::deque<Image> &other, bool color)
  {
    if (!image.header().has_stamp()) {
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    const auto match = std::find_if(other.begin(), other.end(), [&image](const Image &frame) {
      return same_time(image, frame);
    });
    if (match != other.end()) {
      Image matched = std::move(*match);
      other.erase(match);
      pending_ = color ? Frames{image, std::move(matched)} : Frames{std::move(matched), image};
    } else {
      queue.push_back(image);
      if (queue.size() > 3) {
        queue.pop_front();
      }
    }
  }

  void rebuild_rays(unsigned int width, unsigned int height)
  {
    if (width == cols_.size() && height == rows_.size()) {
      return;
    }
    cols_.resize(width);
    rows_.resize(height);
    lengths_.resize(static_cast<std::size_t>(width) * height);
    const double focal = width / (2.0 * tangent_);
    for (unsigned int x = 0; x < width; ++x) {
      cols_[x] = (width / 2.0 - x - .5) / focal;
    }
    for (unsigned int y = 0; y < height; ++y) {
      rows_[y] = (height / 2.0 - y - .5) / focal;
      for (unsigned int x = 0; x < width; ++x) {
        lengths_[static_cast<std::size_t>(y) * width + x] =
          std::sqrt(1.0 + cols_[x] * cols_[x] + rows_[y] * rows_[y]);
      }
    }
    lut_.resize(1 + static_cast<std::size_t>(
      far_ * kBinsPerMetre * *std::max_element(lengths_.begin(), lengths_.end())));
    cached_ntu_ = -1;
  }

  void rebuild_optics(int ntu)
  {
    if (ntu == cached_ntu_) {
      return;
    }
    for (std::size_t bin = 0; bin < lut_.size(); ++bin) {
      const float exposure = ntu * (static_cast<float>(bin) / kBinsPerMetre);
      for (unsigned int channel = 0; channel < 3; ++channel) {
        lut_[bin].transmission[channel] = std::exp(-attenuation_[channel] * exposure);
        lut_[bin].backscatter[channel] = ambient_[channel] *
          (1.f - std::exp(-scattering_[channel] * exposure));
      }
    }
    cached_ntu_ = ntu;
  }

  const Optics &optics_at(float distance) const
  {
    return lut_[std::min(static_cast<std::size_t>(distance * kBinsPerMetre + .5f), lut_.size() - 1)];
  }

  float depth_at(const Image &depth, unsigned int x, unsigned int y) const
  {
    float value;
    std::memcpy(&value, depth.data().data() + static_cast<std::size_t>(y) * depth.step() +
      x * sizeof(float), sizeof(value));
    return value;
  }

  Point normal_at(const Image &depth, unsigned int x, unsigned int y, float z) const
  {
    if (x + 1 < depth.width() && y + 1 < depth.height()) {
      const float right = depth_at(depth, x + 1, y);
      const float down = depth_at(depth, x, y + 1);
      if (std::abs(right - z) < .12 * z && std::abs(down - z) < .12 * z) {
        const Point here(z, z * cols_[x], z * rows_[y]);
        const Point dx = Point(right, right * cols_[x + 1], right * rows_[y]) - here;
        const Point dy = Point(down, down * cols_[x], down * rows_[y + 1]) - here;
        const Point normal = dy.Cross(dx);
        if (normal.Length() > 1e-10) {
          return normal.Normalized();
        }
      }
    }
    return -Point::UnitX;
  }

  bool eclipsed(const Image &depth, const Point &origin, const Point &target) const
  {
    const double focal = depth.width() / (2.0 * tangent_);
    for (const double fraction : {.25, .5, .75}) {
      const Point p = origin + (target - origin) * fraction;
      if (p.X() <= .05) {
        continue;
      }
      const int x = std::lround(depth.width() / 2.0 - .5 - focal * p.Y() / p.X());
      const int y = std::lround(depth.height() / 2.0 - .5 - focal * p.Z() / p.X());
      if (x >= 0 && y >= 0 && x < static_cast<int>(depth.width()) &&
          y < static_cast<int>(depth.height()))
      {
        const float front = depth_at(depth, x, y);
        if (front > 0 && front + shadow_bias_ < p.X()) {
          return true;
        }
      }
    }
    return false;
  }

  double beam(const Lamp &lamp, const Point &direction) const
  {
    const double weight = std::clamp((lamp.axis.Dot(direction) - outer_cos_) /
      (inner_cos_ - outer_cos_), 0.0, 1.0);
    return weight * weight * (3.0 - 2.0 * weight);
  }

  Illumination illuminate(const Image &depth, unsigned int x, unsigned int y,
    const std::vector<Lamp> &lamps, double level, const Point &up, double camera_z, int ntu) const
  {
    Illumination result;
    const float axial = depth_at(depth, x, y);
    if (!(axial > 0)) {
      return result;
    }
    const Point ray(1.0, cols_[x], rows_[y]);
    const double ray_length = ray.Length();
    const auto target = ray * std::min(axial, far_);
    const bool surface = std::isfinite(axial) && axial <= far_;
    const Point normal = surface ? normal_at(depth, x, y, axial) : Point::Zero;
    const float visible_water = water_distance(std::min(axial, far_), ray_length, camera_z, up.Dot(ray));
    // Single sample for the light entering the camera ray. This represents local veil,
    // independently of the ambient backscatter and surface illumination.
    const Point sample_point = ray * std::min(1.0 / ray_length, std::min(axial, far_) * .5);
    for (const auto &lamp : lamps) {
      const double lamp_z = camera_z + up.Dot(lamp.origin);
      if (surface) {
        const Point to_surface = target - lamp.origin;
        const double distance = std::max(.01, to_surface.Length());
        const Point direction = to_surface / distance;
        const double power = level * direct_gain_ * beam(lamp, direction) *
          std::max(0.0, -normal.Dot(direction)) / (.16 + distance * distance);
        if (power > 0 && !(shadows_ && eclipsed(depth, lamp.origin, target))) {
          const auto &path = optics_at(water_distance(distance, 1.f, lamp_z, up.Dot(direction)));
          for (unsigned int c = 0; c < 3; ++c) {
            result.direct[c] += power * path.transmission[c];
          }
        }
      }
      if (ntu > 0 && visible_water > 0 && camera_z + up.Dot(sample_point) < 0) {
        const Point to_medium = sample_point - lamp.origin;
        const double distance = std::max(.01, to_medium.Length());
        const Point direction = to_medium / distance;
        const double power = level * scatter_gain_ * beam(lamp, direction) /
          (.25 + distance * distance);
        if (power > 0) {
          const auto &path = optics_at(water_distance(distance, 1.f, lamp_z, up.Dot(direction)));
          const auto &veil = optics_at(visible_water);
          for (unsigned int c = 0; c < 3; ++c) {
            result.scatter[c] += power * path.transmission[c] * veil.backscatter[c];
          }
        }
      }
    }
    return result;
  }

  void apply(Frames &frames, int ntu, double level)
  {
    if (!valid_image(frames.rgb, 3, gz::msgs::RGB_INT8) ||
        !valid_image(frames.depth, sizeof(float), gz::msgs::R_FLOAT32) ||
        frames.rgb.width() != frames.depth.width() || frames.rgb.height() != frames.depth.height())
    {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Invalid synchronized RGB/depth frame");
      return;
    }
    const auto width = frames.rgb.width();
    const auto height = frames.rgb.height();
    rebuild_rays(width, height);
    rebuild_optics(ntu);

    const gz::math::Quaterniond pitch(0, tilt_.load(), 0);
    const auto optical = attitude_ * pitch;
    std::vector<Lamp> lights;
    if (level > 0) {
      for (const auto &lamp : lamps_) {
        lights.push_back({pitch.RotateVectorReverse(lamp.origin),
          pitch.RotateVectorReverse(lamp.axis)});
      }
      light_row_.resize((width + 1) / 2);
    }
    const gz::math::Vector3d up = optical.RotateVectorReverse(gz::math::Vector3d::UnitZ);
    const double camera_z = position_z_ + attitude_.RotateVector(offset_).Z();
    const auto *depth = frames.depth.data().data();
    auto *pixels = reinterpret_cast<unsigned char *>(frames.rgb.mutable_data()->data());
    for (unsigned int y = 0; y < height; ++y) {
      const auto *depth_row = depth + static_cast<std::size_t>(y) * frames.depth.step();
      auto *pixel = pixels + static_cast<std::size_t>(y) * frames.rgb.step();
      const double base_vertical = up.X() + up.Z() * rows_[y];
      for (unsigned int x = 0; x < width; ++x, pixel += 3) {
        if (!lights.empty() && y % 2 == 0 && x % 2 == 0) {
          light_row_[x / 2] = illuminate(frames.depth, x, y, lights, level, up, camera_z, ntu);
        }
        float axial = 0.f;
        std::memcpy(&axial, depth_row + x * sizeof(float), sizeof(float));
        if (!(axial > 0.f)) {
          continue;  // NaN, negative infinity (too near) and invalid data.
        }
        const float distance = water_distance(std::min(axial, far_),
          lengths_[static_cast<std::size_t>(y) * width + x], camera_z,
          base_vertical + up.Y() * cols_[x]);
        const auto &coefficients = optics_at(distance);
        const Illumination lit = lights.empty() ? Illumination{} : light_row_[x / 2];
        if (lights.empty() && distance < .005f) {
          continue;
        }
        for (unsigned int channel = 0; channel < 3; ++channel) {
          const float linear = srgb_to_linear_[pixel[channel]] * (1.f + lit.direct[channel]) *
            coefficients.transmission[channel] + coefficients.backscatter[channel] + lit.scatter[channel];
          const auto index = static_cast<unsigned int>(std::clamp(linear, 0.f, 1.f) *
            (kLinearLevels - 1) + .5f);
          pixel[channel] = linear_to_srgb_[index];
        }
      }
    }
  }

  void publish()
  {
    std::optional<Frames> pair;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      pair.swap(pending_);
    }
    if (!pair) {
      return;
    }
    const int ntu = get_parameter("enabled").as_bool() ? get_parameter("ntu").as_int() : 0;
    const auto last = std::chrono::steady_clock::duration(last_lights_.load());
    const auto now = std::chrono::steady_clock::now().time_since_epoch();
    const double level = last.count() && now - last < std::chrono::seconds(1) ? brightness_.load() : 0.;
    if (have_pose_ && (ntu > 0 || level > 0)) {
      apply(*pair, ntu, level);
    }
    output_.Publish(pair->rgb);
  }

  std::mutex mutex_;
  std::deque<Image> rgb_queue_, depth_queue_;
  std::optional<Frames> pending_;
  std::atomic<double> tilt_{0.};
  gz::math::Quaterniond attitude_;
  gz::math::Vector3d offset_;
  double position_z_ = 0.;
  bool have_pose_ = false;
  double tangent_ = 0.;
  float far_ = 100.f;
  int cached_ntu_ = -1;
  Channels attenuation_{}, scattering_{}, ambient_{};
  std::array<float, 256> srgb_to_linear_{};
  std::array<unsigned char, kLinearLevels> linear_to_srgb_{};
  std::vector<double> cols_, rows_;
  std::vector<float> lengths_;
  std::vector<Optics> lut_;
  std::vector<Lamp> lamps_;
  std::vector<Illumination> light_row_;
  std::atomic<double> brightness_{0.};
  std::atomic<std::chrono::steady_clock::rep> last_lights_{0};
  double inner_cos_ = .89;
  double outer_cos_ = .38;
  double direct_gain_ = 2.8;
  double scatter_gain_ = .2;
  double shadow_bias_ = .09;
  bool shadows_ = false;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_;
  rclcpp::TimerBase::SharedPtr timer_;
  gz::transport::Node transport_;
  gz::transport::Node::Publisher output_ =
    transport_.Advertise<Image>("/rov2/camera/image_raw");
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Turbidity>());
  rclcpp::shutdown();
}
