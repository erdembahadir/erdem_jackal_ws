// Hesai XT32 PointCloud2 -> the layout FAST-LIO's Velodyne handler reads.
//
// XT32 (hesai ros driver on this robot): x y z intensity (float32), ring (uint16), timestamp (float64, ABSOLUTE seconds
// since epoch, one value per point), point_step 26, 32 rings x 4000 columns, header.stamp = time of the first point.
// FAST-LIO (lidar_type 2) wants x y z intensity (float32), time (float32, seconds relative to the scan start) and
// ring (uint16).  Nothing else is changed: no points are dropped except non-finite ones, no resampling.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

using sensor_msgs::msg::PointCloud2;

class Xt32ToFastlio : public rclcpp::Node
{
public:
  Xt32ToFastlio() : Node("xt32_to_fastlio")
  {
    const auto in = declare_parameter<std::string>("input", "/j100_0948/sensors/lidar3d_0/points");
    const auto out = declare_parameter<std::string>("output", "/erdem/lidar_fastlio");
    pub_ = create_publisher<PointCloud2>(out, rclcpp::SensorDataQoS());
    sub_ = create_subscription<PointCloud2>(in, rclcpp::SensorDataQoS(), [this](PointCloud2::ConstSharedPtr m) {on_cloud(*m);});
    RCLCPP_INFO(get_logger(), "xt32_to_fastlio: %s -> %s", in.c_str(), out.c_str());
  }

private:
  static bool find(const PointCloud2 & m, const char * name, uint8_t type, uint32_t & offset)
  {
    for (const auto & f : m.fields) {
      if (f.name == name) {
        if (f.datatype != type) return false;
        offset = f.offset;
        return true;
      }
    }
    return false;
  }

  void on_cloud(const PointCloud2 & m)
  {
    using F = sensor_msgs::msg::PointField;
    uint32_t ox, oy, oz, oi, orng, ot;
    if (!find(m, "x", F::FLOAT32, ox) || !find(m, "y", F::FLOAT32, oy) || !find(m, "z", F::FLOAT32, oz) ||
      !find(m, "intensity", F::FLOAT32, oi) || !find(m, "ring", F::UINT16, orng) || !find(m, "timestamp", F::FLOAT64, ot))
    {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
        "input cloud lacks x/y/z/intensity (float32), ring (uint16) or timestamp (float64)");
      return;
    }
    const size_t n = static_cast<size_t>(m.width) * m.height;
    const uint8_t * src = m.data.data();
    // scan start = smallest point time (the driver sets header.stamp to the first point, but do not rely on it)
    double t0 = 1e300;
    for (size_t i = 0; i < n; i++) {
      double t;
      std::memcpy(&t, src + i * m.point_step + ot, sizeof t);
      if (std::isfinite(t)) t0 = std::min(t0, t);
    }
    if (t0 > 1e299) return;

    PointCloud2 o;
    o.header = m.header;
    o.header.stamp = rclcpp::Time(static_cast<int64_t>(t0 * 1e9));
    o.height = 1;
    o.is_bigendian = false;
    o.is_dense = true;
    auto add = [&o](const char * name, uint32_t off, uint8_t type) {
        F f;
        f.name = name; f.offset = off; f.datatype = type; f.count = 1;
        o.fields.push_back(f);
      };
    add("x", 0, F::FLOAT32); add("y", 4, F::FLOAT32); add("z", 8, F::FLOAT32); add("intensity", 12, F::FLOAT32);
    add("time", 16, F::FLOAT32); add("ring", 20, F::UINT16);
    o.point_step = 24;
    o.data.resize(n * 24);
    uint8_t * dst = o.data.data();
    size_t k = 0;
    for (size_t i = 0; i < n; i++) {
      const uint8_t * p = src + i * m.point_step;
      float x, y, z, in;
      double t;
      uint16_t r;
      std::memcpy(&x, p + ox, 4); std::memcpy(&y, p + oy, 4); std::memcpy(&z, p + oz, 4);
      std::memcpy(&in, p + oi, 4); std::memcpy(&r, p + orng, 2); std::memcpy(&t, p + ot, 8);
      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) || !std::isfinite(t)) continue;
      const float rel = static_cast<float>(t - t0);
      uint8_t * q = dst + k * 24;
      std::memcpy(q, &x, 4); std::memcpy(q + 4, &y, 4); std::memcpy(q + 8, &z, 4); std::memcpy(q + 12, &in, 4);
      std::memcpy(q + 16, &rel, 4); std::memcpy(q + 20, &r, 2);
      std::memset(q + 22, 0, 2);
      k++;
    }
    o.width = static_cast<uint32_t>(k);
    o.row_step = o.width * o.point_step;
    o.data.resize(k * 24);
    pub_->publish(o);
  }

  rclcpp::Subscription<PointCloud2>::SharedPtr sub_;
  rclcpp::Publisher<PointCloud2>::SharedPtr pub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Xt32ToFastlio>());
  rclcpp::shutdown();
  return 0;
}
