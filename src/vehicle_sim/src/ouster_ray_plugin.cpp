#include <gazebo/gazebo.hh>
#include <gazebo/sensors/RaySensor.hh>
#include <gazebo/sensors/Sensor.hh>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/PointField.h>
#include <ignition/math/Pose3.hh>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <functional>
#include <memory>
#include <vector>

namespace vehicle_sim {
class OusterRayPlugin : public gazebo::SensorPlugin {
 public:
  void Load(gazebo::sensors::SensorPtr parent, sdf::ElementPtr sdf) override {
    ray_ = std::dynamic_pointer_cast<gazebo::sensors::RaySensor>(parent);
    if (!ray_ || !ros::isInitialized()) {
      gzerr << "vehicle_sim_ouster requires a CPU ray sensor and gazebo_ros API plugin\n";
      return;
    }
    frame_ = sdf->Get<std::string>("frameName");
    sensor_from_lidar_ = sdf->Get<ignition::math::Pose3d>("cloudPose");
    node_.reset(new ros::NodeHandle());
    publisher_ = node_->advertise<sensor_msgs::PointCloud2>(sdf->Get<std::string>("topicName"), 2);
    connection_ = ray_->ConnectUpdated(std::bind(&OusterRayPlugin::OnScan, this));
    ray_->SetActive(true);
  }

 private:
  template <typename T> void Write(std::vector<uint8_t>& data, size_t offset, T value) {
    std::memcpy(data.data() + offset, &value, sizeof(T));
  }
  void OnScan() {
    if (publisher_.getNumSubscribers() == 0) return;
    const int columns = ray_->RangeCount(), rings = ray_->VerticalRangeCount();
    std::vector<double> ranges;
    ray_->Ranges(ranges);
    if (columns < 2 || rings < 1 || ranges.size() != static_cast<size_t>(columns * rings)) return;
    sensor_msgs::PointCloud2 cloud;
    const auto stamp = ray_->LastMeasurementTime();
    cloud.header.stamp = ros::Time(stamp.sec, stamp.nsec);
    cloud.header.frame_id = frame_;
    cloud.height = 1;
    cloud.point_step = 32;
    cloud.is_bigendian = false;
    cloud.is_dense = true;
    const char* names[] = {"x", "y", "z", "intensity", "t", "reflectivity", "ring", "ambient", "range"};
    const uint32_t offsets[] = {0, 4, 8, 12, 16, 20, 22, 24, 28};
    const uint8_t types[] = {7, 7, 7, 7, 6, 4, 4, 4, 6};
    for (int i = 0; i < 9; ++i) {
      sensor_msgs::PointField field;
      field.name = names[i]; field.offset = offsets[i]; field.datatype = types[i]; field.count = 1;
      cloud.fields.push_back(field);
    }
    cloud.data.reserve(columns * rings * cloud.point_step);
    for (int ring = 0; ring < rings; ++ring) {
      const double elevation = rings == 1 ? ray_->VerticalAngleMin().Radian() :
        ray_->VerticalAngleMin().Radian() + ring * (ray_->VerticalAngleMax() - ray_->VerticalAngleMin()).Radian() / (rings - 1);
      for (int col = 0; col < columns; ++col) {
        const double range = ranges[ring * columns + col];
        if (!std::isfinite(range) || range <= ray_->RangeMin() || range >= ray_->RangeMax()) continue;
        const double azimuth = ray_->AngleMin().Radian() + col *
          (ray_->AngleMax() - ray_->AngleMin()).Radian() / (columns - 1);
        const ignition::math::Vector3d local(range * std::cos(elevation) * std::cos(azimuth),
          range * std::cos(elevation) * std::sin(azimuth), range * std::sin(elevation));
        const auto point = sensor_from_lidar_.Rot().RotateVector(local) + sensor_from_lidar_.Pos();
        const size_t offset = cloud.data.size();
        cloud.data.resize(offset + cloud.point_step, 0);
        Write<float>(cloud.data, offset, point.X());
        Write<float>(cloud.data, offset + 4, point.Y());
        Write<float>(cloud.data, offset + 8, point.Z());
        Write<float>(cloud.data, offset + 12, 100.0f);
        // CPU ray returns an instantaneous snapshot. t=0 is deliberate: adding
        // fictitious scan times would make LIO deskew an already undistorted cloud.
        Write<uint32_t>(cloud.data, offset + 16, 0);
        Write<uint16_t>(cloud.data, offset + 20, 100);
        Write<uint16_t>(cloud.data, offset + 22, ring);
        Write<uint16_t>(cloud.data, offset + 24, 0);
        Write<uint32_t>(cloud.data, offset + 28, static_cast<uint32_t>(range * 1000));
      }
    }
    cloud.width = cloud.data.size() / cloud.point_step;
    cloud.row_step = cloud.data.size();
    if (cloud.width) publisher_.publish(cloud);
  }
  gazebo::sensors::RaySensorPtr ray_;
  std::unique_ptr<ros::NodeHandle> node_;
  ros::Publisher publisher_;
  gazebo::event::ConnectionPtr connection_;
  std::string frame_;
  ignition::math::Pose3d sensor_from_lidar_;
};
GZ_REGISTER_SENSOR_PLUGIN(OusterRayPlugin)
}
