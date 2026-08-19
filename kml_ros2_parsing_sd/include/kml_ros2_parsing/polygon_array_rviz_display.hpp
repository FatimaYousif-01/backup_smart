/*
 * This code is copied for a large part from the original RViz2 Polygon display
 * and adapted to draw multiple polygons stored in a PolygonArray message that is defined within
 * this package. The adaptions were inspired by the ROS 1 jsk_visualization package:
 * https://github.com/jsk-ros-pkg/jsk_visualization
 * 
*/

#ifndef KML_ROS2_PARSING__POLYGON_ARRAY_RVIZ_DISPLAY_HPP__
#define KML_ROS2_PARSING__POLYGON_ARRAY_RVIZ_DISPLAY_HPP__

#include "rviz_common/message_filter_display.hpp"

#include "geometry_msgs/msg/polygon.hpp"
#include "kml_ros2_parsing/msg/polygon_array.hpp"


namespace Ogre
{
class ManualObject;
}

namespace rviz_common
{
namespace properties
{
class ColorProperty;
class FloatProperty;
}  // namespace properties
}  // namespace rviz_common


namespace kml_ros2_parsing
{
class PolygonArrayDisplay 
  : public rviz_common::MessageFilterDisplay<kml_ros2_parsing::msg::PolygonArray>
{
  Q_OBJECT

public:
  PolygonArrayDisplay();
  ~PolygonArrayDisplay() override;

  void onInitialize() override;

  void reset() override;

protected:
  void processMessage(kml_ros2_parsing::msg::PolygonArray::ConstSharedPtr msg) override;

  std::vector<Ogre::ManualObject*> manual_objects_;
  std::vector<Ogre::SceneNode*> scene_nodes_;
  Ogre::MaterialPtr material_;

  rviz_common::properties::ColorProperty * color_property_;
  rviz_common::properties::FloatProperty * alpha_property_;
};

}  // kml_ros2_parsing

#endif  // KML_ROS2_PARSING__POLYGON_ARRAY_RVIZ_DISPLAY_HPP__