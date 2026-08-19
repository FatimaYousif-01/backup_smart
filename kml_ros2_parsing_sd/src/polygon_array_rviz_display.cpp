/*
 * This code is copied for a large part from the original RViz2 Polygon display
 * and adapted to draw multiple polygons stored in a PolygonArray message that is defined within
 * this package. The adaptions were inspired by the ROS 1 jsk_visualization package:
 * https://github.com/jsk-ros-pkg/jsk_visualization
 *
*/

#include <kml_ros2_parsing/polygon_array_rviz_display.hpp>

#include <OgreSceneNode.h>
#include <OgreSceneManager.h>
#include <OgreManualObject.h>
#include <OgreBillboardSet.h>
#include <OgreMaterialManager.h>
#include <OgreTechnique.h>

#include <string>

#include "rviz_common/display_context.hpp"
#include "rviz_common/frame_manager_iface.hpp"
#include "rviz_common/logging.hpp"
#include "rviz_common/properties/color_property.hpp"
#include "rviz_common/properties/float_property.hpp"
#include "rviz_common/properties/parse_color.hpp"
#include "rviz_common/validate_floats.hpp"
#include "rviz_rendering/material_manager.hpp"

namespace kml_ros2_parsing
{

PolygonArrayDisplay::PolygonArrayDisplay()
{
  color_property_ = new rviz_common::properties::ColorProperty(
    "Color", QColor(25, 255, 0),
    "Color of the polygons.", this, SLOT(queueRender()));
  alpha_property_ = new rviz_common::properties::FloatProperty(
    "Alpha", 1.0f,
    "Transparency of the polygons.", this, SLOT(queueRender()));
  alpha_property_->setMin(0);
  alpha_property_->setMax(1);

  static int polygon_count = 0;
  std::string material_name = "PolygonArrayMaterial" + std::to_string(polygon_count++);
  material_ = rviz_rendering::MaterialManager::createMaterialWithNoLighting(material_name);
}

PolygonArrayDisplay::~PolygonArrayDisplay()
{
  for (size_t i = 0; i < manual_objects_.size(); i++) {
    scene_manager_->destroyManualObject(manual_objects_[i]);
    scene_manager_->destroySceneNode(scene_nodes_[i]);
  }
}

void PolygonArrayDisplay::onInitialize()
{
  MFDClass::onInitialize();

}

void PolygonArrayDisplay::reset()
{
  MFDClass::reset();
  for (size_t i = 0; i < manual_objects_.size(); i++) {
    manual_objects_[i]->clear();
  }
}

bool validateFloats(kml_ros2_parsing::msg::PolygonArray::ConstSharedPtr msg)
{
  for (geometry_msgs::msg::Polygon polygon : msg->polygons) {
    if (!rviz_common::validateFloats(polygon.points)) {return false;}
  }
  return true;
}

void PolygonArrayDisplay::processMessage(kml_ros2_parsing::msg::PolygonArray::ConstSharedPtr msg)
{

  if (!validateFloats(msg)) {
    setStatus(
      rviz_common::properties::StatusProperty::Error, "Topic",
      "Message contained invalid floating point values (nans or infs)");
    return;
  }

  if (!updateFrame(msg->header.frame_id, msg->header.stamp)) {
    setMissingTransformToFixedFrame(msg->header.frame_id);
    return;
  }
  setTransformOk();

  manual_objects_.clear();

  Ogre::ColourValue color = rviz_common::properties::qtToOgre(color_property_->getColor());
  color.a = alpha_property_->getFloat();
  rviz_rendering::MaterialManager::enableAlphaBlending(material_, color.a);


  for (geometry_msgs::msg::Polygon polygon : msg->polygons) {

    size_t num_points = polygon.points.size();

    if (num_points > 0) {
      Ogre::SceneNode * scene_node = scene_node_->createChildSceneNode();
      Ogre::ManualObject * manual_object = scene_manager_->createManualObject();
      manual_object->estimateVertexCount(num_points);
      manual_object->begin(
        material_->getName(), Ogre::RenderOperation::OT_LINE_STRIP, "rviz_rendering");

      for (uint32_t i = 0; i < num_points + 1; ++i) {
        const geometry_msgs::msg::Point32 & msg_point = polygon.points[i % num_points];
        manual_object->position(msg_point.x, msg_point.y, msg_point.z);
        manual_object->colour(color);
      }

      manual_object->setDynamic(true);
      scene_node->attachObject(manual_object);
      manual_object->end();
      manual_objects_.push_back(manual_object);
      scene_nodes_.push_back(scene_node);
    }
  }
}

}  // namespace kml_ros2_parsing

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(kml_ros2_parsing::PolygonArrayDisplay, rviz_common::Display)
