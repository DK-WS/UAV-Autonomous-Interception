#ifndef DRONE_STATUS_DISPLAY_H
#define DRONE_STATUS_DISPLAY_H

#include <rviz/message_filter_display.h>
#include <rviz/properties/color_property.h>
#include <rviz/properties/float_property.h>
#include <rviz/properties/bool_property.h>
#include <mavros_msgs/State.h>

namespace drone_rviz_plugin
{

class DroneStatusDisplay : public rviz::MessageFilterDisplay<mavros_msgs::State>
{
Q_OBJECT

public:
    DroneStatusDisplay();
    virtual ~DroneStatusDisplay();

protected:
    virtual void onInitialize();
    virtual void reset();
    virtual void processMessage(const mavros_msgs::State::ConstPtr& msg);

private:
    rviz::ColorProperty* color_property_;
    rviz::FloatProperty* scale_property_;
    rviz::BoolProperty* show_trail_property_;
    
    Ogre::SceneNode* scene_node_;
    Ogre::ManualObject* trail_object_;
    
    std::vector<Ogre::Vector3> trail_points_;
};

} // namespace drone_rviz_plugin

#endif
