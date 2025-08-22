#include <iostream>
#include <fstream>
#include <sstream>
#include <algorithm>
#include <dirent.h>

#include <ros/ros.h>
#include <quadrotor_msgs/ImageTarget.h>
#include <image_transport/image_transport.h>
#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/image_encodings.h>
#include "geometry_msgs/Twist.h"

#include <opencv2/core/core.hpp>
#include <opencv2/highgui/highgui.hpp>

#include "kcftracker.hpp"

static const std::string RGB_WINDOW = "RGB Image window";

#define Max_linear_speed 0.5
#define Min_linear_speed 0.1
#define Min_distance 1.5
#define Max_distance 5.0
#define Max_rotation_speed 0.75

float linear_speed = 0;
float rotation_speed = 0;

float k_linear_speed = (Max_linear_speed - Min_linear_speed) / (Max_distance - Min_distance);
float h_linear_speed = Min_linear_speed - k_linear_speed * Min_distance;

float k_rotation_speed = 0.004;
float h_rotation_speed_left = 1.2;
float h_rotation_speed_right = 1.36;

int ERROR_OFFSET_X_left1 = 100;
int ERROR_OFFSET_X_left2 = 300;
int ERROR_OFFSET_X_right1 = 340;
int ERROR_OFFSET_X_right2 = 540;

cv::Mat rgbimage;
cv::Mat depthimage;
cv::Rect selectRect;
cv::Point origin;
cv::Rect result;

bool select_flag = false;
bool bRenewROI = false; // the flag to enable the implementation of KCF algorithm for the new chosen ROI
bool bBeginKCF = false;
bool enable_get_depth = false;

bool HOG = true;
bool FIXEDWINDOW = false;
bool MULTISCALE = true;
bool SILENT = true;
bool LAB = false;

// Create KCFTracker object
KCFTracker tracker(HOG, FIXEDWINDOW, MULTISCALE, LAB);

float dist_val[5];

// TODO鼠标回调
void onMouse(int event, int x, int y, int, void *)
{
  if (select_flag)
  {
    selectRect.x = MIN(origin.x, x);
    selectRect.y = MIN(origin.y, y);
    selectRect.width = abs(x - origin.x);
    selectRect.height = abs(y - origin.y);
    selectRect &= cv::Rect(0, 0, rgbimage.cols, rgbimage.rows);
  }
  if (event == cv::EVENT_LBUTTONDOWN)
  {
    bBeginKCF = false;
    select_flag = true;
    origin = cv::Point(x, y);
    selectRect = cv::Rect(x, y, 0, 0);
  }
  else if (event == cv::EVENT_LBUTTONUP)
  {
    select_flag = false;
    bRenewROI = true;
  }
}

class ImageConverter
{
  ros::NodeHandle nh_;
  image_transport::ImageTransport it_;
  image_transport::Subscriber image_sub_;

public:
  ros::Publisher pub;

  ImageConverter()
      : it_(nh_)
  {

    image_sub_ = it_.subscribe("/uav0/camera/rgb/image_raw", 1,
                               &ImageConverter::imageCb, this);
    pub = nh_.advertise<quadrotor_msgs::ImageTarget>("/image_target", 10);
    cv::namedWindow(RGB_WINDOW);
  }

  ~ImageConverter()
  {
    cv::destroyWindow(RGB_WINDOW);
  }

  void imageCb(const sensor_msgs::ImageConstPtr &msg)
  {
    cv_bridge::CvImagePtr cv_ptr;
    int image_width = 0;
    int image_height = 0;
    try
    {
      cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
      image_width = msg->width;
      image_height = msg->height;
    }
    catch (cv_bridge::Exception &e)
    {
      ROS_ERROR("cv_bridge exception: %s", e.what());
      return;
    }

    cv_ptr->image.copyTo(rgbimage);

    cv::setMouseCallback(RGB_WINDOW, onMouse, 0);

    if (bRenewROI)
    {

      tracker.init(selectRect, rgbimage);
      bBeginKCF = true;
      bRenewROI = false;
    }
    if (bBeginKCF)
    {
      result = tracker.update(rgbimage);
      quadrotor_msgs::ImageTarget msg;
      msg.header.stamp = ros::Time::now();
      msg.pix_coord.x = result.x + result.width / 2 ;
      msg.pix_coord.y = result.y + result.height / 2 ;
      msg.pix_coord.z =  0;
      pub.publish(msg);
      cv::rectangle(rgbimage, result, cv::Scalar(0, 0, 255), 1, 8);
    }
    else
      cv::rectangle(rgbimage, selectRect, cv::Scalar(255, 0, 0), 2, 8, 0);

    cv::imshow(RGB_WINDOW, rgbimage);
    cv::waitKey(1);
  }
};
int main(int argc, char **argv)
{
  ros::init(argc, argv, "kcf_tracker");
  ImageConverter ic;

  std::cout << " kcf_tracker Node Start,Please Selected Target" << std::endl;
  while (ros::ok())
  {
    ros::spinOnce();

    if (cv::waitKey(1) == 'q')
      break;
  }

  return 0;
}
