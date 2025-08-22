#include <ros/ros.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/CameraInfo.h>
#include <geometry_msgs/Point.h>
#include <geometry_msgs/PointStamped.h>
#include <quadrotor_msgs/ImageTarget.h>

#include <cv_bridge/cv_bridge.h>
#include <image_transport/image_transport.h>
#include <opencv2/highgui/highgui.hpp>
#include <opencv2/imgproc/imgproc.hpp>
#include <visualization_msgs/Marker.h>
#include <Eigen/Dense>
using namespace std;
using namespace cv;

#define SRC_WINDOW_NAME "redball"
#define MID_WINDOW_NAME "redball_gray"
sensor_msgs::CameraInfo camera_info_msg;
ros::Publisher cam_p_pub;
ros::Publisher img_p_pub;
// ros::Publisher vis_pub;

// rgb图像
Mat RBGImage;
// 深度图像
Mat depthImage;
float d_value;


bool isDepthRecv = false;

void cameraInfoCallback(const sensor_msgs::CameraInfoConstPtr &msg)
{
    camera_info_msg = *msg;
}

void imageCallback(const sensor_msgs::ImageConstPtr &msg)
{
    try
    {
        // Convert ROS image message to OpenCV image
        cv_bridge::CvImagePtr cv_ptr;
        cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
        Mat srcImage, dstImage;
        Mat channel[3];
        srcImage = cv_ptr->image;
        imshow(SRC_WINDOW_NAME, srcImage);

        // Red ball detection
        int g_nHm = 9; // You can use a trackbar to adjust this value
        split(srcImage, channel);
        channel[0] = channel[0].mul(.1 * g_nHm);
        channel[1] = channel[1].mul(.1 * g_nHm);
        channel[2] = channel[2] - channel[0] - channel[1];
        channel[2] = 3 * channel[2];
        // imshow(MID_WINDOW_NAME, channel[2]);
        dstImage = channel[2];
        GaussianBlur(dstImage, dstImage, Size(9, 9), 2, 2);

        vector<Vec3f> circles;
        HoughCircles(dstImage, circles, HOUGH_GRADIENT, 1, srcImage.rows / 5, 200, 16, 0, 0);
        // Camera intrinsics
        double fx = camera_info_msg.K[0];
        double fy = camera_info_msg.K[4];
        double cx = camera_info_msg.K[2];
        double cy = camera_info_msg.K[5];
        double x_size = dstImage.cols;
        double y_size = dstImage.rows;
        // Display results
        for (size_t i = 0; i < circles.size(); i++)
        {
            Point center(cvRound(circles[i][0]), cvRound(circles[i][1]));
            int radius = cvRound(circles[i][2]);
            cout << "Pix Coordinates:(" << center.x << ", " << center.y << ")" << endl;

            // 图像坐标系下的坐标
            double x_img = (center.x - x_size / 2);
            double y_img = (center.y - y_size / 2);
            cout << "Image Coordinates: (" << x_img << ", " << y_img << "," << fx << ")" << endl;

            quadrotor_msgs::ImageTarget point_img; // uvf
         
            point_img.header.stamp = ros::Time::now();
            point_img.pix_coord.x = x_img;
            point_img.pix_coord.y = y_img;
            point_img.pix_coord.z = fx;
            img_p_pub.publish(point_img);

            // 画圆与圆心
            circle(srcImage, center, 3, Scalar(0, 255, 0), -1, 8, 0);
            circle(srcImage, center, radius, Scalar(155, 50, 255), 3, 8, 0);

            // 找出深度信息
            if(isDepthRecv)
            {
                 double d = depthImage.at<double>(center.x,center.y);           //读取深度值，数据类型为ushort单位为ｍｍ
    // d_value = float(d)/1000 ;      //强制转换
    cout<< "Value of depthImage's pixel= "<<d<<endl;    //读取深度值
            }
            

            // 计算距离
            double dis = fx * 0.05 / (radius);

            // 相机坐标系
            double x_cam = (center.x - cx) * dis / fx;
            double y_cam = (center.y - cy) * dis / fy;
            double z_cam = dis;
            cout << "Camera Coordinates: (" << x_cam << ", " << y_cam << ", " << z_cam << ")" << endl;
            // geometry_msgs::PointStamped point_cam;
            // point_cam.header.frame_id = "base_link";
            // point_cam.header.stamp = ros::Time::now();
            // point_cam.point.x = x_cam;
            // point_cam.point.y = y_cam;
            // point_cam.point.z = z_cam;

            // cam_p_pub.publish(point_cam);
        }
        // Display the images
        imshow(SRC_WINDOW_NAME, srcImage);
        // imshow(MID_WINDOW_NAME, dstImage);
        waitKey(1);
    }
    catch (cv_bridge::Exception &e)
    {
        ROS_ERROR("cv_bridge exception: %s", e.what());
        return;
    }
}

void depthCallback(const sensor_msgs::Image::ConstPtr&msg)
{
    cv_bridge::CvImagePtr Dest ;
    Dest = cv_bridge::toCvCopy(msg,sensor_msgs::image_encodings::TYPE_16UC1);

    depthImage = Dest->image;
    //cout<<"Output some info about the depth image in cv format"<<endl;
    //cout<< "Rows of the depth iamge = "<<depthImage.rows<<endl;                       //获取深度图的行数height
    //cout<< "Cols of the depth iamge = "<<depthImage.cols<<endl;                           //获取深度图的列数width
    //cout<< "Type of depthImage's element = "<<depthImage.type()<<endl;             //深度图的类型
   isDepthRecv = true;

}


int main(int argc, char **argv)
{
    ros::init(argc, argv, "red_ball_detection_node");
    ros::NodeHandle nh;

    namedWindow(SRC_WINDOW_NAME, WINDOW_AUTOSIZE);
    // namedWindow(MID_WINDOW_NAME, WINDOW_AUTOSIZE);

    image_transport::ImageTransport it(nh);
    // image_transport::Subscriber depth_sub = it.subscribe("/uav0/camera/depth/image_raw", 1, depthCallback);
    // image_transport::Subscriber sub = it.subscribe("/uav0/camera/rgb/image_raw", 1, imageCallback);
    // ros::Subscriber camera_info_sub = nh.subscribe("/uav0/camera/rgb/camera_info", 1, cameraInfoCallback);

    image_transport::Subscriber depth_sub = it.subscribe("/camera/depth/image_rect_raw", 1, depthCallback);
    image_transport::Subscriber sub = it.subscribe("/camera/color/image_raw", 1, imageCallback);
    ros::Subscriber camera_info_sub = nh.subscribe("/camera/color/camera_info", 1, cameraInfoCallback);

    // ros::Subscriber rgb_sub = nh.subscribe("/camera/color/image_raw", 1, Cam_RGB_Callback);
    // ros::Subscriber depth_sub = nh.subscribe("/camera/depth/image_rect_raw", 1, Cam_Depth_Callback);
    // ros::Subscriber cam_info_sub = nh.subscribe("/camera/color/camera_info", 1, Cam_Info_Callback);
    // 订阅深度信息

    // cam_p_pub = nh.advertise<geometry_msgs::PointStamped>("/p_cam", 10);
    img_p_pub = nh.advertise<quadrotor_msgs::ImageTarget>("/image_target", 10);

    // vis_pub = nh.advertise<visualization_msgs::Marker>("/los", 10);
    // image_transport::Subscriber sub = it.subscribe("/usb_cam/image_raw", 1, imageCallback);
    // ros::Subscriber camera_info_sub = nh.subscribe("/usb_cam/camera_info", 1, cameraInfoCallback);
    ros::spin();

    destroyAllWindows();

    return 0;
}
