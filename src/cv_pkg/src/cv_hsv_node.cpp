#include <ros/ros.h>
#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/image_encodings.h>
#include <sensor_msgs/CameraInfo.h>
#include <opencv2/imgproc/imgproc.hpp>
#include <opencv2/opencv.hpp>

#include <opencv2/highgui/highgui.hpp>
#include "std_msgs/String.h"
#include "std_msgs/Int8.h"
#include "std_msgs/Int16.h"
#include "std_msgs/Int32.h"
#include <sstream>

#include "KalmanFilterS.h"
#include <geometry_msgs/Pose.h>
using namespace cv;
using namespace std;

// 红色小球：H:0~35 S:224~255 V:54~65
static int iLowH = 0;
static int iHighH = 179;

static int iLowS = 43;
static int iHighS = 255;

static int iLowV = 0;
static int iHighV = 255;
int centerxx;
int centeryy;

float cam_x, cam_y, cam_depth;
float fx;
float fy;
float cx;
float cy;
bool detect_flag = false;

Mat DepthImg;
sensor_msgs::CameraInfo CamInfo;

void Cam_RGB_Callback(const sensor_msgs::Image msg)
{
    cv_bridge::CvImagePtr cv_ptr;
    try
    {
        cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
    }
    catch (const std::exception &e)
    {
        ROS_ERROR("cv_bridge exception: %s", e.what());
        return;
    }
    Mat imgOriginal = cv_ptr->image;
    // RGB转化为HSV
    Mat imgHSV;
    cvtColor(imgOriginal, imgHSV, COLOR_BGR2HSV);
    // HSV均值化
    vector<Mat> hsvSplit;
    split(imgHSV, hsvSplit);
    equalizeHist(hsvSplit[2], hsvSplit[2]);
    merge(hsvSplit, imgHSV);
    // 使用阈值进行二值化
    Mat imgThresholded;
    inRange(imgHSV, Scalar(iLowH, iLowS, iLowV), Scalar(iHighH, iHighS, iHighV), imgThresholded);
    // 开操作
    Mat element = getStructuringElement(MORPH_RECT, Size(5, 5));
    morphologyEx(imgThresholded, imgThresholded, MORPH_OPEN, element);

    // 闭操作
    morphologyEx(imgThresholded, imgThresholded, MORPH_CLOSE, element);

    // 处理二值化的数据
    int nTargetX = 0;
    int nTargetY = 0;
    int nPixCount = 0;
    int nImgWidth = imgThresholded.cols;
    int nImgHeight = imgThresholded.rows;
    int nImgChannels = imgThresholded.channels();
    for (int y = 0; y < nImgHeight; y++)
    {
        for (int x = 0; x < nImgWidth; x++)
        {
            if (imgThresholded.data[y * nImgWidth + x] == 255)
            {
                nTargetX += x;
                nTargetY += y;
                nPixCount++;
            }
        }
    }
    if (nPixCount > 0)
    {
        nTargetX /= nPixCount;
        nTargetY /= nPixCount;
        centerxx = nTargetX;
        centeryy = nTargetY;
        printf("颜色质心坐标（%d,%d) 点数 = %d\n", centerxx, centeryy, nPixCount);
        if (DepthImg.data)
        {
            fx = CamInfo.K[0];
            fy = CamInfo.K[4];
            cx = CamInfo.K[2];
            cy = CamInfo.K[5];

            cam_depth = DepthImg.at<float>(centeryy, centerxx);
            cam_x = (centerxx - cx) * cam_depth / fx;
            cam_y = (centeryy - cy) * cam_depth / fy;
            printf("%f,%f,%f\r\n", cam_x, cam_y, cam_depth);
        }

        // 画坐标
        Point line_begin = Point(nTargetX - 10, nTargetY);
        Point line_end = Point(nTargetX + 10, nTargetY);
        line(imgOriginal, line_begin, line_end, Scalar(255, 0, 0));
        line(imgThresholded, line_begin, line_end, Scalar(0, 255, 255));
        line_begin.x = nTargetX;
        line_begin.y = nTargetY - 10;
        line_end.x = nTargetX;
        line_end.y = nTargetY + 10;
        line(imgOriginal, line_begin, line_end, Scalar(255, 0, 0));
        line(imgThresholded, line_begin, line_end, Scalar(0, 255, 255));
        detect_flag = true;
    }
    else
    {
        printf("目标消失。。。。。。。。\n");
        detect_flag = false;
    }

    imshow("RGB", imgOriginal);
    // imshow("HSV", imgHSV);
    imshow("Result", imgThresholded);
    cv::waitKey(5);
}

void Cam_Depth_Callback(const sensor_msgs::Image msg)
{
    cv_bridge::CvImagePtr cv_ptr;
    try
    {
        cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::TYPE_32FC1);
    }
    catch (const std::exception &e)
    {
        ROS_ERROR("cv_bridge exception: %s", e.what());
        return;
    }

    DepthImg = cv_ptr->image;
}

void Cam_Info_Callback(const sensor_msgs::CameraInfoConstPtr &msg)
{
    CamInfo = *msg;
}

int main(int argc, char **argv)
{
    /**************************************kalman*********************************************/
    const int stateNum = 6;                     // 状态值4×1向量(x,y,△x,△y)
    const int measureNum = 3;                   // 测量值2×1向量(x,y)
    KalmanFilterS KFX(stateNum, measureNum, 0); // 控制矩阵参数默认为0  控制矩阵B
    cv::Mat_<float> transitionmatrix = (cv::Mat_<float>(6, 6) << 1, 0, 0, 1, 0, 0,
                                        0, 1, 0, 0, 1, 0,
                                        0, 0, 1, 0, 0, 1,
                                        0, 0, 0, 1, 0, 0,
                                        0, 0, 0, 0, 1, 0,
                                        0, 0, 0, 0, 0, 1);

    KFX.transitionMatrix = transitionmatrix;                     // 转移矩阵 A
    setIdentity(KFX.measurementMatrix);                          // 测量矩阵H
    setIdentity(KFX.processNoiseCov, cv::Scalar::all(1e-5));     // 系统噪声方差矩阵Q
    setIdentity(KFX.measurementNoiseCov, cv::Scalar::all(1e-2)); // 测量噪声方差矩阵R 越小越相信测量值,调节越快
    setIdentity(KFX.errorCovPost, cv::Scalar::all(1));           // 后验错误估计协方差矩阵P
                                                                 // 初始状态值x(0)
    // setIdentity(KFX.statePost, cv::Scalar::all(1));
    // 初始测量值x'(0)，因为后面要更新这个值，所以必须先定义
    cv::Mat measurement = cv::Mat::ones(measureNum, 1, CV_32F);

    /***********************kalman*********************************************************************/

    ros::init(argc, argv, "cv_hsv_node");
    ros::NodeHandle nh;
    // ros::Subscriber rgb_sub=nh.subscribe("/kinect2/qhd/image_color_rect",1,Cam_RGB_Callback);
    ros::Subscriber rgb_sub = nh.subscribe("/uav0/camera/rgb/image_raw", 1, Cam_RGB_Callback);
    ros::Subscriber depth_sub = nh.subscribe("/uav0/camera/depth/image_raw", 1, Cam_Depth_Callback);
    ros::Subscriber cam_info_sub = nh.subscribe("/uav0/camera/rgb/camera_info", 1, Cam_Info_Callback);

    // ros::Subscriber rgb_sub = nh.subscribe("/camera/color/image_raw", 1, Cam_RGB_Callback);
    // ros::Subscriber depth_sub = nh.subscribe("/camera/depth/image_rect_raw", 1, Cam_Depth_Callback);
    // ros::Subscriber cam_info_sub = nh.subscribe("/camera/color/camera_info", 1, Cam_Info_Callback);
    // ros::Publisher pub1= nh.advertise<std_msgs::Int16>("Image_center_x",10);
    ros::Publisher pub1 = nh.advertise<geometry_msgs::Pose>("Image_center_measure", 10);
    // ros::Publisher pub2= nh.advertise<geometry_msgs::Point>("//uav0/uav_control/track_target",10);
    ros::Publisher pub2= nh.advertise<geometry_msgs::Pose>("/cv_hsv/Pixel",10);
    ros::Publisher pub3 = nh.advertise<geometry_msgs::Pose>("/cv_hsv/Image_center_kalman", 10);

    // 5，编写发布逻辑
    std_msgs::Int16 xxx;
    std_msgs::Int16 yyy;

    namedWindow("Threshold", WINDOW_AUTOSIZE);
    createTrackbar("LowH", "Threshold", &iLowH, 179);
    createTrackbar("HighH", "Threshold", &iHighH, 179);

    createTrackbar("LowS", "Threshold", &iLowS, 255);
    createTrackbar("HighS", "Threshold", &iHighS, 255);

    createTrackbar("LowV", "Threshold", &iLowV, 255);
    createTrackbar("HighV ", "Threshold", &iHighV, 255);
    namedWindow("RGB", WINDOW_NORMAL);
    resizeWindow("RGB", 640, 480); // 将"HSV"窗口调整为 640x480 像素

    // namedWindow("HSV", WINDOW_NORMAL);
    // resizeWindow("HSV", 640, 480); // 将"HSV"窗口调整为 640x480 像素

    namedWindow("Result", WINDOW_NORMAL);
    resizeWindow("Result", 640, 480); // 将"Result"窗口调整为 640x480 像素42a66cfb0eb845a3ab5036ca9cb0606e



    ros::Rate loop_rate(50);
    while (ros::ok())
    {
        /**************************************kalman*********************************************/

        cv::Mat prediction = KFX.predict();                                                                              // 输出是下一时刻的状态值KFX.statePost(k+1)
        cv::Point3f predict_pt = cv::Point3f(prediction.at<float>(0), prediction.at<float>(1), prediction.at<float>(2)); // 预测值(x',y')geometry_msgs

        geometry_msgs::Pose pose_kalman;
        geometry_msgs::Pose pose_measure;
        measurement.at<float>(0, 0) = cam_x;
        measurement.at<float>(1, 0) = cam_y;
        measurement.at<float>(2, 0) = cam_depth;
        KFX.correct(measurement); // 经过KFX.correct()之后，最终的结果应该是KFX.statePost

        /**************************************kalman*********************************************/
        pose_kalman.position.x = KFX.statePost.at<float>(0);
        pose_kalman.position.y = KFX.statePost.at<float>(1);
        pose_kalman.position.z = KFX.statePost.at<float>(2);
        pose_kalman.orientation.x = (centerxx - cx);
        pose_kalman.orientation.y = (centeryy - cy);
        pose_measure.position.x = cam_x;
        pose_measure.position.y = cam_y;
        pose_measure.position.z = cam_depth;
        pose_measure.orientation.x = (centerxx - cx);
        pose_measure.orientation.y = (centeryy - cy);

        // geometry_msgs::Point Pixel_orin;
        // Pixel_orin.x = centerxx ;
        // Pixel_orin.y = (centeryy);
        // Pixel_orin.z = fx;
        geometry_msgs::Pose Pixel_orin;
        Pixel_orin.position.x = centerxx - cx;
        Pixel_orin.position.y = (centeryy - cy);
        Pixel_orin.position.z = fx;
        // xxx.data = cam_x;
        // yyy.data = cam_y;
        // yyy.data = cam_y;
        if (detect_flag)
        {
            pub1.publish(pose_measure);
            pub2.publish(Pixel_orin);
            pub3.publish(pose_kalman);
        }

        ros::spinOnce();
        loop_rate.sleep();
    }
}
