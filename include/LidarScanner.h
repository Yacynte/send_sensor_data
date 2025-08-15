// LiDAR.h
#pragma once
// #include <pcl/point_cloud.h>
// #include <pcl/point_types.h>

#include <iostream>
#include <vector>
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <pcl/conversions.h>
#include <pcl/PCLPointCloud2.h>
#include "rplidar.h"
#include "StereoCamera.h"
#include <zlib.h>


using namespace rp::standalone::rplidar;


class LidarScanner : public StereoCamera {
    public:
        LidarScanner(const std::string& port);
        ~LidarScanner();

        void capture_and_send_lidar(const std::string &host, uint16_t port);
    
    private:
        std::string port_;
        int baudrate_;
        rp::standalone::rplidar::RPlidarDriver *lidar_;
        bool initialize();
        bool getScans(cv::Mat& cloud);
        void sendCloudSocket(const cv::Mat& frame, double timestamp, int conn_fd);
        std::vector<uchar> compressData(const std::vector<uchar>& input);
};