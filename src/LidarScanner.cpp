// LiDAR.cpp
#include "LidarScanner.h"


using namespace rp::standalone::rplidar;



LidarScanner::LidarScanner(const std::string& port)
    : port_(port), baudrate_(460800), lidar_(nullptr) {}

LidarScanner::~LidarScanner() {
    if (lidar_) {
        lidar_->stopMotor();
        lidar_->stop();
        lidar_->disconnect();
        RPlidarDriver::DisposeDriver(lidar_);
        lidar_ = nullptr;
        safe_log("[*] LidarScanner driver disposed.");
    }
}


bool LidarScanner::initialize() {
    lidar_ = RPlidarDriver::CreateDriver();
    if (!lidar_) {
        // std::cerr << "Failed to create RPLidar driver instance." << std::endl;
        safe_log("[!] Failed to create RPLidar driver instance.");
        return false;
    }

    if (IS_FAIL(lidar_->connect(port_.c_str(), baudrate_))) {
        // std::cerr << "Failed to connect to RPLidar on " << port_ << std::endl;
        safe_log("[!] Failed to connect to RPLidar on " + port_);
        RPlidarDriver::DisposeDriver(lidar_);
        lidar_ = nullptr;
        return false;
    }
    // std::cout << "Attempting to start motor!" << std::endl;
    lidar_->startMotor();
    // std::cout << "Motor started successfully!" << std::endl;
    // std::cout << "Attempting to start scan!" << std::endl;
    lidar_->startScan(false, true);
    // std::cout << "Scan started successfully!" << std::endl;
    safe_log("[*] LidarScanner initialized on port " + port_);
    return true;
}

std::vector<uchar> LidarScanner::compressData(const std::vector<uchar>& input) {
    uLongf compressedSize = compressBound(input.size());
    std::vector<uchar> compressed(compressedSize);

    if (compress(compressed.data(), &compressedSize, input.data(), input.size()) != Z_OK) {
        throw std::runtime_error("Compression failed");
    }
    compressed.resize(compressedSize);
    return compressed;
}

bool LidarScanner::getScans(cv::Mat& mat) {
    if (!lidar_) return false;

    rplidar_response_measurement_node_hq_t nodes[8192];
    size_t count = sizeof(nodes) / sizeof(nodes[0]);

    if (IS_FAIL(lidar_->grabScanDataHq(nodes, count))) {
        // std::cerr << "Failed to grab scan data." << std::endl;
        safe_log("[!] Failed to grab scan data.");
        lidar_->stop();
        lidar_->stopMotor();
        return false;
    }
    mat.create(count, 2, CV_32F); // Create a Mat with 2 channels for (angle, distance)

    #pragma omp parallel for
    for (size_t i = 0; i < count; i++) {
        float angle = nodes[i].angle_z_q14 * 90.f / 16384.f;
        float distance = nodes[i].dist_mm_q2 / 4.0f;

        if (distance > 0) {
            float x = distance * cos(angle * M_PI / 180.0f);
            float y = distance * sin(angle * M_PI / 180.0f);
            // cloud_->points.push_back(pcl::PointXYZ(x, y, 0.0));
            mat.at<float>(i, 0) = x;
            mat.at<float>(i, 1) = y;
        }

    }
    
    if(mat.empty()) return false;
    return true;
}


// Frame sending
void LidarScanner::sendCloudSocket(const cv::Mat& mat, double timestamp, int conn_fd) {

    std::vector<uchar> rawData(reinterpret_cast<uchar*>(mat.data),
                           reinterpret_cast<uchar*>(mat.data) + mat.total() * mat.elemSize());
    std::vector<uchar> cloud = compressData(rawData);
    uint64_t image_size = cloud.size();
    uint8_t header[16];
    pack_u64_be(image_size, header);
    pack_double_be(timestamp, header + 8);

    if (!sendAll(conn_fd, header, sizeof(header))) {
        safe_log("[!] Socket error sending header for lidar");
        return;
    }
    if (!sendAll(conn_fd, cloud.data(), cloud.size())) {
        safe_log("[!] Socket error sending point cloud bytes for lidar");
        return;
    }
}


// capture_and_send: note how we spawn threads to call the member function correctly
void LidarScanner::capture_and_send_lidar(const std::string &host, uint16_t port) {
    try {
        int server = create_listen_socket(host, port);
        if (server < 0) {
            safe_log("[!] Failed to listen on " + host + ":" + std::to_string(port));
            return;
        }
        safe_log("[+] Listening on " + host + ":" + std::to_string(port));
        int conn = accept_connection(server);
        if (conn < 0) {
            safe_log("[!] Accept failed on port " + std::to_string(port));
            close(server);
            return;
        }
        safe_log("[+] Accepted connection on port " + std::to_string(port));

        if (!initialize()) {
            safe_log("[!] Error: Could not open lidar " );
            close(conn);  close(server);
            return;
        }
        safe_log("[*] Starting capture for lidar on " + port);
        cv::Mat cloud;
        while (!stop_all_.load()) {
            if (!message_received_.load()) {
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
                continue;
            }
            // check for control messages
            std::string msg = get_message_snapshot();
            if (msg == "Stop") {
                safe_log("[*] Stop requested for lidar on port " + std::to_string(port));
                break;
            }
            if (msg == "Pause") {
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
                continue;
            }

            bool ret = getScans(cloud);
            if (!ret || cloud.empty()) {
                safe_log("[!] Lidar read failed");
                break;
            }

            double timestamp = now_seconds_double();
            // int half_width = frame.cols / 2;
            // cv::Mat left = frame(cv::Rect(0, 0, half_width, frame.rows)).clone();
            // cv::Mat right = frame(cv::Rect(half_width, 0, half_width, frame.rows)).clone();

            // spawn threads calling member function correctly
            // std::thread t1(&StereoCamera::sendFrameSocket, this, left, timestamp, camera_index, connA);
            // std::thread t2(&StereoCamera::sendFrameSocket, this, right, timestamp, camera_index, connB);
            // t1.join();
            // t2.join();
            sendCloudSocket(cloud, timestamp, conn);
        }
        
        close(conn); close(conn);
        safe_log("[*] Lidar sender stopped on port " + std::to_string(port));
    } catch (const std::exception& ex) {
        safe_log(std::string("[!] Exception in capture_and_send_lidar: ") + ex.what());
    }
}
