
#include "StereoCamera.h"
#include "LidarScanner.h"

// -------------------- main --------------------
int main() {
    const std::string HOST = "0.0.0.0";
    const uint16_t PORT1_A = 6060; // camera 1 left-half
    const uint16_t PORT1_B = 6070; // camera 1 right-half
    const uint16_t PORT2_A = 6050; // camera 2 left-half
    // const uint16_t PORT2_B = 6100; // camera 2 right-half
    const uint16_t CTRL_PORT = 6080;

    int cam1 = 2;
    int cam2 = 0;

    StereoCamera stereoCam;
    LidarScanner lidarScanner("/dev/ttyUSB0");

    std::thread t_cam1(&StereoCamera::capture_and_send, &stereoCam, cam1, HOST, PORT1_A, PORT1_B);
    std::thread t_lidar(&LidarScanner::capture_and_send_lidar, &lidarScanner, HOST, PORT2_A); // Using same port for simplicity
    // std::thread t_cam2(stereoCam::capture_and_send, cam2, HOST, PORT2_A, PORT2_B);
    std::thread t_ctrl(&StereoCamera::receive_message, &stereoCam, HOST, CTRL_PORT);

    t_cam1.join();
    t_lidar.join();
    t_ctrl.join();

    std::cout << "[*] All threads finished. Exiting." << std::endl;
    return 0;
}
