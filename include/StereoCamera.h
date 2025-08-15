#pragma once

// StereoCamera.h

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <cstring>
#include <functional>
#include <iostream>
#include <mutex>
#include <opencv2/opencv.hpp>
#include <string>
#include <thread>
#include <vector>
#include <atomic>
#include <cerrno>
#include <cctype>

class StereoCamera {
public:
    StereoCamera();
    ~StereoCamera();

    // Starts capturing on camera_index and listens on portA and portB for two connections.
    // The function blocks until it finishes (you can run it in a std::thread).
    void capture_and_send(int camera_index, const std::string &host, uint16_t portA, uint16_t portB);

    // Control server: listens for Start/Stop/Pause/Exit commands
    void receive_message(const std::string &host, uint16_t port);

    // request stop for all loops (thread-safe)
    void request_stop();

protected:
    // -------------------- Utilities --------------------
    static std::mutex cout_mtx;
    void safe_log(const std::string &s);

    // sendAll: ensure all bytes are sent
    bool sendAll(int sockfd, const uint8_t* data, size_t len);

    // htonll (64-bit host -> network big-endian)
    static uint64_t htonll(uint64_t value);

    // pack double into big-endian 8 bytes (IEEE-754)
    static void pack_double_be(double d, uint8_t out[8]);

    // pack uint64_t big-endian
    static void pack_u64_be(uint64_t v, uint8_t out[8]);

    // current time seconds since epoch as double
    static double now_seconds_double();

    // thread-safe message setter/getter
    void set_message(const std::string &s);
    std::string get_message_snapshot();

    // -------------------- Networking helpers --------------------
    int create_listen_socket(const std::string &host, uint16_t port);
    int accept_connection(int server_sock);

    // -------------------- Frame sender --------------------
    void sendFrameSocket(const cv::Mat& frame, double timestamp, int camera_index, int conn_fd);

    // -------------------- Members --------------------
    std::atomic<bool> message_received_{false};
    std::atomic<bool> stop_all_{false};

    std::mutex message_mtx_;
    std::string message_; // protected by message_mtx_
};
