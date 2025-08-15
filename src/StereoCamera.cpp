// StereoCamera.cpp
#include "StereoCamera.h"

std::mutex StereoCamera::cout_mtx;

StereoCamera::StereoCamera() {}
StereoCamera::~StereoCamera() { request_stop(); }

void StereoCamera::request_stop() {
    stop_all_.store(true);
}

// Logging
void StereoCamera::safe_log(const std::string &s) {
    std::lock_guard<std::mutex> lk(cout_mtx);
    std::cout << s << std::endl;
}

// sendAll
bool StereoCamera::sendAll(int sockfd, const uint8_t* data, size_t len) {
    size_t sent = 0;
    while (sent < len) {
        ssize_t r = ::send(sockfd, data + sent, len - sent, 0);
        if (r <= 0) {
            if (errno == EINTR) continue;
            return false;
        }
        sent += static_cast<size_t>(r);
    }
    return true;
}

// htonll
uint64_t StereoCamera::htonll(uint64_t value) {
    static const int num = 42;
    if (*(const char*)(&num) == 42) { // little endian
        uint32_t hi = htonl(static_cast<uint32_t>(value >> 32));
        uint32_t lo = htonl(static_cast<uint32_t>(value & 0xffffffffULL));
        return (static_cast<uint64_t>(lo) << 32) | hi;
    } else {
        return value;
    }
}

void StereoCamera::pack_double_be(double d, uint8_t out[8]) {
    uint64_t bits;
    static_assert(sizeof(bits) == sizeof(d));
    std::memcpy(&bits, &d, sizeof(d));
    bits = htonll(bits);
    std::memcpy(out, &bits, 8);
}

void StereoCamera::pack_u64_be(uint64_t v, uint8_t out[8]) {
    uint64_t be = htonll(v);
    std::memcpy(out, &be, 8);
}

double StereoCamera::now_seconds_double() {
    using namespace std::chrono;
    double t = duration_cast<duration<double>>(system_clock::now().time_since_epoch()).count();
    return t;
}

// message helpers (mutex-protected)
void StereoCamera::set_message(const std::string &s) {
    std::lock_guard<std::mutex> lk(message_mtx_);
    message_ = s;
}

std::string StereoCamera::get_message_snapshot() {
    std::lock_guard<std::mutex> lk(message_mtx_);
    return message_;
}

// Networking helpers
int StereoCamera::create_listen_socket(const std::string &host, uint16_t port) {
    int sock = socket(AF_INET, SOCK_STREAM, 0);
    if (sock < 0) return -1;

    int yes = 1;
    setsockopt(sock, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));

    sockaddr_in addr;
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);
    if (host == "0.0.0.0") addr.sin_addr.s_addr = INADDR_ANY;
    else inet_pton(AF_INET, host.c_str(), &addr.sin_addr);

    if (bind(sock, (sockaddr*)&addr, sizeof(addr)) < 0) {
        close(sock);
        return -1;
    }
    if (listen(sock, 1) < 0) {
        close(sock);
        return -1;
    }
    return sock;
}

int StereoCamera::accept_connection(int server_sock) {
    sockaddr_in client_addr;
    socklen_t client_len = sizeof(client_addr);
    int client = accept(server_sock, (sockaddr*)&client_addr, &client_len);
    return client;
}

// Frame sending
void StereoCamera::sendFrameSocket(const cv::Mat& frame, double timestamp, int camera_index, int conn_fd) {
    cv::Mat resized;
    cv::resize(frame, resized, cv::Size(640, 480));

    std::vector<uchar> encoded;
    std::vector<int> params = { cv::IMWRITE_PNG_COMPRESSION, 3 };
    bool ok = cv::imencode(".png", resized, encoded, params);
    if (!ok) {
        safe_log("[!] Error encoding frame for camera " + std::to_string(camera_index));
        return;
    }

    uint64_t image_size = encoded.size();
    uint8_t header[16];
    pack_u64_be(image_size, header);
    pack_double_be(timestamp, header + 8);

    if (!sendAll(conn_fd, header, 16)) {
        safe_log("[!] Socket error sending header for camera " + std::to_string(camera_index));
        return;
    }
    if (!sendAll(conn_fd, encoded.data(), encoded.size())) {
        safe_log("[!] Socket error sending image bytes for camera " + std::to_string(camera_index));
        return;
    }
}

// capture_and_send: note how we spawn threads to call the member function correctly
void StereoCamera::capture_and_send(int camera_index, const std::string &host, uint16_t portA, uint16_t portB) {
    try {
        int serverA = create_listen_socket(host, portA);
        if (serverA < 0) {
            safe_log("[!] Failed to listen on " + host + ":" + std::to_string(portA));
            return;
        }
        safe_log("[+] Listening on " + host + ":" + std::to_string(portA));
        int connA = accept_connection(serverA);
        if (connA < 0) {
            safe_log("[!] Accept failed on port " + std::to_string(portA));
            close(serverA);
            return;
        }
        safe_log("[+] Accepted connection on port " + std::to_string(portA));

        int serverB = create_listen_socket(host, portB);
        if (serverB < 0) {
            safe_log("[!] Failed to listen on " + host + ":" + std::to_string(portB));
            close(connA);
            close(serverA);
            return;
        }
        safe_log("[+] Listening on " + host + ":" + std::to_string(portB));
        int connB = accept_connection(serverB);
        if (connB < 0) {
            safe_log("[!] Accept failed on port " + std::to_string(portB));
            close(connA);
            close(serverA);
            close(serverB);
            return;
        }
        safe_log("[+] Accepted connection on port " + std::to_string(portB));

        cv::VideoCapture cap(camera_index, cv::CAP_V4L2);
        if (!cap.isOpened()) {
            safe_log("[!] Error: Could not open camera " + std::to_string(camera_index));
            close(connA); close(connB); close(serverA); close(serverB);
            return;
        }
        cap.set(cv::CAP_PROP_FRAME_WIDTH, 3840);
        cap.set(cv::CAP_PROP_FRAME_HEIGHT, 1080);
        cap.set(cv::CAP_PROP_FPS, 30);

        safe_log("[*] Starting capture for camera " + std::to_string(camera_index));
        cv::Mat frame;
        while (!stop_all_.load()) {
            if (!message_received_.load()) {
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
                continue;
            }

            std::string msg = get_message_snapshot();
            if (msg == "Stop") {
                safe_log("[*] Stop requested for camera " + std::to_string(camera_index));
                break;
            }
            if (msg == "Pause") {
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
                continue;
            }

            bool ret = cap.read(frame);
            if (!ret || frame.empty()) {
                safe_log("[!] Camera read failed for camera " + std::to_string(camera_index));
                break;
            }

            double timestamp = now_seconds_double();
            int half_width = frame.cols / 2;
            cv::Mat left = frame(cv::Rect(0, 0, half_width, frame.rows)).clone();
            cv::Mat right = frame(cv::Rect(half_width, 0, half_width, frame.rows)).clone();

            // spawn threads calling member function correctly
            std::thread t1(&StereoCamera::sendFrameSocket, this, left, timestamp, camera_index, connA);
            std::thread t2(&StereoCamera::sendFrameSocket, this, right, timestamp, camera_index, connB);
            t1.join();
            t2.join();
        }

        cap.release();
        close(connA); close(connB);
        close(serverA); close(serverB);
        safe_log("[*] Camera sender stopped for camera " + std::to_string(camera_index));
    } catch (const std::exception& ex) {
        safe_log(std::string("[!] Exception in capture_and_send: ") + ex.what());
    }
}

// control server
void StereoCamera::receive_message(const std::string &host, uint16_t port) {
    int server = create_listen_socket(host, port);
    if (server < 0) {
        safe_log("[!] Failed to listen for control on " + host + ":" + std::to_string(port));
        return;
    }
    safe_log("[*] Control server listening on " + host + ":" + std::to_string(port));

    int conn = accept_connection(server);
    if (conn < 0) {
        safe_log("[!] Control accept failed");
        close(server);
        return;
    }
    safe_log("[+] Control connected");

    constexpr size_t BUF_SZ = 1024;
    char buf[BUF_SZ];
    while (!stop_all_.load()) {
        ssize_t r = recv(conn, buf, BUF_SZ - 1, 0);
        if (r <= 0) {
            safe_log("[*] Control connection closed or error");
            break;
        }
        buf[r] = '\0';
        std::string cmd(buf);
        while (!cmd.empty() && std::isspace(static_cast<unsigned char>(cmd.back()))) cmd.pop_back();
        safe_log(std::string("[<] Received control: ") + cmd);

        if (cmd == "Start" || cmd == "Play" || cmd == "Strat") {
            set_message("Start");
            message_received_.store(true);
        } else if (cmd == "Stop") {
            set_message("Stop");
            message_received_.store(false);
        } else if (cmd == "Pause") {
            set_message("Pause");
            message_received_.store(false);
        } else if (cmd == "Exit") {
            set_message("Exit");
            message_received_.store(false);
            stop_all_.store(true);
            break;
        } else {
            safe_log(std::string("[!] Unknown command: ") + cmd);
        }
    }

    close(conn);
    close(server);
    safe_log("[*] Control server closed");
}
