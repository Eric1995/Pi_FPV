// daemon.cpp - 守护进程实现
// 启动/保活/退出 FPV 子进程; 心跳看门狗(Unix socket 收心跳, 超时强制重启); 快速重启限制。
#include "daemon.hpp"
#include <thread>
#include <mutex>
#include <atomic>
#include <condition_variable>
#include <chrono>
#include <cstring>
#include <cerrno>
#include <cstdlib>
#include <iostream>
#include <sys/types.h>
#include <sys/wait.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

namespace {

// 与 FPV 子进程之间的心跳 Unix socket
constexpr const char* kHeartbeatSock = "/tmp/fpv_daemon.sock";
class DaemonImpl : public Daemon {
public:
    ~DaemonImpl() override { stop(); }

    Result start(const std::string& fpv_bin, const std::string& config_path,
                 uint32_t heartbeat_ms, uint32_t max_restarts) override {
        if (running_.exchange(true)) return Result::ERR_BUSY;
        bin_ = fpv_bin;
        cfg_path_ = config_path;
        heartbeat_ms_ = heartbeat_ms ? heartbeat_ms : 1000;
        max_restarts_ = max_restarts ? max_restarts : 5;

        if (!startHeartbeatServer()) {
            running_.store(false);
            return Result::ERR_IO;
        }
        spawn();   // 首次启动 FPV 子进程
        monitor_thread_ = std::thread([this] { monitorLoop(); });
        hb_thread_ = std::thread([this] { heartbeatServerLoop(); });
        return Result::OK;
    }

    void stop() override {
        if (!running_.exchange(false)) return;
        monitor_cv_.notify_all();
        if (srv_fd_ >= 0) { ::close(srv_fd_); srv_fd_ = -1; }   // 唤醒 accept
        if (hb_thread_.joinable()) hb_thread_.join();
        if (monitor_thread_.joinable()) monitor_thread_.join();
        // 终止 FPV 子进程(先 SIGTERM 优雅, 宽限后 SIGKILL)
        if (child_pid_ > 0) {
            // 先只通知 FPV 主进程，让它有机会按模块顺序释放 libcamera。
            // 超时后再杀整个进程组，清理可能残留的 worker。
            kill(child_pid_, SIGTERM);
            bool gone = false;
            for (int i = 0; i < 40 && !gone; ++i) {
                int st = 0;
                if (waitpid(child_pid_, &st, WNOHANG) == child_pid_) gone = true;
                else std::this_thread::sleep_for(std::chrono::milliseconds(50));
            }
            if (!gone) {
                kill(-child_pid_, SIGKILL);
                waitpid(child_pid_, nullptr, 0);
            }
            // libcamera 的 IPA proxy 可能是同一进程组中的孤儿进程；
            // 即使 FPV 已正常退出，也清理该专用进程组，避免 worker 残留。
            if (kill(-child_pid_, 0) == 0) {
                kill(-child_pid_, SIGTERM);
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
                kill(-child_pid_, SIGKILL);
            }
            child_pid_ = -1;
        }
        unlink(kHeartbeatSock);
    }
    // 子进程心跳上报(心跳服务器线程收到心跳字节时调用)
    void reportHeartbeat() override {
        last_heartbeat_ = std::chrono::steady_clock::now();
    }

private:
    // 创建心跳 Unix socket 服务器
    bool startHeartbeatServer() {
        unlink(kHeartbeatSock);
        srv_fd_ = socket(AF_UNIX, SOCK_STREAM, 0);
        if (srv_fd_ < 0) return false;
        sockaddr_un addr{};
        addr.sun_family = AF_UNIX;
        std::strncpy(addr.sun_path, kHeartbeatSock, sizeof(addr.sun_path) - 1);
        if (bind(srv_fd_, (sockaddr*)&addr, sizeof(addr)) < 0) return false;
        if (listen(srv_fd_, 4) < 0) return false;
        return true;
    }

    // fork + exec 启动 FPV 子进程(子进程独立进程组)
    void spawn() {
        const pid_t pid = fork();
        if (pid == 0) {
            setpgid(0, 0);
            execl(bin_.c_str(), bin_.c_str(),
                  "--config", cfg_path_.c_str(),
                  "--daemon-sock", kHeartbeatSock, (char*)nullptr);
            _exit(127);   // exec 失败
        }
        child_pid_ = pid;
        last_heartbeat_ = std::chrono::steady_clock::now();
        ++spawn_count_;
        std::cout << "[daemon] fpv spawned pid=" << pid << " (count " << spawn_count_ << ")" << std::endl;
    }
    // 监控循环: 崩溃检测 / 心跳超时(卡死)检测 / 自动拉起 / 快速重启限制
    void monitorLoop() {
        const auto interval = std::chrono::milliseconds(std::max<uint32_t>(heartbeat_ms_ / 2, 100));
        while (running_.load()) {
            std::unique_lock<std::mutex> lk(mtx_);
            monitor_cv_.wait_for(lk, interval, [this] { return !running_.load(); });
            if (!running_.load()) break;

            if (child_pid_ > 0) {
                int status = 0;
                const pid_t r = waitpid(child_pid_, &status, WNOHANG);
                if (r == child_pid_) {
                    // 子进程退出(崩溃/被终止)
                    std::cout << "[daemon] fpv exited (status=" << status << ")" << std::endl;
                    child_pid_ = -1;
                } else if (r == 0) {
                    // 心跳超时判定: 连续 3 个心跳周期无上报 -> 卡死
                    const auto now = std::chrono::steady_clock::now();
                    if (now - last_heartbeat_ > std::chrono::milliseconds(heartbeat_ms_ * 3)) {
                        std::cout << "[daemon] heartbeat timeout, killing fpv" << std::endl;
                        kill(-child_pid_, SIGKILL);
                        waitpid(child_pid_, &status, 0);
                        child_pid_ = -1;
                    }
                }
            }
            // 需要重启
            if (child_pid_ < 0 && running_.load()) {
                if (spawn_count_ > max_restarts_) {
                    std::cout << "[daemon] too many restarts, giving up" << std::endl;
                    break;
                }
                spawn();
            }
        }
    }
    // 心跳服务器线程: accept 子进程连接, 收到字节即刷新心跳
    void heartbeatServerLoop() {
        while (running_.load()) {
            const int c = accept(srv_fd_, nullptr, nullptr);
            if (c < 0) break;   // srv_fd_ 已关闭(stop)或出错
            hb_client_ = c;
            char buf[16];
            while (running_.load()) {
                const ssize_t n = ::read(c, buf, sizeof(buf));
                if (n > 0) reportHeartbeat();
                else break;   // 连接关闭或出错
            }
            ::close(c);
            hb_client_ = -1;
        }
    }
private:
    std::string bin_;
    std::string cfg_path_;
    uint32_t heartbeat_ms_ = 1000;
    uint32_t max_restarts_ = 5;

    std::atomic<bool> running_{false};
    std::mutex mtx_;
    std::condition_variable monitor_cv_;
    std::thread monitor_thread_;
    std::thread hb_thread_;

    pid_t child_pid_ = -1;                 // 当前 FPV 子进程
    uint32_t spawn_count_ = 0;             // 累计启动次数(快速重启限制用)
    std::chrono::steady_clock::time_point last_heartbeat_{};   // 最近一次心跳

    int srv_fd_ = -1;                      // 心跳 socket 服务器
    int hb_client_ = -1;                   // 当前心跳连接
};

} // namespace

std::unique_ptr<Daemon> createDaemon() { return std::make_unique<DaemonImpl>(); }
// ==================== 守护进程入口 ====================
// 用法: daemon --fpv <bin> --config <path> [--heartbeat 1000] [--max-restarts 5]
int main(int argc, char* argv[]) {
    std::string fpv_bin, config_path;
    uint32_t heartbeat_ms = 1000, max_restarts = 5;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--fpv" && i + 1 < argc) fpv_bin = argv[++i];
        else if (a == "--config" && i + 1 < argc) config_path = argv[++i];
        else if (a == "--heartbeat" && i + 1 < argc) heartbeat_ms = (uint32_t)std::atoi(argv[++i]);
        else if (a == "--max-restarts" && i + 1 < argc) max_restarts = (uint32_t)std::atoi(argv[++i]);
    }
    if (fpv_bin.empty()) {
        std::cerr << "usage: daemon --fpv <bin> --config <path>" << std::endl;
        return 1;
    }
    auto d = createDaemon();
    if (d->start(fpv_bin, config_path, heartbeat_ms, max_restarts) != Result::OK) {
        std::cerr << "[daemon] start failed" << std::endl;
        return 1;
    }
    // 阻塞等待 SIGINT / SIGTERM
    sigset_t set;
    sigemptyset(&set);
    sigaddset(&set, SIGINT);
    sigaddset(&set, SIGTERM);
    sigprocmask(SIG_BLOCK, &set, nullptr);
    int sig = 0;
    sigwait(&set, &sig);
    d->stop();
    std::cout << "[daemon] stopped" << std::endl;
    return 0;
}
