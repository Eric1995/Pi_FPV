// fpv_main.cpp - FPV 进程入口(独立可执行, 与 fpv_app.cpp 分离)
#include "fpv_app.hpp"
#include <thread>
#include <atomic>
#include <cstring>
#include <iostream>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>
#include <signal.h>

namespace {
volatile sig_atomic_t g_stop_requested = 0;

void handleSignal(int) {
    g_stop_requested = 1;
}
}

int main(int argc, char* argv[]) {
    struct sigaction sa{};
    sa.sa_handler = handleSignal;
    sigemptyset(&sa.sa_mask);
    sigaction(SIGINT, &sa, nullptr);
    sigaction(SIGTERM, &sa, nullptr);

    std::string config_path = "/etc/pifpv.conf";
    std::string daemon_sock;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--config" && i + 1 < argc) config_path = argv[++i];
        else if (a == "--daemon-sock" && i + 1 < argc) daemon_sock = argv[++i];
    }
    auto app = createFpvApp();
    if (app->init(config_path) != Result::OK) {
        std::cerr << "[fpv] init failed: " << config_path << std::endl;
        return 1;
    }
    // 心跳线程: 向 daemon 周期上报存活(不影响主管线)
    std::atomic<bool> hb_stop{false};
    std::thread hb([&] {
        while (!hb_stop.load()) {
            if (!daemon_sock.empty()) {
                const int fd = socket(AF_UNIX, SOCK_STREAM, 0);
                if (fd >= 0) {
                    sockaddr_un addr{};
                    addr.sun_family = AF_UNIX;
                    std::strncpy(addr.sun_path, daemon_sock.c_str(), sizeof(addr.sun_path) - 1);
                    if (connect(fd, (sockaddr*)&addr, sizeof(addr)) == 0) {
                        const char c = 'H';
                        ::send(fd, &c, 1, 0);
                    }
                    ::close(fd);
                }
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(500));
        }
    });
    std::atomic<bool> run_done{false};
    Result r = Result::OK;
    std::thread run_thread([&] {
        r = app->run();
        run_done.store(true);
    });
    while (!run_done.load()) {
        if (g_stop_requested) app->stop();
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    run_thread.join();
    hb_stop = true;
    hb.join();
    return r == Result::OK ? 0 : 1;
}
