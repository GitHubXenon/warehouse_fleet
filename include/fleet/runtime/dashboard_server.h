#pragma once

#include "fleet/runtime/fleet_scheduler.h"

#include <atomic>
#include <string>
#include <thread>

namespace fleet {

class DashboardServer {
public:
    explicit DashboardServer(FleetScheduler& scheduler, std::string html_file);
    ~DashboardServer();

    DashboardServer(const DashboardServer&) = delete;
    DashboardServer& operator=(const DashboardServer&) = delete;

    bool start(unsigned short port, std::string& error_message);
    void stop();
    bool is_running() const noexcept { return running_.load(); }
    unsigned short port() const noexcept { return bound_port_; }

private:
    void serve_loop(int listening_socket);
    void handle_client(int client_socket);
    std::string make_snapshot_json() const;

    FleetScheduler& scheduler_;
    std::string html_file_;
    std::string html_content_;
    std::atomic<bool> stop_requested_{false};
    std::atomic<bool> running_{false};
    std::atomic<int> listening_socket_{-1};
    unsigned short bound_port_{0};
    std::thread server_thread_;
};

}  // namespace fleet
