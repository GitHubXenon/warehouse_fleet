#include "fleet/runtime/dashboard_server.h"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <regex>
#include <sstream>
#include <string_view>
#include <utility>

namespace fleet {
namespace {

std::string json_escape(const std::string& input) {
    std::ostringstream output;
    for (const unsigned char ch : input) {
        switch (ch) {
            case '"': output << "\\\""; break;
            case '\\': output << "\\\\"; break;
            case '\b': output << "\\b"; break;
            case '\f': output << "\\f"; break;
            case '\n': output << "\\n"; break;
            case '\r': output << "\\r"; break;
            case '\t': output << "\\t"; break;
            default:
                if (ch < 0x20U) {
                    output << "\\u" << std::hex << std::setw(4) << std::setfill('0')
                           << static_cast<int>(ch) << std::dec;
                } else {
                    output << static_cast<char>(ch);
                }
        }
    }
    return output.str();
}

std::string task_phase_string(TaskPhase phase) {
    return phase == TaskPhase::ToPickup ? "TO_PICKUP" : "TO_DROPOFF";
}

bool send_all(int socket_fd, const std::string& data) {
    std::size_t sent = 0;
    while (sent < data.size()) {
        const ssize_t count = ::send(socket_fd, data.data() + sent, data.size() - sent, MSG_NOSIGNAL);
        if (count < 0) {
            if (errno == EINTR) continue;
            return false;
        }
        if (count == 0) return false;
        sent += static_cast<std::size_t>(count);
    }
    return true;
}

void send_response(int socket_fd,
                   int status,
                   const std::string& status_text,
                   const std::string& content_type,
                   const std::string& body) {
    std::ostringstream header;
    header << "HTTP/1.1 " << status << ' ' << status_text << "\r\n"
           << "Content-Type: " << content_type << "; charset=utf-8\r\n"
           << "Content-Length: " << body.size() << "\r\n"
           << "Cache-Control: no-store\r\n"
           << "Connection: close\r\n\r\n";
    send_all(socket_fd, header.str() + body);
}

std::string extract_json_string(const std::string& body, const std::string& key) {
    const std::regex pattern("\\\"" + key + "\\\"\\s*:\\s*\\\"([^\\\"]*)\\\"");
    std::smatch match;
    return std::regex_search(body, match, pattern) ? match[1].str() : std::string{};
}

double extract_json_number(const std::string& body, const std::string& key, double fallback) {
    const std::regex pattern("\\\"" + key + "\\\"\\s*:\\s*(-?[0-9]+(?:\\.[0-9]+)?)");
    std::smatch match;
    if (!std::regex_search(body, match, pattern)) return fallback;
    try {
        return std::stod(match[1].str());
    } catch (...) {
        return fallback;
    }
}

}  // namespace

DashboardServer::DashboardServer(FleetScheduler& scheduler, std::string html_file)
    : scheduler_(scheduler), html_file_(std::move(html_file)) {}

DashboardServer::~DashboardServer() {
    stop();
}

bool DashboardServer::start(unsigned short requested_port, std::string& error_message) {
    if (running_.load()) {
        error_message = "Dashboard server is already running";
        return false;
    }

    std::ifstream html_input(html_file_, std::ios::binary);
    if (!html_input) {
        error_message = "Unable to open dashboard page: " + html_file_;
        return false;
    }
    html_content_.assign(std::istreambuf_iterator<char>(html_input), std::istreambuf_iterator<char>());
    if (html_content_.empty()) {
        error_message = "Dashboard page is empty: " + html_file_;
        return false;
    }

    const int server_socket = ::socket(AF_INET, SOCK_STREAM, 0);
    if (server_socket < 0) {
        error_message = "Unable to create dashboard socket: " + std::string(std::strerror(errno));
        return false;
    }

    int reuse_address = 1;
    ::setsockopt(server_socket, SOL_SOCKET, SO_REUSEADDR, &reuse_address, sizeof(reuse_address));

    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    address.sin_port = htons(requested_port);

    if (::bind(server_socket, reinterpret_cast<sockaddr*>(&address), sizeof(address)) < 0) {
        error_message = "Unable to bind dashboard to 127.0.0.1:" + std::to_string(requested_port) +
                        ": " + std::strerror(errno);
        ::close(server_socket);
        return false;
    }
    if (::listen(server_socket, 16) < 0) {
        error_message = "Unable to listen on dashboard socket: " + std::string(std::strerror(errno));
        ::close(server_socket);
        return false;
    }

    socklen_t address_length = sizeof(address);
    if (::getsockname(server_socket, reinterpret_cast<sockaddr*>(&address), &address_length) == 0) {
        bound_port_ = ntohs(address.sin_port);
    } else {
        bound_port_ = requested_port;
    }

    stop_requested_.store(false);
    running_.store(true);
    listening_socket_.store(server_socket);
    server_thread_ = std::thread([this, server_socket] { serve_loop(server_socket); });
    return true;
}

void DashboardServer::stop() {
    stop_requested_.store(true);
    const int socket_fd = listening_socket_.exchange(-1);
    if (socket_fd >= 0) {
        ::shutdown(socket_fd, SHUT_RDWR);
        ::close(socket_fd);
    }
    if (server_thread_.joinable()) {
        server_thread_.join();
    }
    running_.store(false);
}

void DashboardServer::serve_loop(int listening_socket) {
    while (!stop_requested_.load()) {
        pollfd descriptor{};
        descriptor.fd = listening_socket;
        descriptor.events = POLLIN;
        const int poll_result = ::poll(&descriptor, 1, 200);
        if (poll_result < 0) {
            if (errno == EINTR) continue;
            break;
        }
        if (poll_result == 0) continue;
        if ((descriptor.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) break;
        if ((descriptor.revents & POLLIN) == 0) continue;

        sockaddr_in client_address{};
        socklen_t client_length = sizeof(client_address);
        const int client_socket = ::accept(listening_socket,
                                           reinterpret_cast<sockaddr*>(&client_address),
                                           &client_length);
        if (client_socket < 0) {
            if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) continue;
            if (stop_requested_.load()) break;
            continue;
        }

        timeval timeout{};
        timeout.tv_sec = 2;
        ::setsockopt(client_socket, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
        handle_client(client_socket);
        ::shutdown(client_socket, SHUT_RDWR);
        ::close(client_socket);
    }
    running_.store(false);
}

void DashboardServer::handle_client(int client_socket) {
    std::string request;
    request.reserve(4096);
    char buffer[4096];
    std::size_t header_end = std::string::npos;
    std::size_t content_length = 0;

    while (request.size() < 65536U) {
        const ssize_t count = ::recv(client_socket, buffer, sizeof(buffer), 0);
        if (count <= 0) return;
        request.append(buffer, static_cast<std::size_t>(count));
        header_end = request.find("\r\n\r\n");
        if (header_end != std::string::npos) break;
    }
    if (header_end == std::string::npos) {
        send_response(client_socket, 400, "Bad Request", "text/plain", "Malformed request headers");
        return;
    }

    const std::string headers = request.substr(0, header_end);
    const std::size_t first_line_end = headers.find("\r\n");
    const std::string first_line = headers.substr(0, first_line_end);
    std::istringstream request_line(first_line);
    std::string method;
    std::string target;
    request_line >> method >> target;

    std::smatch length_match;
    const std::regex length_pattern("Content-Length:\\s*([0-9]+)", std::regex::icase);
    if (std::regex_search(headers, length_match, length_pattern)) {
        try {
            content_length = static_cast<std::size_t>(std::stoull(length_match[1].str()));
        } catch (...) {
            content_length = 0;
        }
    }
    if (content_length > 16384U) {
        send_response(client_socket, 413, "Payload Too Large", "text/plain", "Request body too large");
        return;
    }

    const std::size_t body_start = header_end + 4U;
    while (request.size() - body_start < content_length) {
        const ssize_t count = ::recv(client_socket, buffer, sizeof(buffer), 0);
        if (count <= 0) return;
        request.append(buffer, static_cast<std::size_t>(count));
    }
    const std::string body = request.substr(body_start, content_length);

    const std::size_t query_pos = target.find('?');
    const std::string path = target.substr(0, query_pos);

    if (method == "GET" && (path == "/" || path == "/index.html")) {
        send_response(client_socket, 200, "OK", "text/html", html_content_);
        return;
    }
    if (method == "GET" && path == "/api/snapshot") {
        send_response(client_socket, 200, "OK", "application/json", make_snapshot_json());
        return;
    }
    if (method == "GET" && path == "/health") {
        send_response(client_socket, 200, "OK", "application/json", "{\"status\":\"ok\"}");
        return;
    }
    if (method == "POST" && path == "/api/control") {
        const std::string action = extract_json_string(body, "action");
        if (action == "pause") {
            scheduler_.pause();
        } else if (action == "resume") {
            scheduler_.resume();
        } else if (action == "step") {
            scheduler_.step_once();
        } else if (action == "speed") {
            scheduler_.set_speed_multiplier(extract_json_number(body, "value", 1.0));
        } else {
            send_response(client_socket, 400, "Bad Request", "application/json",
                          "{\"error\":\"Unknown control action\"}");
            return;
        }
        send_response(client_socket, 200, "OK", "application/json", "{\"accepted\":true}");
        return;
    }
    if (method == "POST" && path == "/api/exit") {
        send_response(client_socket, 200, "OK", "application/json", "{\"accepted\":true}");
        scheduler_.stop();
        stop_requested_.store(true);
        return;
    }

    send_response(client_socket, 404, "Not Found", "text/plain", "Not found");
}

std::string DashboardServer::make_snapshot_json() const {
    const FleetSnapshot snapshot = scheduler_.snapshot();
    std::ostringstream output;
    output << std::fixed << std::setprecision(2);
    output << '{'
           << "\"cycle\":" << snapshot.cycle << ','
           << "\"map\":{" << "\"width\":" << snapshot.map_width
           << ",\"height\":" << snapshot.map_height << ",\"rows\":[";
    for (std::size_t i = 0; i < snapshot.map_rows.size(); ++i) {
        if (i != 0) output << ',';
        output << '"' << json_escape(snapshot.map_rows[i]) << '"';
    }
    output << "]},";

    output << "\"planner\":{\"type\":\"" << json_escape(snapshot.planner_type)
           << "\",\"threads\":" << snapshot.planner_threads << "},"
           << "\"paused\":" << (snapshot.paused ? "true" : "false") << ','
           << "\"finished\":" << (snapshot.finished ? "true" : "false") << ','
           << "\"speed\":" << snapshot.speed_multiplier << ',';

    output << "\"metrics\":{" << "\"robot_count\":" << snapshot.robots.size()
           << ",\"active_robots\":";
    std::size_t active_robots = 0;
    for (const auto& robot : snapshot.robots) {
        if (robot.state.task_id || robot.state.returning_to_park) ++active_robots;
    }
    output << active_robots << ",\"completed_tasks\":" << snapshot.completed_tasks
           << ",\"unfinished_tasks\":" << snapshot.unfinished_tasks
           << ",\"pending_tasks\":" << snapshot.pending_tasks
           << ",\"travelled_cells\":" << snapshot.travelled_cells << "},";

    output << "\"robots\":[";
    for (std::size_t i = 0; i < snapshot.robots.size(); ++i) {
        if (i != 0) output << ',';
        const RobotTelemetry& telemetry = snapshot.robots[i];
        const RobotState& robot = telemetry.state;
        output << '{'
               << "\"id\":" << robot.id << ','
               << "\"x\":" << robot.position.x << ','
               << "\"y\":" << robot.position.y << ','
               << "\"target_x\":" << (robot.has_target ? robot.target.x : robot.position.x) << ','
               << "\"target_y\":" << (robot.has_target ? robot.target.y : robot.position.y) << ','
               << "\"has_target\":" << (robot.has_target ? "true" : "false") << ','
               << "\"parking_x\":" << robot.parking_position.x << ','
               << "\"parking_y\":" << robot.parking_position.y << ','
               << "\"battery\":" << robot.battery << ','
               << "\"status\":\"" << to_string(robot.status) << "\","
               << "\"task_id\":";
        if (robot.task_id) output << *robot.task_id;
        else output << "null";
        output << ",\"task_phase\":\"" << task_phase_string(robot.task_phase) << "\","
               << "\"carrying\":" << (robot.carrying ? "true" : "false") << ','
               << "\"returning_to_park\":" << (robot.returning_to_park ? "true" : "false") << ','
               << "\"wait_cycles\":" << robot.wait_cycles << ','
               << "\"completed_tasks\":" << robot.completed_tasks << ','
               << "\"travelled_cells\":" << robot.travelled_cells << ','
               << "\"path\":[";
        for (std::size_t p = 0; p < telemetry.planned_path.size(); ++p) {
            if (p != 0) output << ',';
            output << '[' << telemetry.planned_path[p].x << ',' << telemetry.planned_path[p].y << ']';
        }
        output << "]}";
    }
    output << "],\"tasks\":[";

    for (std::size_t i = 0; i < snapshot.tasks.size(); ++i) {
        if (i != 0) output << ',';
        const Task& task = snapshot.tasks[i];
        output << '{'
               << "\"id\":" << task.id << ','
               << "\"pickup\":[" << task.pickup.x << ',' << task.pickup.y << "],"
               << "\"dropoff\":[" << task.dropoff.x << ',' << task.dropoff.y << "],"
               << "\"priority\":" << task.priority << ','
               << "\"status\":\"" << to_string(task.status) << "\","
               << "\"assigned_robot\":";
        if (task.assigned_robot) output << *task.assigned_robot;
        else output << "null";
        output << '}';
    }
    output << "]}";
    return output.str();
}

}  // namespace fleet
