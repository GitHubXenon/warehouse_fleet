#include "fleet/common/async_logger.h"

#include <chrono>
#include <ctime>
#include <mutex>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <sstream>

namespace fleet {
namespace {

std::string timestamp_now() {
    const auto now = std::chrono::system_clock::now();
    const auto time = std::chrono::system_clock::to_time_t(now);
    const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        now.time_since_epoch()).count() % 1000;
    std::tm tm{};
#if defined(_WIN32)
    localtime_s(&tm, &time);
#else
    localtime_r(&time, &tm);
#endif
    std::ostringstream out;
    out << std::put_time(&tm, "%Y-%m-%d %H:%M:%S") << '.'
        << std::setw(3) << std::setfill('0') << ms;
    return out.str();
}

}  // namespace

AsyncLogger::AsyncLogger(std::string file_path) : file_path_(std::move(file_path)) {
    const std::filesystem::path path(file_path_);
    if (path.has_parent_path()) {
        std::filesystem::create_directories(path.parent_path());
    }
    started_.store(true);
    consumer_ = std::thread([this] { consume(); });
}

AsyncLogger::~AsyncLogger() {
    flush();
    queue_.close();
    if (consumer_.joinable()) {
        consumer_.join();
    }
}

void AsyncLogger::info(std::string message) { enqueue("INFO", std::move(message)); }
void AsyncLogger::warn(std::string message) { enqueue("WARN", std::move(message)); }
void AsyncLogger::error(std::string message) { enqueue("ERROR", std::move(message)); }

void AsyncLogger::enqueue(const std::string& level, std::string message) {
    if (!started_.load()) {
        return;
    }
    queue_.push(Record{level, std::move(message), nullptr});
}

void AsyncLogger::flush() {
    if (!started_.load()) {
        return;
    }
    auto signal = std::make_shared<std::promise<void>>();
    auto completed = signal->get_future();
    queue_.push(Record{"", "", signal});
    completed.wait();
}

void AsyncLogger::consume() {
    std::ofstream file(file_path_, std::ios::out | std::ios::app);
    Record record;
    while (queue_.wait_pop(record)) {
        if (record.flush_signal) {
            if (file.is_open()) {
                file.flush();
            }
            record.flush_signal->set_value();
            continue;
        }
        const std::string line = timestamp_now() + " [" + record.level + "] " + record.message;
        {
            static std::mutex console_mutex;
            std::lock_guard<std::mutex> lock(console_mutex);
            std::cout << line << '\n';
        }
        if (file.is_open()) {
            file << line << '\n';
        }
    }
    if (file.is_open()) {
        file.flush();
    }
}

}  // namespace fleet
