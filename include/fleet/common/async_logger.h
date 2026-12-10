#pragma once

#include "fleet/common/concurrent_queue.h"

#include <atomic>
#include <fstream>
#include <future>
#include <memory>
#include <string>
#include <thread>

namespace fleet {

class AsyncLogger {
public:
    explicit AsyncLogger(std::string file_path);
    ~AsyncLogger();

    AsyncLogger(const AsyncLogger&) = delete;
    AsyncLogger& operator=(const AsyncLogger&) = delete;

    void info(std::string message);
    void warn(std::string message);
    void error(std::string message);
    void flush();

private:
    struct Record {
        std::string level;
        std::string message;
        std::shared_ptr<std::promise<void>> flush_signal;
    };

    void enqueue(const std::string& level, std::string message);
    void consume();

    std::string file_path_;
    ConcurrentQueue<Record> queue_;
    std::thread consumer_;
    std::atomic<bool> started_{false};
};

}  // namespace fleet
