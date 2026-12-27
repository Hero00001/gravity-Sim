#include "core/logger.hpp"
#include "core/paths.hpp"
#include <chrono>
#include <ctime>
#include <iomanip>
#include <locale>
#include <sstream>

namespace gs::core {

Logger& Logger::instance() {
    static Logger logger;
    return logger;
}

namespace {
const char* levelName(LogLevel level) {
    switch (level) {
        case LogLevel::Info:  return "INFO";
        case LogLevel::Warn:  return "WARN";
        case LogLevel::Error: return "ERROR";
    }
    return "INFO";
}

std::string timestamp() {
    using namespace std::chrono;
    const auto now = system_clock::now();
    const std::time_t t = system_clock::to_time_t(now);
    std::tm local{};
#ifdef _WIN32
    localtime_s(&local, &t);
#else
    localtime_r(&t, &local);
#endif
    std::ostringstream os;
    os << std::put_time(&local, "%Y-%m-%d %H:%M:%S");
    return os.str();
}
} // namespace

bool Logger::open(const std::filesystem::path& preferred) {
    std::lock_guard<std::mutex> lock(mutex_);
    std::error_code ec;
    std::filesystem::path candidates[2] = {
        preferred,
        Paths::exeDir() / "sadim.log"
    };
    for (const auto& candidate : candidates) {
        if (candidate.empty()) continue;
        std::filesystem::create_directories(candidate.parent_path(), ec);
        ec.clear();
        auto stream = std::make_unique<std::ofstream>(candidate,
                                                     std::ios::app | std::ios::out | std::ios::binary);
        if (stream && stream->is_open()) {
            stream_ = std::move(stream);
            filePath_ = candidate;
            stream_->imbue(std::locale::classic());
            *stream_ << "[" << timestamp() << "] [INFO] logger.cpp:0: log opened at "
                     << filePath_.string() << "\n";
            stream_->flush();
            return true;
        }
        ec.clear();
    }
    return false;
}

void Logger::log(LogLevel level, std::string_view file, int line, std::string_view msg) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!stream_ || !stream_->is_open()) return;
    const std::string shortFile = std::filesystem::path(file).filename().string();
    *stream_ << "[" << timestamp() << "] [" << levelName(level) << "] "
             << shortFile << ":" << line << ": " << msg << "\n";
    // Error flushes immediately (as required); flushing every entry also covers a
    // windowed process killed without normal teardown.
    stream_->flush();
}

bool Logger::isOpen() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return stream_ && stream_->is_open();
}

std::filesystem::path Logger::filePath() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return filePath_;
}

void Logger::glfwErrorSink(int code, const char* description) {
    std::ostringstream os;
    os << "GLFW error " << code << ": " << (description ? description : "(null)");
    instance().log(LogLevel::Error, "glfw3", 0, os.str());
}

} // namespace gs::core
