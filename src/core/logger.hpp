#pragma once

#include <filesystem>
#include <fstream>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <string_view>

namespace gs::core {

enum class LogLevel { Info, Warn, Error };

// Append-only UTF-8 log with timestamps, level tags and source locations.
// Thread-safe; Error entries are flushed immediately so a windowed failure still
// leaves a diagnosis on disk.
class Logger {
public:
    static Logger& instance();

    // Opens `preferred` in append mode, falling back to <exeDir>/sadim.log.
    // Returns true if any log file could be opened.
    bool open(const std::filesystem::path& preferred);

    void log(LogLevel level, std::string_view file, int line, std::string_view msg);
    bool isOpen() const;
    std::filesystem::path filePath() const;

    // GLFW error callback sink; safe to call before/after glfwInit.
    static void glfwErrorSink(int code, const char* description);

private:
    Logger() = default;
    Logger(const Logger&) = delete;
    Logger& operator=(const Logger&) = delete;

    mutable std::mutex mutex_;
    std::unique_ptr<std::ofstream> stream_;
    std::filesystem::path filePath_;
};

// Convenience macros capture the call site automatically and accept stream chains.
#define GS_LOG(level, msg) do { \
    std::ostringstream _gs_log_os; \
    _gs_log_os << msg; \
    ::gs::core::Logger::instance().log((level), __FILE__, __LINE__, _gs_log_os.str()); \
} while (0)
#define GS_LOG_INFO(msg)  GS_LOG(::gs::core::LogLevel::Info,  msg)
#define GS_LOG_WARN(msg)  GS_LOG(::gs::core::LogLevel::Warn,  msg)
#define GS_LOG_ERROR(msg) GS_LOG(::gs::core::LogLevel::Error, msg)

} // namespace gs::core
