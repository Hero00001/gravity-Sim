#pragma once

#include <filesystem>
#include <string>

namespace gs::core {

// Windows path resolution for logs, user data and bundled resources.
// An optional base-directory override relocates every path for tests.
class Paths {
public:
    // Directory containing the running executable (GetModuleFileNameW).
    static std::filesystem::path exeDir();

    // %LOCALAPPDATA%\Sadim\sadim.log, falling back to <exeDir>\sadim.log.
    static std::filesystem::path logFile();

    // %APPDATA%\Sadim, falling back to <exeDir>\data.
    static std::filesystem::path dataDir();

    // Bundled assets: <exeDir>, <exeDir>/assets, and <exeDir>/../.. in Debug.
    static std::filesystem::path resourceDir();

    // Absolute paths are returned unchanged; relative paths resolve under dataDir().
    static std::filesystem::path resolveWritable(const std::string& userPath);

    // Injectable relocation seam for headless tests.
    static void setBaseDirectory(const std::filesystem::path& base);
    static void resetBaseDirectory();
    static bool hasBaseDirectoryOverride();
};

} // namespace gs::core
