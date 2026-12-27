#include "core/paths.hpp"
#include <cstdlib>
#include <vector>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <shlobj.h>
#endif

namespace fs = std::filesystem;
namespace gs::core {

namespace {
fs::path g_baseOverride;

#ifdef _WIN32
fs::path knownFolder(REFKNOWNFOLDERID id) {
    PWSTR wide = nullptr;
    if (FAILED(SHGetKnownFolderPath(id, 0, nullptr, &wide)) || !wide) return {};
    fs::path result(wide);
    CoTaskMemFree(wide);
    return result;
}

fs::path envWide(const wchar_t* name) {
    const wchar_t* value = _wgetenv(name);
    return value ? fs::path(value) : fs::path{};
}
#endif
} // namespace

fs::path Paths::exeDir() {
    if (!g_baseOverride.empty()) return g_baseOverride;
#ifdef _WIN32
    std::vector<wchar_t> buf(MAX_PATH + 1, L'\0');
    DWORD n = GetModuleFileNameW(nullptr, buf.data(), DWORD(buf.size()));
    while (n >= buf.size() - 1) {
        buf.resize(buf.size() * 2, L'\0');
        n = GetModuleFileNameW(nullptr, buf.data(), DWORD(buf.size()));
    }
    if (n > 0) return fs::path(buf.data()).parent_path();
#endif
    return fs::current_path();
}

fs::path Paths::logFile() {
    if (!g_baseOverride.empty()) return g_baseOverride / "sadim.log";
#ifdef _WIN32
    fs::path local = envWide(L"LOCALAPPDATA");
    if (local.empty()) local = knownFolder(FOLDERID_LocalAppData);
    if (!local.empty()) return local / "Sadim" / "sadim.log";
#else
    const char* value = std::getenv("XDG_STATE_HOME");
    if (value && *value) return fs::path(value) / "Sadim" / "sadim.log";
#endif
    return exeDir() / "sadim.log";
}

fs::path Paths::dataDir() {
    if (!g_baseOverride.empty()) return g_baseOverride / "Sadim";
#ifdef _WIN32
    fs::path app = envWide(L"APPDATA");
    if (app.empty()) app = knownFolder(FOLDERID_RoamingAppData);
    if (!app.empty()) return app / "Sadim";
#else
    const char* value = std::getenv("XDG_CONFIG_HOME");
    if (value && *value) return fs::path(value) / "Sadim";
#endif
    return exeDir() / "data";
}

fs::path Paths::resourceDir() {
    const fs::path exe = exeDir();
    std::error_code ec;
    if (fs::is_directory(exe / "assets", ec)) return exe / "assets";
#ifdef _DEBUG
    const fs::path devRoot = exe.parent_path().parent_path();
    if (fs::is_directory(devRoot / "third_party", ec)) return devRoot / "third_party";
#endif
    return exe;
}

fs::path Paths::resolveWritable(const std::string& userPath) {
    const fs::path p(userPath);
    if (p.is_absolute()) return p;
    return dataDir() / p;
}

void Paths::setBaseDirectory(const fs::path& base) { g_baseOverride = base; }
void Paths::resetBaseDirectory() { g_baseOverride.clear(); }
bool Paths::hasBaseDirectoryOverride() { return !g_baseOverride.empty(); }

} // namespace gs::core
