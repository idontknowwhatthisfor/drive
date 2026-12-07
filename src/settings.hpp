// settings kept between runs: a small text file of `key = value` lines, read at start (the command
// line still wins) and written when you quit or change engine. Scripted runs (--frames) neither read
// nor write it, so they stay repeatable.
//
// Where: $XDG_CONFIG_HOME/drive/settings.txt, else ~/.config/drive/settings.txt.
#pragma once
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <map>
#include <string>

namespace settings {

inline std::string path() {
    const char *xdg = std::getenv("XDG_CONFIG_HOME");
    const char *home = std::getenv("HOME");
    std::filesystem::path dir = xdg && *xdg ? std::filesystem::path(xdg) : std::filesystem::path(home && *home ? home : ".") / ".config";
    return (dir / "drive" / "settings.txt").string();
}

inline std::map<std::string, std::string> load(const std::string &file) {
    std::map<std::string, std::string> kv;
    std::ifstream in(file);
    std::string line;
    auto trim = [](std::string s) {
        auto a = s.find_first_not_of(" \t\r"), b = s.find_last_not_of(" \t\r");
        return a == std::string::npos ? std::string() : s.substr(a, b - a + 1);
    };
    while (std::getline(in, line)) {
        if (line.empty() || line[0] == '#') continue;
        auto eq = line.find('=');
        if (eq == std::string::npos) continue;
        kv[trim(line.substr(0, eq))] = trim(line.substr(eq + 1));
    }
    return kv;
}

inline bool save(const std::string &file, const std::map<std::string, std::string> &kv) {
    std::error_code ec;
    std::filesystem::create_directories(std::filesystem::path(file).parent_path(), ec);
    std::ofstream out(file);
    if (!out) return false;
    out << "# drive's settings (written by drive; the command line overrides them)\n";
    for (const auto &[k, v] : kv) out << k << " = " << v << "\n";
    return static_cast<bool>(out);
}

}  // namespace settings
