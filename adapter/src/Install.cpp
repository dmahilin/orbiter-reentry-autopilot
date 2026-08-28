#include "deorb/adapter/Install.h"

#include <windows.h>

#include <fstream>

namespace deorb {
namespace adapter {

namespace {

HINSTANCE g_module = nullptr;
std::string g_root;

std::string parentDirectory(const std::string &path) {
  const auto slash = path.find_last_of("\\/");
  return slash == std::string::npos ? std::string() : path.substr(0, slash);
}

}  // namespace

void setModuleHandle(void *hDLL) {
  g_module = static_cast<HINSTANCE>(hDLL);
  g_root.clear();

  char buffer[MAX_PATH] = {0};
  const DWORD length = GetModuleFileNameA(g_module, buffer, MAX_PATH);
  if (length == 0 || length >= MAX_PATH) return;

  // <root>\Modules\Plugin\DeorbMFD.dll -> <root>
  const std::string plugin = parentDirectory(std::string(buffer, length));
  const std::string modules = parentDirectory(plugin);
  g_root = parentDirectory(modules);
}

const std::string &orbiterRoot() { return g_root; }

std::string configDirectory() {
  if (g_root.empty()) return std::string();
  return g_root + "\\Config\\DeorbMFD";
}

bool loadSiteChoice(nav::SiteChoice &choice, std::string &error) {
  choice = nav::SiteChoice{};
  error.clear();

  const std::string dir = configDirectory();
  if (dir.empty()) {
    error = "module path unknown";
    return false;
  }

  const std::string path = dir + "\\site.json";
  std::ifstream in(path);
  if (!in) return false;   // absent, and that is the normal case

  if (!nav::parseSiteChoice(in, choice, error)) {
    error = path + ": " + error;
    return false;
  }
  return true;
}

bool saveSiteChoice(const nav::SiteChoice &choice, std::string &error) {
  error.clear();
  const std::string dir = configDirectory();
  if (dir.empty()) {
    error = "module path unknown";
    return false;
  }

  const std::string path = dir + "\\site.json";
  std::ofstream out(path);
  if (!out) {
    error = "cannot write " + path;
    return false;
  }
  if (!nav::writeSiteChoice(out, choice)) {
    error = "failed while writing " + path;
    return false;
  }
  return true;
}

bool loadProfileForClass(const std::string &vesselClass, VehicleProfile &profile,
                         std::string &error) {
  const std::string dir = configDirectory();
  if (dir.empty()) {
    error = "module path unknown";
    return false;
  }

  const std::string path = dir + "\\" + vesselClass + ".cfg";
  std::ifstream in(path);
  if (!in) {
    error = "no profile at " + path;
    return false;
  }

  if (!loadVehicleProfile(in, profile, error)) {
    error = path + ": " + error;
    return false;
  }
  return true;
}

}  // namespace adapter
}  // namespace deorb
