// SPDX-License-Identifier: BSD-3-Clause
#include <wolf_planner_interface/ModelCache.h>
#include <iostream>
#include <unistd.h>

int main() {
  const auto scratch = std::filesystem::temp_directory_path() /
      ("wolf_model_cache_test_" + std::to_string(getpid()));
  struct Cleanup {
    std::filesystem::path path;
    ~Cleanup() { std::error_code error; std::filesystem::remove_all(path, error); }
  } cleanup{scratch};
  try {
    if (wolf_planner::modelCacheInstance("abc") != "a9993e364706816aba3e25717850c26c9cd0d89d") {
      throw std::runtime_error("Cache digest does not match the SHA1 known-answer vector");
    }
    if (!wolf_planner::defaultModelCacheRoot().is_absolute()) {
      throw std::runtime_error("Default model cache must use an absolute per-user path");
    }
    std::filesystem::create_directories(scratch);
    const auto model = scratch / "model.urdf";
    { std::ofstream out(model); out << "first model"; }
    const auto first = wolf_planner::modelCacheDirectory(scratch, {model.string()});
    const auto key = first.filename().string();
    if (key.size() != 40 || key.find_first_not_of("0123456789abcdef") != std::string::npos) {
      throw std::runtime_error("Model cache key contains non-hexadecimal filename bytes");
    }
    if (first != wolf_planner::modelCacheDirectory(scratch, {model.string()})) {
      throw std::runtime_error("Identical model content did not reuse its cache key");
    }
    { std::ofstream out(model); out << "another robot model"; }
    if (first == wolf_planner::modelCacheDirectory(scratch, {model.string()})) {
      throw std::runtime_error("Changed robot model reused stale generated libraries");
    }
    if (wolf_planner::modelCacheInstance("/robot_a/planner") ==
        wolf_planner::modelCacheInstance("/robot_b/planner")) {
      throw std::runtime_error("Concurrent robot instances shared a generation directory");
    }
    bool rejected = false;
    try { wolf_planner::modelCacheDirectory(scratch, {(scratch / "missing.urdf").string()}); }
    catch (const std::invalid_argument&) { rejected = true; }
    if (!rejected) throw std::runtime_error("Missing model file was accepted for cache identity");
    std::cout << "PASS: SHA1 known answer, portable hex path, stable model identity, changed-model invalidation, instance isolation, missing input rejection\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "FAIL: " << error.what() << '\n';
    return 1;
  }
}
