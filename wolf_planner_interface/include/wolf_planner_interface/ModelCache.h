/* SPDX-License-Identifier: BSD-3-Clause
 * Copyright (c) Gennaro Raiola
 */
#pragma once

#include <array>
#include <cstdlib>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>
#include <boost/uuid/detail/sha1.hpp>
#include <unistd.h>

namespace wolf_planner {

inline std::string cacheDigest(boost::uuids::detail::sha1& hash) {
  boost::uuids::detail::sha1::digest_type words;
  hash.get_digest(words);
  std::ostringstream result;
  result << std::hex << std::setfill('0');
  // Boost exposes either five uint32 words or twenty bytes, depending on its
  // version. Promote bytes before streaming so every key is printable hex.
  for (const auto word : words) {
    result << std::setw(static_cast<int>(2 * sizeof(word))) << static_cast<std::uint64_t>(word);
  }
  return result.str();
}

/** Content identity for generated models. This is a cache key, not authentication. */
inline std::filesystem::path modelCacheDirectory(
    const std::filesystem::path& root, const std::vector<std::string>& files) {
  boost::uuids::detail::sha1 hash;
  const std::string abi = "wolf-model-cache-v1:"
#ifdef WOLF_PLANNER_MPC_CACHE_ABI
      WOLF_PLANNER_MPC_CACHE_ABI
#else
      "source-only"
#endif
      ":" __VERSION__;
  hash.process_bytes(abi.data(), abi.size());
  std::array<char, 65536> buffer;
  for (const auto& file : files) {
    std::ifstream input(file, std::ios::binary);
    if (!input) throw std::invalid_argument("Cannot read model-cache input: " + file);
    const auto size = std::to_string(std::filesystem::file_size(file)) + ":";
    hash.process_bytes(size.data(), size.size());
    while (input.read(buffer.data(), buffer.size()) || input.gcount()) {
      hash.process_bytes(buffer.data(), input.gcount());
    }
    if (input.bad()) throw std::runtime_error("Failed reading model-cache input: " + file);
  }
  return root / cacheDigest(hash);
}

inline std::string modelCacheInstance(const std::string& instance) {
  boost::uuids::detail::sha1 hash;
  hash.process_bytes(instance.data(), instance.size());
  return cacheDigest(hash);
}

/** Use a per-user cache; image build users and runtime users can differ. */
inline std::filesystem::path defaultModelCacheRoot() {
  if (const char* cache = std::getenv("XDG_CACHE_HOME"); cache && std::filesystem::path(cache).is_absolute()) {
    return std::filesystem::path(cache) / "wolf_planner";
  }
  if (const char* home = std::getenv("HOME"); home && std::filesystem::path(home).is_absolute()) {
    return std::filesystem::path(home) / ".cache" / "wolf_planner";
  }
  return std::filesystem::temp_directory_path() / ("wolf_planner_" + std::to_string(getuid()));
}

}  // namespace wolf_planner
