/*
 * ESPectre fork - sensing links to several existing Wi-Fi devices
 *
 * SPDX-License-Identifier: GPL-3.0-only
 *
 * During raw collection the wifi_raw generator visits the associated AP
 * (link 0) and then each configured station (links 1..N) in turn. An ACK does
 * not name its sender, so the link of the frame sent last identifies it; the
 * one-shot ACK credit rejects anything that arrives later than 5 ms.
 */
#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <string_view>

#include "runtime/mac_address_helpers.h"

namespace espectre {

/// @cond INTERNAL
constexpr size_t SENSING_LINKS_MAX_PEERS = 15U;

struct SensingLinks {
  /** True only while a raw collection session is open. */
  std::atomic<bool> rotate{false};
  /** Link of the frame sent last: 0 is the AP. */
  std::atomic<uint8_t> current{0U};
};

inline SensingLinks &sensing_links() {
  static SensingLinks links;
  return links;
}

using SensingPeerList = std::array<std::array<uint8_t, 6U>, SENSING_LINKS_MAX_PEERS>;

/** Parse comma-separated MACs. Returns the count, or 0 when any entry is invalid. */
inline size_t parse_sensing_peers(std::string_view text, SensingPeerList &out) {
  size_t count = 0U;
  while (!text.empty()) {
    const size_t comma = text.find(',');
    if (count == out.size() || !parse_unicast_mac_address(text.substr(0U, comma), out[count].data())) return 0U;
    ++count;
    if (comma == std::string_view::npos) break;
    text.remove_prefix(comma + 1U);
    if (text.empty()) return 0U;
  }
  return count;
}
/// @endcond

}  // namespace espectre
