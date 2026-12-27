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
  /** Frames handed to the driver, and frames whose outcome it has reported. */
  std::atomic<uint32_t> sent{0U};
  std::atomic<uint32_t> done{0U};
  /** Outcomes, newest in bit 0: set when the addressed device acknowledged. */
  std::atomic<uint32_t> outcomes{0U};

  /** Driver callback; outcomes arrive in send order, from one task. */
  void report(bool acknowledged) {
    outcomes.store((outcomes.load(std::memory_order_relaxed) << 1U) | (acknowledged ? 1U : 0U),
                   std::memory_order_relaxed);
    done.fetch_add(1U, std::memory_order_release);
  }

  /**
   * State stored with a CSI record: link (4 bits), sent (16), done (16), and
   * the last 28 outcomes. An ACK can also answer the station's own IP traffic,
   * so a later record tells the host whether this frame was really delivered.
   */
  uint64_t snapshot() const {
    return static_cast<uint64_t>(current.load(std::memory_order_acquire) & 0x0FU) |
           (static_cast<uint64_t>(sent.load(std::memory_order_acquire) & 0xFFFFU) << 4U) |
           (static_cast<uint64_t>(done.load(std::memory_order_acquire) & 0xFFFFU) << 20U) |
           (static_cast<uint64_t>(outcomes.load(std::memory_order_relaxed) & 0x0FFFFFFFU) << 36U);
  }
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
