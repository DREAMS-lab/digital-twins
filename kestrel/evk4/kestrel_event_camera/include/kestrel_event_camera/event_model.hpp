#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <vector>

namespace kestrel_event_camera {

struct EventBatch {
  std::int64_t start_ns{};
  std::vector<std::uint16_t> x, y;
  std::vector<std::uint8_t> polarity;
  std::vector<std::uint32_t> dt_ns;
  bool truncated{};
};

// Ideal contrast sensor driven by L8 render samples, linear in log luminance
// between samples. Times within an interval are estimates, not measurements.
class EventModel {
 public:
  explicit EventModel(double on = 0.2, double off = 0.2, std::size_t max_events = 500000,
                      std::int64_t max_gap_ns = 100000000)
      : on_(on), off_(off), limit_(max_events), gap_(max_gap_ns) {
    if (!(on > 0 && std::isfinite(on) && off > 0 && std::isfinite(off)))
      throw std::invalid_argument("contrast thresholds must be finite and positive");
    if (limit_ == 0 || gap_ <= 0 || gap_ > std::numeric_limits<std::uint32_t>::max())
      throw std::invalid_argument("event limit must be positive and gap must fit uint32 nanoseconds");
  }

  void reset() noexcept { seeded_ = false; }

  // Caller owns at least (height-1)*stride + width bytes for the duration
  // of this call. No reference to the caller's buffer is retained.
  EventBatch process(const std::uint8_t* mono, std::uint32_t width, std::uint32_t height,
                     std::uint32_t stride, std::int64_t stamp_ns) {
    constexpr std::uint32_t extent = 1u << 16;
    if (!mono || !width || !height || width > extent || height > extent || stride < width ||
        std::uint64_t(height - 1) * stride + width > std::numeric_limits<std::size_t>::max())
      throw std::invalid_argument("invalid L8 image pointer, dimensions or stride");

    EventBatch batch;
    batch.start_ns = stamp_ns;
    // Unsigned subtraction handles even a jump between opposite int64 limits.
    const auto elapsed = std::uint64_t(stamp_ns) - std::uint64_t(last_ns_);
    const bool seed = !seeded_ || width != width_ || height != height_ ||
                      stamp_ns < last_ns_ || elapsed > std::uint64_t(gap_);
    reset();  // A failed allocation mid-frame must not leave a partially advanced model.
    const std::size_t pixels = std::size_t(width) * height;
    if (seed) {
      prev_.resize(pixels);
      residual_.assign(pixels, 0.0);
      for (std::uint32_t y = 0; y < height; ++y)
        std::copy_n(mono + std::size_t(y) * stride, width, prev_.data() + std::size_t(y) * width);
    } else {
      batch.start_ns = last_ns_;
      events_.clear();
      const auto& log_l8 = log_table();
      std::size_t p = 0;
      for (std::uint32_t y = 0; y < height; ++y) {
        const auto* row = mono + std::size_t(y) * stride;
        for (std::uint32_t x = 0; x < width; ++x, ++p) {
          const auto old = prev_[p], now = row[x];
          if (old == now) continue;
          prev_[p] = now;
          if (elapsed == 0) {
            // A replacement at the same time has no observable path. Rebase
            // changed pixels only; an identical duplicate preserves residuals.
            if (log_l8[now] != log_l8[old]) residual_[p] = 0;
            continue;
          }
          const double delta = log_l8[now] - log_l8[old];
          const double prior = residual_[p];
          const double total = prior + delta;
          const bool on = delta > 0;
          const double threshold = on ? on_ : off_;
          const double magnitude = on ? total : -total;
          // Allow a few log-table ULPs at an exact crossing (e.g. doubling).
          // Bound the slack relative to the threshold, including very small ones.
          const double slack = std::min(8 * std::numeric_limits<double>::epsilon(), threshold * 1e-9);
          if (delta == 0 || magnitude + slack < threshold) {
            residual_[p] = total;
            continue;
          }
          const double crossings = std::floor((magnitude + slack) / threshold);
          const auto room = limit_ - events_.size();
          const auto keep = crossings < static_cast<double>(room)
                                ? static_cast<std::size_t>(crossings) : room;
          if (crossings > static_cast<double>(room)) batch.truncated = true;
          // Advance through *all* crossings, even when output is full. For
          // vanishing thresholds the quotient can overflow or lose integer bits.
          const double rem = crossings < (1ULL << 52)
                                 ? std::max(0.0, magnitude - crossings * threshold)
                                 : std::fmod(magnitude, threshold);
          residual_[p] = on ? rem : -rem;
          if (!keep) continue;
          const double first = threshold - (on ? prior : -prior);
          const double scale = static_cast<double>(elapsed) / std::abs(delta);
          for (std::size_t k = 0; k < keep; ++k) {
            const double dt = (first + static_cast<double>(k) * threshold) * scale;
            events_.push_back({static_cast<std::uint32_t>(std::clamp(dt + 0.5, 0.0, double(elapsed))),
                               static_cast<std::uint16_t>(x), static_cast<std::uint16_t>(y),
                               static_cast<std::uint8_t>(on)});
          }
        }
      }
      // On overload we keep the first crossings in raster order and flag the
      // loss. Only the retained events are sorted; discarded ones cost no loop.
      std::stable_sort(events_.begin(), events_.end(),
                       [](const Event& a, const Event& b) { return a.dt < b.dt; });
      batch.x.reserve(events_.size());
      batch.y.reserve(events_.size());
      batch.polarity.reserve(events_.size());
      batch.dt_ns.reserve(events_.size());
      for (const auto& event : events_) {
        batch.x.push_back(event.x);
        batch.y.push_back(event.y);
        batch.polarity.push_back(event.pol);
        batch.dt_ns.push_back(event.dt);
      }
    }
    width_ = width;
    height_ = height;
    last_ns_ = stamp_ns;
    seeded_ = true;
    return batch;
  }

 private:
  static const std::array<double, 256>& log_table() {
    static const auto lut = [] {
      std::array<double, 256> values{};  // 0 and 1 map to log(1).
      for (std::size_t i = 2; i < values.size(); ++i) values[i] = std::log(static_cast<double>(i));
      return values;
    }();
    return lut;
  }
  struct Event { std::uint32_t dt; std::uint16_t x, y; std::uint8_t pol; };
  double on_, off_;
  std::size_t limit_;
  std::int64_t gap_, last_ns_{};
  std::uint32_t width_{}, height_{};
  bool seeded_{};
  std::vector<std::uint8_t> prev_;
  std::vector<double> residual_;  // log(previous luminance) minus last crossing level
  std::vector<Event> events_;
};

}  // namespace kestrel_event_camera
