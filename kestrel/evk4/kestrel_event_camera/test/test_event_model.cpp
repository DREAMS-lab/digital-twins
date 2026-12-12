#include "kestrel_event_camera/event_model.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {
using kestrel_event_camera::EventBatch;
using kestrel_event_camera::EventModel;
#define CHECK(expr) do { if (!(expr)) throw std::runtime_error( \
  std::string(__func__) + ":" + std::to_string(__LINE__) + ": " #expr); } while (false)

EventBatch pixel(EventModel& model, std::uint8_t level, std::int64_t ns) {
  return model.process(&level, 1, 1, 1, ns);
}
void check_empty(const EventBatch& b) {
  CHECK(!b.truncated && b.x.empty() && b.y.empty() && b.polarity.empty() && b.dt_ns.empty());
}

void stationary_and_polarity() {
  EventModel model(std::log(2.0), std::log(2.0));
  auto b = pixel(model, 0, 1000);
  check_empty(b);
  CHECK(b.start_ns == 1000);
  check_empty(pixel(model, 0, 2000));
  check_empty(pixel(model, 1, 3000));  // L8 zero shares the log(1) floor
  for (const auto& direction : {std::pair<int, int>{2, 1}, {1, 0}}) {
    b = pixel(model, static_cast<std::uint8_t>(direction.first), direction.second ? 4000 : 5000);
    CHECK(!b.truncated && b.x == std::vector<std::uint16_t>{0} && b.y == b.x);
    CHECK(b.dt_ns == std::vector<std::uint32_t>{1000});
    CHECK(b.polarity.size() == 1 && b.polarity.front() == direction.second);
  }
}

void residual_and_reversal() {
  EventModel model(0.30, 0.12);
  check_empty(pixel(model, 100, 0));
  check_empty(pixel(model, 120, 4000));
  check_empty(pixel(model, 120, 4000));  // duplicate must not erase the subthreshold rise
  auto b = pixel(model, 150, 5000);
  CHECK(b.start_ns == 4000 && b.polarity == std::vector<std::uint8_t>{1});
  const auto on_dt = std::lround(1000 * (0.30 - std::log(1.20)) / std::log(150.0 / 120));
  CHECK(b.dt_ns.size() == 1 && b.dt_ns.front() == on_dt);
  check_empty(pixel(model, 125, 6000));  // >OFF change from 150, but not from the last crossing
  b = pixel(model, 115, 7000);
  const auto off_dt = std::lround(1000 * (std::log(1.25) - 0.18) / std::log(125.0 / 115));
  CHECK(b.start_ns == 6000 && b.polarity == std::vector<std::uint8_t>{0});
  CHECK(b.dt_ns.size() == 1 && b.dt_ns.front() == off_dt);
}

void multiple_crossings_sorted() {
  EventModel model(std::log(2.0), std::log(2.0));
  const std::uint8_t first[]{4, 16}, last[]{16, 2};
  check_empty(model.process(first, 2, 1, 2, 19));
  const auto b = model.process(last, 2, 1, 2, 1219);
  CHECK(b.start_ns == 19 && !b.truncated);
  CHECK((b.dt_ns == std::vector<std::uint32_t>{400, 600, 800, 1200, 1200}));
  CHECK((b.x == std::vector<std::uint16_t>{1, 0, 1, 0, 1}));
  CHECK(b.y == std::vector<std::uint16_t>(5, 0));
  CHECK((b.polarity == std::vector<std::uint8_t>{0, 1, 0, 1, 0}));
}

void overflow_and_recovery() {
  EventModel model(0.5, 0.5, 2);
  const std::uint8_t dark[]{1, 1, 1}, flash[]{10, 10, 10}, dim[]{11, 11, 11}, edge[]{11, 11, 13};
  check_empty(model.process(dark, 3, 1, 3, 0));
  auto b = model.process(flash, 3, 1, 3, 1000);
  CHECK(b.truncated && b.x.size() == 2 && b.y.size() == 2 && b.polarity.size() == 2);
  CHECK((b.dt_ns == std::vector<std::uint32_t>{217, 434}));
  check_empty(model.process(flash, 3, 1, 3, 2000));
  check_empty(model.process(dim, 3, 1, 3, 3000));
  b = model.process(edge, 3, 1, 3, 4000);
  CHECK(!b.truncated && b.x == std::vector<std::uint16_t>{2});
  CHECK(b.polarity == std::vector<std::uint8_t>{1});  // skipped pixel retained its residual

  EventModel exactly_full(std::log(2.0), std::log(2.0), 2);
  check_empty(pixel(exactly_full, 1, 0));
  b = pixel(exactly_full, 4, 100);
  CHECK(!b.truncated && b.x.size() == 2);

  // The implicit count here exceeds even uint64_t. Runtime is still bounded by the cap.
  EventModel tiny(std::numeric_limits<double>::denorm_min(), 0.2, 3);
  check_empty(pixel(tiny, 1, 0));
  b = pixel(tiny, 255, 100);
  CHECK(b.truncated && b.x.size() == 3 && b.dt_ns.front() == 0);
  check_empty(pixel(tiny, 255, 200));
  check_empty(pixel(tiny, 254, 300));
}

void discontinuities() {
  EventModel model(std::log(2.0), std::log(2.0), 20, 10);
  check_empty(pixel(model, 1, 100));
  CHECK(pixel(model, 2, 110).dt_ns.size() == 1);  // exactly the max gap is valid
  check_empty(pixel(model, 128, 121));
  CHECK(pixel(model, 64, 122).polarity == std::vector<std::uint8_t>{0});
  check_empty(pixel(model, 1, 90));  // rewind
  check_empty(pixel(model, 1, 91));
  check_empty(pixel(model, 100, 91));  // same-stamp replacement: no delayed burst either
  check_empty(pixel(model, 100, 92));
  CHECK(pixel(model, 200, 93).polarity == std::vector<std::uint8_t>{1});
  model.reset();
  check_empty(pixel(model, 1, 94));
  check_empty(pixel(model, 1, std::numeric_limits<std::int64_t>::min()));
  check_empty(pixel(model, 255, std::numeric_limits<std::int64_t>::max()));

  EventModel long_gap(std::log(2.0), 0.2, 10, UINT32_MAX);
  check_empty(pixel(long_gap, 1, -100));
  CHECK(pixel(long_gap, 2, std::int64_t(UINT32_MAX) - 100).dt_ns ==
        std::vector<std::uint32_t>{UINT32_MAX});
}

void geometry_and_stride() {
  EventModel model(std::log(2.0), std::log(2.0));
  const std::uint8_t a[]{1, 1, 0, 1, 1}, b[]{1, 1, 255, 255, 1, 2};
  check_empty(model.process(a, 2, 2, 3, 0));
  auto batch = model.process(b, 2, 2, 4, 100);
  CHECK(batch.x == std::vector<std::uint16_t>{1} && batch.y == batch.x);
  CHECK(batch.dt_ns == std::vector<std::uint32_t>{100});
  const std::uint8_t reshaped[]{200, 200, 200, 200};
  check_empty(model.process(reshaped, 4, 1, 4, 101));
  check_empty(model.process(reshaped, 1, 4, 1, 102));
  std::vector<std::uint8_t> wide(65536, 1);
  check_empty(model.process(wide.data(), 65536, 1, 65536, 103));
  wide.back() = 2;
  batch = model.process(wide.data(), 65536, 1, 65536, 104);
  CHECK(batch.x == std::vector<std::uint16_t>{65535});
}

template <typename F> void invalid(F call) {
  try { call(); } catch (const std::invalid_argument&) { return; }
  throw std::runtime_error("expected invalid_argument");
}
void invalid_arguments() {
  invalid([] { EventModel m(0.0); });
  invalid([] { EventModel m(0.1, -0.1); });
  invalid([] { EventModel m(std::numeric_limits<double>::quiet_NaN()); });
  invalid([] { EventModel m(0.1, std::numeric_limits<double>::infinity()); });
  invalid([] { EventModel m(0.1, 0.1, 0); });
  invalid([] { EventModel m(0.1, 0.1, 1, 0); });
  invalid([] { EventModel m(0.1, 0.1, 1, std::int64_t(UINT32_MAX) + 1); });
  EventModel model;
  const std::uint8_t p = 1;
  check_empty(pixel(model, 10, 0));
  invalid([&] { model.process(nullptr, 1, 1, 1, 1); });
  invalid([&] { model.process(&p, 0, 1, 1, 1); });
  invalid([&] { model.process(&p, 1, 0, 1, 1); });
  invalid([&] { model.process(&p, 2, 1, 1, 1); });
  invalid([&] { model.process(&p, 65537, 1, 65537, 1); });
  invalid([&] { model.process(&p, 1, 65537, 1, 1); });
  CHECK(pixel(model, 20, 2).dt_ns.size() == 3);  // invalid input did not poison the state
}

// Independent small reference: track absolute last crossing and walk through
// thresholds singly. Check packet order, polarity, times and multiplicity.
void reference_sequence() {
  constexpr std::size_t n = 8;
  constexpr double on = 0.19, off = 0.27;
  EventModel model(on, off);
  std::array<std::uint8_t, n> image{};
  std::array<double, n> ref{}, previous{};
  std::mt19937 gen(636);
  std::int64_t t = 0;
  for (int frame = 0; frame < 300; ++frame) {
    struct Crossing { long dt; std::size_t x; bool on; };
    std::vector<Crossing> expected;
    for (std::size_t x = 0; x < n; ++x) {
      image[x] = static_cast<std::uint8_t>(gen() % 256);
      const auto now = std::log(std::max(1, int(image[x])));
      if (!frame) ref[x] = now;
      while (now - ref[x] >= on || ref[x] - now >= off) {
        const bool rising = now > ref[x];
        ref[x] += rising ? on : -off;
        expected.push_back({std::lround(100000 * (ref[x] - previous[x]) / (now - previous[x])),
                            x, rising});
      }
      previous[x] = now;
    }
    std::stable_sort(expected.begin(), expected.end(),
                     [](const Crossing& a, const Crossing& b) { return a.dt < b.dt; });
    const auto b = model.process(image.data(), n, 1, n, t);
    CHECK(!b.truncated && b.start_ns == (frame ? t - 100000 : t));
    CHECK(b.x.size() == expected.size() && b.y.size() == b.x.size());
    CHECK(b.dt_ns.size() == b.x.size() && b.polarity.size() == b.x.size());
    for (std::size_t i = 0; i < expected.size(); ++i) {
      CHECK(b.x[i] == expected[i].x && b.y[i] == 0);
      CHECK(b.dt_ns[i] == expected[i].dt && b.polarity[i] == expected[i].on);
    }
    t += 100000;
  }
}
}  // namespace

int main() {
  try {
    stationary_and_polarity();
    residual_and_reversal();
    multiple_crossings_sorted();
    overflow_and_recovery();
    discontinuities();
    geometry_and_stride();
    invalid_arguments();
    reference_sequence();
  } catch (const std::exception& e) {
    std::cerr << "FAIL: " << e.what() << '\n';
    return 1;
  }
  std::cout << "Event model: 8 test groups passed\n";
}
