// Ported from the Python package's test/test_guard.py (removed; see 942ce2f).

#include <limits>
#include <string_view>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "mullet_localization/guard.hpp"

using Eigen::Vector3d;
using mullet_localization::DivergenceGuard;

namespace
{

const Vector3d kStill = Vector3d::Zero();
using Sample = std::pair<Vector3d, Vector3d>;  // p, v

// Each sample stamped dt apart and checked 25 ms later. Returns the results.
std::vector<bool> run(
  DivergenceGuard & g, const std::vector<Sample> & samples, double dt = 0.1, double t0 = 100.0)
{
  std::vector<bool> ok;
  for (std::size_t i = 0; i < samples.size(); ++i) {
    const double t = t0 + static_cast<double>(i) * dt;
    ok.push_back(g.check(t + 0.025, t, samples[i].first, samples[i].second));
  }
  return ok;
}

bool reasonHas(const DivergenceGuard & g, std::string_view word)
{
  return g.reason() && g.reason()->find(word) != std::string::npos;
}

}  // namespace

TEST(Guard, HoverAndNormalFlightPass)
{
  DivergenceGuard g;
  std::vector<Sample> walk;
  for (int i = 0; i < 100; ++i) {
    walk.push_back({{0.5 * i * 0.1, 0.0, -2.0}, {0.5, 0.0, 0.0}});
  }
  EXPECT_EQ(run(g, walk), std::vector<bool>(100, true));
  EXPECT_FALSE(g.reason());
}

TEST(Guard, TodaysDivergenceTripsAndLatches)
{
  // 2026-11-28: FAST-LIO at (32 km, -40 km, 60 km), ~1 km/s, drone on the ground.
  DivergenceGuard g;
  std::vector<Sample> s(5, {kStill, kStill});
  s.push_back({{32299.0, -39912.0, 60450.0}, {385.0, -751.0, 963.0}});
  EXPECT_EQ(run(g, s), (std::vector<bool>{true, true, true, true, true, false}));
  EXPECT_TRUE(reasonHas(g, "speed")) << g.reason().value_or("(no reason)");
  // Latched: good data afterwards is still refused, and the reason does not change.
  const auto reason = g.reason();
  EXPECT_FALSE(g.check(200.025, 200.0, kStill, kStill));
  EXPECT_EQ(g.reason(), reason);
}

TEST(Guard, PositionJumpWithPlausibleVelocityTrips)
{
  DivergenceGuard g;
  EXPECT_EQ(run(g, {{kStill, kStill}, {{3.0, 0.0, 0.0}, kStill}}), (std::vector<bool>{true, false}));
  EXPECT_TRUE(reasonHas(g, "jumped")) << g.reason().value_or("(no reason)");
}

TEST(Guard, ClockJumpTrips)
{
  DivergenceGuard g;
  std::vector<Sample> still(12, {kStill, kStill});  // 1.1 s: past the warm-up
  EXPECT_EQ(run(g, still), std::vector<bool>(12, true));
  EXPECT_FALSE(g.warming_up());
  EXPECT_FALSE(g.check(100.0 + 3600, 101.2, kStill, kStill));  // Orin clock synced under the stack
  EXPECT_TRUE(reasonHas(g, "clock")) << g.reason().value_or("(no reason)");
}

TEST(Guard, StampGoingBackTrips)
{
  DivergenceGuard g({.warmup = 0.0});
  EXPECT_TRUE(g.check(100.025, 100.0, kStill, kStill));
  EXPECT_FALSE(g.check(100.035, 99.99, kStill, kStill));
  EXPECT_TRUE(reasonHas(g, "back")) << g.reason().value_or("(no reason)");
}

TEST(Guard, StartUpClockOffsetIsDroppedNotLatched)
{
  // 2026-12-01: FAST-LIO's first samples, before the MID-360 synced to gPTP, stamped 2.6 s ahead.
  DivergenceGuard g;
  for (int i = 0; i < 5; ++i) {
    const double t = 100.0 + i * 0.1;
    EXPECT_FALSE(g.check(t - 2.6, t, kStill, kStill)) << "sample " << i;
  }
  EXPECT_FALSE(g.reason());
  EXPECT_TRUE(g.warming_up());
  // The LiDAR syncs: its stamps go back to the host clock, then pass and arm the guard.
  std::vector<Sample> still(12, {kStill, kStill});
  EXPECT_EQ(run(g, still, 0.1, 97.95), std::vector<bool>(12, true));
  EXPECT_FALSE(g.warming_up());
  EXPECT_FALSE(g.check(97.95 + 1.2 - 2.6, 97.95 + 1.2, kStill, kStill));
  EXPECT_TRUE(reasonHas(g, "clock")) << g.reason().value_or("(no reason)");
}

TEST(Guard, BadStampRestartsTheWarmUp)
{
  DivergenceGuard g;
  std::vector<Sample> still(6, {kStill, kStill});
  EXPECT_EQ(run(g, still), std::vector<bool>(6, true));
  EXPECT_FALSE(g.check(100.6 + 5.0, 100.6, kStill, kStill));  // dropped
  EXPECT_EQ(run(g, still, 0.1, 105.7), std::vector<bool>(6, true));
  EXPECT_TRUE(g.warming_up());  // 0.5 s since the bad stamp, not 1 s
  EXPECT_FALSE(g.reason());
}

TEST(Guard, OtherFaultsLatchDuringWarmUp)
{
  DivergenceGuard g;
  EXPECT_FALSE(g.check(100.025, 100.0, kStill, {12.0, 0.0, 0.0}));
  EXPECT_TRUE(reasonHas(g, "speed")) << g.reason().value_or("(no reason)");
}

TEST(Guard, NonFiniteTrips)
{
  DivergenceGuard g;
  const Vector3d nan_p(std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0);
  EXPECT_FALSE(g.check(100.025, 100.0, nan_p, kStill));
}

TEST(Guard, SlowDriftAgainstGoodGnssTripsAfterHold)
{
  // Degenerate LIO over an open field: 2 m/s of drift while GNSS says the drone hovers.
  DivergenceGuard g;
  std::vector<bool> ok;
  for (int i = 0; i < 20; ++i) {
    const double t = 100.0 + i * 0.1;
    g.gps(t, 0.0, 0.0, 0.2, true);
    ok.push_back(g.check(t + 0.025, t, {0.2 * i, 0.0, 0.0}, {2.0, 0.0, 0.0}));
  }
  // Tolerated for 1 s, then tripped.
  EXPECT_EQ(std::vector<bool>(ok.begin(), ok.begin() + 10), std::vector<bool>(10, true));
  EXPECT_FALSE(ok.back());
  EXPECT_TRUE(reasonHas(g, "GNSS")) << g.reason().value_or("(no reason)");
}

TEST(Guard, HeadingDoesNotMatterAgainstGnss)
{
  // Same speed, different direction: LIO's world heading is arbitrary, so this must pass.
  DivergenceGuard g;
  for (int i = 0; i < 30; ++i) {
    const double t = 100.0 + i * 0.1;
    g.gps(t, 3.0, 0.0, 0.2, true);
    EXPECT_TRUE(g.check(t + 0.025, t, {0.0, 0.3 * i, 0.0}, {0.0, 3.0, 0.0})) << "sample " << i;
  }
}

TEST(Guard, PoorOrStaleGnssIsIgnored)
{
  DivergenceGuard g;
  for (int i = 0; i < 30; ++i) {
    const double t = 100.0 + i * 0.1;
    g.gps(t, 0.0, 0.0, 2.0, true);  // under trees: 2 m/s accuracy
    EXPECT_TRUE(g.check(t + 0.025, t, {0.2 * i, 0.0, 0.0}, {2.0, 0.0, 0.0})) << "sample " << i;
  }
  DivergenceGuard stale;
  stale.gps(100.0, 0.0, 0.0, 0.2, true);  // last GNSS 1 s before: stale
  std::vector<Sample> drift;
  for (int i = 0; i < 30; ++i) {
    drift.push_back({{0.2 * i, 0.0, 0.0}, {2.0, 0.0, 0.0}});
  }
  EXPECT_EQ(run(stale, drift, 0.1, 101.0), std::vector<bool>(30, true));
}

TEST(Guard, LimitsAreHonored)
{
  // The node passes max_speed from its parameter.
  DivergenceGuard g({.max_speed = 5.0});
  EXPECT_TRUE(g.check(100.025, 100.0, kStill, {4.0, 0.0, 0.0}));
  EXPECT_FALSE(g.check(100.125, 100.1, {0.4, 0.0, 0.0}, {6.0, 0.0, 0.0}));
  EXPECT_TRUE(reasonHas(g, "speed")) << g.reason().value_or("(no reason)");
}

TEST(Guard, FaultReasons)
{
  const Vector3d nan_p(std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0);
  DivergenceGuard nonfinite;
  EXPECT_FALSE(nonfinite.check(100.0, 100.0, nan_p, kStill));
  EXPECT_EQ(nonfinite.reason(), "non-finite pose or velocity");

  DivergenceGuard speed;
  EXPECT_FALSE(speed.check(100.0, 100.0, kStill, {12.25, 0.0, 0.0}));
  EXPECT_EQ(speed.reason(), "speed 12.25 m/s > 10");

  DivergenceGuard clock({.warmup = 0.0});
  EXPECT_TRUE(clock.check(100.0, 100.0, kStill, kStill));
  EXPECT_FALSE(clock.check(98.625, 100.125, kStill, kStill));
  EXPECT_EQ(clock.reason(), "sample stamp -1.50 s from now (clock jump or stalled estimator)");

  DivergenceGuard backwards({.warmup = 0.0});
  EXPECT_TRUE(backwards.check(100.0, 100.0, kStill, kStill));
  EXPECT_FALSE(backwards.check(100.0, 99.875, kStill, kStill));
  EXPECT_EQ(backwards.reason(), "sample stamp went back 0.125 s");

  DivergenceGuard jump;
  EXPECT_TRUE(jump.check(100.0, 100.0, kStill, kStill));
  EXPECT_FALSE(jump.check(100.125, 100.125, {3.0, 0.0, 0.0}, kStill));
  EXPECT_EQ(jump.reason(), "position jumped 3.00 m in 0.12 s");

  DivergenceGuard gnss({.gps_hold = -1.0});
  gnss.gps(100.0, 0.0, 0.0, 0.2, true);
  EXPECT_FALSE(gnss.check(100.0, 100.0, kStill, {2.0, 0.0, 0.0}));
  EXPECT_EQ(gnss.reason(), "horizontal speed 2.0 m/s vs GNSS 0.0 m/s for -1 s");
}

TEST(Guard, SpeedReasonFormatsLimits)
{
  DivergenceGuard fractional({.max_speed = 5.25});
  EXPECT_FALSE(fractional.check(100.0, 100.0, kStill, {6.0, 0.0, 0.0}));
  EXPECT_EQ(fractional.reason(), "speed 6.00 m/s > 5.25");

  // Just over the limit: one decimal printed "1.5 m/s > 1.5".
  DivergenceGuard marginal({.max_speed = 1.5});
  EXPECT_FALSE(marginal.check(100.0, 100.0, kStill, {1.53, 0.0, 0.0}));
  EXPECT_EQ(marginal.reason(), "speed 1.53 m/s > 1.5");

  DivergenceGuard small({.max_speed = 1e-5});
  EXPECT_FALSE(small.check(100.0, 100.0, kStill, {1.0, 0.0, 0.0}));
  EXPECT_EQ(small.reason(), "speed 1.00 m/s > 1e-05");
}
