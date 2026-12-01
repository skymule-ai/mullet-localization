// Ported from the Python package's test/test_frames.py (removed; see 942ce2f), plus golden vectors
// from its frames.py.

#include <algorithm>
#include <cmath>
#include <numbers>
#include <random>

#include <gtest/gtest.h>

#include "mullet_localization/frames.hpp"

using Eigen::Quaterniond;
using Eigen::Vector3d;
using mullet_localization::fluToFrd;
using mullet_localization::toPx4;
using mullet_localization::variances;

namespace
{

const Vector3d kZero = Vector3d::Zero();
const Quaterniond kIdentity = Quaterniond::Identity();
constexpr double kPi = std::numbers::pi;

Quaterniond yaw(double rad) {return {std::cos(rad / 2), 0.0, 0.0, std::sin(rad / 2)};}

void expectNear(const Vector3d & got, const Vector3d & want, double tol = 1e-12)
{
  EXPECT_LT((got - want).norm(), tol)
    << "got " << got.transpose() << ", want " << want.transpose();
}

// q and -q are the same rotation. Printed w, x, y, z.
void expectNear(const Quaterniond & got, const Quaterniond & want, double tol = 1e-12)
{
  const double d = std::min(
    (got.coeffs() - want.coeffs()).norm(), (got.coeffs() + want.coeffs()).norm());
  EXPECT_LT(d, tol)
    << "got " << got.w() << ' ' << got.vec().transpose()
    << ", want " << want.w() << ' ' << want.vec().transpose();
}

}  // namespace

TEST(Frames, FlipCommutesWithRotation)
{
  // Rotating then flipping must equal flipping the attitude and the vector, for any attitude.
  std::mt19937 rng(0);
  std::normal_distribution<double> n;
  for (int i = 0; i < 100; ++i) {
    const Quaterniond q = Quaterniond(n(rng), n(rng), n(rng), n(rng)).normalized();
    const Vector3d v(n(rng), n(rng), n(rng));
    expectNear(fluToFrd(Vector3d(q * v)), fluToFrd(q) * fluToFrd(v));
  }
}

TEST(Frames, YawLeftIsNegativeFrdYaw)
{
  // Facing +y (left) at (1, 2, 3) in FLU: PX4 sees (1, -2, -3), heading -90 degrees.
  const auto out = toPx4({1, 2, 3}, yaw(kPi / 2), {1, 0, 0}, kZero, kZero, kIdentity);
  expectNear(out.position, {1, -2, -3});
  expectNear(out.q, yaw(-kPi / 2));
  // 1 m/s forward in the body is 1 m/s along world +y, so -y in FRD.
  expectNear(out.velocity, {0, -1, 0});
}

TEST(Frames, LeverArm)
{
  // base_link 1 m ahead of the estimator body, yawing left at 1 rad/s, body not translating.
  const auto out = toPx4(kZero, kIdentity, kZero, {0, 0, 1}, {1, 0, 0}, kIdentity);
  expectNear(out.position, {1, 0, 0});
  expectNear(out.velocity, {0, -1, 0});  // moving left
  expectNear(out.angular_velocity, {0, 0, -1});  // yaw rate about down
}

TEST(Frames, ExtrinsicRotation)
{
  // Estimator body rolled 90 degrees from base_link: its z is base_link's -y.
  const Quaterniond roll(std::cos(kPi / 4), std::sin(kPi / 4), 0.0, 0.0);
  const Quaterniond body_q_base = roll.conjugate();
  const auto out = toPx4(kZero, roll, kZero, {0, 0, 1}, kZero, body_q_base);
  expectNear(out.q, kIdentity);  // base_link level
  expectNear(out.angular_velocity, {0, 1, 0});  // FLU -y is FRD +y
}

TEST(Frames, Variances)
{
  std::array<double, 36> pose{}, twist{};
  const double pose_diag[6] = {1.0, 2.0, 3.0, 0.1, 0.2, 0.3};
  const double twist_diag[6] = {0.4, 0.5, 0.6, 0.0, 0.0, 0.0};
  for (int i = 0; i < 6; ++i) {
    pose[i * 6 + i] = pose_diag[i];
    twist[i * 6 + i] = twist_diag[i];
  }
  // Off-diagonal terms must not leak into the variances (indexing mistakes).
  pose[1] = pose[6] = 9.0;
  twist[2] = twist[12] = 9.0;
  const auto var = variances(pose, twist);
  expectNear(var.position, {1, 2, 3});
  expectNear(var.orientation, Vector3d::Constant(0.3));
  expectNear(var.velocity, Vector3d::Constant(0.6));
}

// Golden vectors: frames.py to_px4 on a tilted, yawed, moving and rotating body, with the
// extrinsics in config/ev_bridge.yaml and config/ev_bridge_fast_lio.yaml (2026-11-30).
// Every term of the conversion contributes, so this pins the bridge to the Python it replaced.
struct Golden
{
  const char * name;
  Vector3d body_t_base;
  Quaterniond body_q_base;
  Vector3d p;
  Quaterniond q;
  Vector3d v;
  Vector3d w;
};

TEST(Frames, MatchesPythonOnRealExtrinsics)
{
  const Vector3d p_in(1.5, -2.0, 0.7);
  const Quaterniond q_in(
    0.9233805168766387, 0.10259783520851541, -0.20519567041703082, 0.3077935056255462);
  const Vector3d v_in(0.8, -0.3, 0.2);
  const Vector3d w_in(0.1, -0.2, 0.5);

  const Golden cases[] = {
    {"openvins", {0.0115, -0.050, -0.153}, Quaterniond(0.5, 0.5, -0.5, 0.5),
      {1.5871947368421053, 1.9851052631578947, -0.5650315789473683},
      Quaterniond(
        0.15389675281277315, 0.5642880936468349, 0.4616902584383194, -0.6668859288553501),
      {0.7294368421052632, -0.16778684210526312, -0.5371789473684211},
      {0.5, 0.09999999999999999, -0.20000000000000007}},
    {"fast_lio", {0.024, -0.023, -0.121}, Quaterniond(0.0, 0.0, 0.0, 1.0),
      {1.5696842105263158, 1.9673157894736841, -0.6008947368421053},
      Quaterniond(
        -0.3077935056255462, -0.20519567041703082, 0.10259783520851541, -0.9233805168766387),
      {0.7114789473684211, -0.158078947368421, -0.5332263157894737},
      {-0.1, -0.2, -0.5}},
  };
  for (const auto & c : cases) {
    SCOPED_TRACE(c.name);
    const auto out = toPx4(p_in, q_in, v_in, w_in, c.body_t_base, c.body_q_base);
    expectNear(out.position, c.p);
    expectNear(out.q, c.q);
    expectNear(out.velocity, c.v);
    expectNear(out.angular_velocity, c.w);
  }
}
