// Tests for talOS/geometry. Three independent proof lines per group:
// group axioms on random inputs, exp/log round-trips including the
// small-angle and near-pi regimes, and cross-checks against independent
// Eigen paths (AngleAxis, Rotation2D, 4x4 homogeneous composition).
// Analytic Jacobians are checked against central finite differences.

#include <gtest/gtest.h>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <Eigen/LU>
#include <cmath>
#include <limits>
#include <numbers>
#include <random>

#include "talOS/geometry/lie.h"

namespace talos::geometry {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kTight = 1e-12;  // closed-form round-trips
constexpr double kFD = 1e-6;      // finite-difference agreement

std::mt19937_64 Rng() { return std::mt19937_64{0xC10C}; }

Eigen::Vector3d RandomAxis(std::mt19937_64& rng) {
  std::normal_distribution<double> n;
  Eigen::Vector3d a(n(rng), n(rng), n(rng));
  return a.normalized();
}

double RandomAngle(std::mt19937_64& rng, double lo = -kPi + 0.1,
                   double hi = kPi - 0.1) {
  return std::uniform_real_distribution<double>(lo, hi)(rng);
}

SO3<double> RandomSO3(std::mt19937_64& rng) {
  return SO3<double>::Exp(RandomAngle(rng) * RandomAxis(rng));
}

SE3<double> RandomSE3(std::mt19937_64& rng) {
  std::normal_distribution<double> n;
  Eigen::Matrix<double, 6, 1> tau;
  tau.head<3>() = RandomAngle(rng) * RandomAxis(rng);
  tau.tail<3>() = Eigen::Vector3d(n(rng), n(rng), n(rng));
  return SE3<double>::Exp(tau);
}

TEST(SO2, Axioms) {
  auto rng = Rng();
  std::uniform_real_distribution<double> u(-10, 10);
  for (int i = 0; i < 1000; ++i) {
    const SO2<double> a(u(rng)), b(u(rng)), c(u(rng));
    EXPECT_NEAR(((a * b) * c).angle(), (a * (b * c)).angle(), 1e-9);
    EXPECT_NEAR((a * SO2<double>::Identity()).angle(), a.angle(), 1e-12);
    EXPECT_NEAR((a * a.inverse()).angle(), 0.0, 1e-9);
    EXPECT_NEAR((a.boxplus(0.3)).boxminus(a), 0.3, 1e-12);
  }
}

TEST(SO2, MatchesEigenRotation2D) {
  auto rng = Rng();
  std::uniform_real_distribution<double> u(-kPi, kPi);
  for (int i = 0; i < 200; ++i) {
    const double t = u(rng);
    EXPECT_TRUE(SO2<double>(t).rotationMatrix().isApprox(
        Eigen::Rotation2Dd(t).matrix(), 1e-12));
    EXPECT_NEAR(SO2<double>::Exp(t).Log(), t, 1e-12);
  }
}

TEST(SE2, RoundTripAndOracle) {
  auto rng = Rng();
  std::uniform_real_distribution<double> u(-3, 3);
  for (int i = 0; i < 500; ++i) {
    Eigen::Vector3d tau(u(rng), u(rng), u(rng));
    const SE2<double> x = SE2<double>::Exp(tau);
    EXPECT_TRUE(x.Log().isApprox(tau, kTight)) << tau.transpose();
    // Inverse and composition against 3x3 homogeneous math.
    Eigen::Matrix3d m = Eigen::Matrix3d::Identity();
    m.block<2, 2>(0, 0) = x.rotation().rotationMatrix();
    m.block<2, 1>(0, 2) = x.translation();
    const SE2<double> y =
        SE2<double>::Exp(Eigen::Vector3d(u(rng), u(rng), u(rng)));
    Eigen::Matrix3d n = Eigen::Matrix3d::Identity();
    n.block<2, 2>(0, 0) = y.rotation().rotationMatrix();
    n.block<2, 1>(0, 2) = y.translation();
    const SE2<double> xy = x * y;
    EXPECT_TRUE(xy.rotation().rotationMatrix().isApprox(
        (m * n).block<2, 2>(0, 0), 1e-12));
    EXPECT_TRUE(xy.translation().isApprox((m * n).block<2, 1>(0, 2), 1e-12));
    EXPECT_TRUE((x * x.inverse()).translation().norm() < 1e-12);
  }
  // Origin: exact, no branches taken badly.
  EXPECT_TRUE(
      SE2<double>::Exp(Eigen::Vector3d::Zero()).translation().isZero(1e-15));
}

TEST(SE2, LogUsesPrincipalAngleNearFullTurns) {
  const Eigen::Vector2d translation(1.5, -2.0);
  for (double angle : {-2 * kPi, -2 * kPi - 1e-8, -2 * kPi + 1e-8, 2 * kPi,
                       2 * kPi - 1e-8, 2 * kPi + 1e-8}) {
    const SE2<double> pose(angle, translation);
    const auto tangent = pose.Log();
    ASSERT_TRUE(tangent.allFinite());
    EXPECT_NEAR(tangent(0), SO2<double>(angle).angle(), kTight);
    EXPECT_LT(tangent.tail<2>().norm(), 3.0);
    const auto recovered = SE2<double>::Exp(tangent);
    EXPECT_TRUE(recovered.translation().isApprox(translation, kTight));
    EXPECT_TRUE(recovered.rotation().rotationMatrix().isApprox(
        pose.rotation().rotationMatrix(), kTight));
  }
}

TEST(SO3, Axioms) {
  auto rng = Rng();
  for (int i = 0; i < 500; ++i) {
    const SO3<double> a = RandomSO3(rng), b = RandomSO3(rng),
                      c = RandomSO3(rng);
    EXPECT_TRUE(((a * b) * c)
                    .rotationMatrix()
                    .isApprox((a * (b * c)).rotationMatrix(), 1e-9));
    EXPECT_TRUE((a * a.inverse())
                    .rotationMatrix()
                    .isApprox(Eigen::Matrix3d::Identity(), 1e-12));
    EXPECT_TRUE(a.boxplus(Eigen::Vector3d(0.1, -0.2, 0.05))
                    .boxminus(a)
                    .isApprox(Eigen::Vector3d(0.1, -0.2, 0.05), 1e-9));
  }
}

TEST(SO3, ExpMatchesAngleAxis) {
  auto rng = Rng();
  for (int i = 0; i < 500; ++i) {
    const Eigen::Vector3d w = RandomAngle(rng) * RandomAxis(rng);
    const double theta = w.norm();
    Eigen::Matrix3d ref =
        Eigen::AngleAxisd(theta, w / theta).toRotationMatrix();
    EXPECT_TRUE(SO3<double>::Exp(w).rotationMatrix().isApprox(ref, 1e-12));
  }
  // Golden: 90 degrees about z.
  Eigen::Matrix3d rz90;
  rz90 << 0, -1, 0, 1, 0, 0, 0, 0, 1;
  EXPECT_TRUE(SO3<double>::Exp(Eigen::Vector3d(0, 0, kPi / 2))
                  .rotationMatrix()
                  .isApprox(rz90, 1e-15));
}

TEST(SO3, LogRoundTripEverywhere) {
  auto rng = Rng();
  // Generic angles.
  for (int i = 0; i < 500; ++i) {
    const Eigen::Vector3d w = RandomAngle(rng) * RandomAxis(rng);
    EXPECT_TRUE(SO3<double>::Exp(w).Log().isApprox(w, 1e-9)) << w.transpose();
  }
  // Tiny angles exercise the Taylor branch (down to 1e-12).
  for (const double s : {1e-4, 1e-6, 1e-8, 1e-10, 1e-12}) {
    const Eigen::Vector3d w = s * RandomAxis(rng);
    EXPECT_TRUE(SO3<double>::Exp(w).Log().isApprox(w, 1e-9)) << s;
  }
  // Near pi: both sides of the switch to the largest-diagonal method (1e-5
  // from pi). Below pi the logarithm is unique, so it reproduces w itself.
  for (const double e : {1e-2, 1e-4, 2e-5, 1e-5, 5e-6, 1e-6, 1e-8}) {
    for (int i = 0; i < 50; ++i) {
      const Eigen::Vector3d w = (kPi - e) * RandomAxis(rng);
      const Eigen::Vector3d back = SO3<double>::Exp(w).Log();
      EXPECT_NEAR(back.norm(), kPi - e, 1e-12) << e;
      EXPECT_TRUE(back.isApprox(w, 1e-8))
          << e << ": " << back.transpose() << " vs " << w.transpose();
    }
  }
  EXPECT_TRUE(SO3<double>::Identity().Log().isZero(1e-15));
}

TEST(SO3, AdjointIdentity) {
  // X * Exp(d) == Exp(Ad_X d) * X.
  auto rng = Rng();
  for (int i = 0; i < 200; ++i) {
    const SO3<double> x = RandomSO3(rng);
    const Eigen::Vector3d d =
        0.01 * RandomAxis(rng) * RandomAngle(rng, 0.0, 1.0);
    EXPECT_TRUE(
        (x * SO3<double>::Exp(d))
            .rotationMatrix()
            .isApprox((SO3<double>::Exp(x.adjoint() * d) * x).rotationMatrix(),
                      1e-12));
  }
}

TEST(SO3, RightJacobianMatchesFiniteDifferences) {
  auto rng = Rng();
  const double h = 1e-8;
  for (int i = 0; i < 100; ++i) {
    const Eigen::Vector3d w = RandomAngle(rng) * RandomAxis(rng);
    const Eigen::Matrix3d jr = SO3<double>::RightJacobianOfExp(w);
    Eigen::Matrix3d fd;
    for (int k = 0; k < 3; ++k) {
      Eigen::Vector3d dw = Eigen::Vector3d::Zero();
      dw(k) = h;
      fd.col(k) = (SO3<double>::Exp(w + dw).boxminus(SO3<double>::Exp(w))) / h;
    }
    EXPECT_TRUE(jr.isApprox(fd, kFD));
  }
}

TEST(SE3, ExpLogRoundTrip) {
  auto rng = Rng();
  std::normal_distribution<double> n;
  for (int i = 0; i < 500; ++i) {
    Eigen::Matrix<double, 6, 1> tau;
    tau.head<3>() = RandomAngle(rng) * RandomAxis(rng);
    tau.tail<3>() = Eigen::Vector3d(n(rng), n(rng), n(rng));
    EXPECT_TRUE(SE3<double>::Exp(tau).Log().isApprox(tau, 1e-9));
  }
  // Tiny and near-pi rotation parts.
  for (const double s : {1e-6, 1e-10}) {
    Eigen::Matrix<double, 6, 1> tau;
    tau.head<3>() = s * RandomAxis(rng);
    tau.tail<3>() = Eigen::Vector3d(0.1, -0.2, 0.3);
    EXPECT_TRUE(SE3<double>::Exp(tau).Log().isApprox(tau, 1e-9)) << s;
  }
  {
    Eigen::Matrix<double, 6, 1> tau;
    tau.head<3>() = (kPi - 1e-4) * RandomAxis(rng);
    tau.tail<3>() = Eigen::Vector3d(1, 2, 3);
    const SE3<double> x = SE3<double>::Exp(tau);
    EXPECT_TRUE(SE3<double>::Exp(x.Log()).matrix().isApprox(x.matrix(), 1e-6));
  }
  // Near-pi and exact-pi rotations: LeftVInverse stays finite and accurate
  // without 0/0 cancellation in (1 + cos theta) / (2 theta sin theta).
  for (const double angle : {kPi - 1e-7, kPi - 1e-8, kPi - 1e-12, kPi}) {
    SCOPED_TRACE(angle);
    for (int i = 0; i < 20; ++i) {
      const Eigen::Vector3d axis = RandomAxis(rng);
      const Eigen::Vector3d w = angle * axis;
      const Eigen::Matrix3d v_inv = SE3<double>::LeftVInverse(w);
      ASSERT_TRUE(v_inv.allFinite());
      EXPECT_TRUE((SE3<double>::LeftV(w) * v_inv)
                      .isApprox(Eigen::Matrix3d::Identity(), 1e-11));

      const SE3<double> x(SO3<double>::Exp(w), Eigen::Vector3d(1.0, -2.0, 3.0));
      const Eigen::Matrix<double, 6, 1> log_x = x.Log();
      ASSERT_TRUE(log_x.allFinite());
      const SE3<double> recovered = SE3<double>::Exp(log_x);
      EXPECT_TRUE(recovered.matrix().isApprox(x.matrix(), 1e-10))
          << "diff:\n"
          << (recovered.matrix() - x.matrix());
    }
  }
  // boxplus/boxminus round-trip.
  for (int i = 0; i < 200; ++i) {
    const SE3<double> a = RandomSE3(rng);
    Eigen::Matrix<double, 6, 1> dx;
    dx << 0.01, -0.02, 0.03, 0.1, 0.2, -0.1;
    EXPECT_TRUE(a.boxplus(dx).boxminus(a).isApprox(dx, 1e-9));
  }
}

TEST(SE3, MatchesHomogeneousMatrices) {
  // Composition, inverse and action against plain 4x4 math (no shared
  // formulas). Matrix products are associative, so this also proves the group
  // law.
  auto rng = Rng();
  for (int i = 0; i < 300; ++i) {
    const SE3<double> a = RandomSE3(rng), b = RandomSE3(rng);
    EXPECT_TRUE((a * b).matrix().isApprox(a.matrix() * b.matrix(), 1e-9));
    EXPECT_TRUE(a.inverse().matrix().isApprox(a.matrix().inverse(), 1e-9));
    const Eigen::Vector3d p(0.5, -1.5, 2.5);
    Eigen::Vector4d ph;
    ph << p, 1.0;
    EXPECT_TRUE(a.act(p).isApprox((a.matrix() * ph).head<3>(), 1e-9));
  }
}

TEST(SE3, RightJacobianMatchesFiniteDifferences) {
  // Series domain: optimizer-scale steps. Truncation is O(|tau|^4).
  const double h = 1e-8;
  for (int i = 0; i < 50; ++i) {
    Eigen::Matrix<double, 6, 1> tau =
        0.01 * Eigen::Matrix<double, 6, 1>::Random();
    const Eigen::Matrix<double, 6, 6> jr = SE3<double>::RightJacobianOfExp(tau);
    Eigen::Matrix<double, 6, 6> fd;
    for (int k = 0; k < 6; ++k) {
      Eigen::Matrix<double, 6, 1> dtau = Eigen::Matrix<double, 6, 1>::Zero();
      dtau(k) = h;
      fd.col(k) =
          (SE3<double>::Exp(tau + dtau).boxminus(SE3<double>::Exp(tau))) / h;
    }
    EXPECT_TRUE(jr.isApprox(fd, kFD));
  }
}

TEST(SO2, PrincipalAnglesAndCosSin) {
  EXPECT_NEAR(SO2<double>(-kPi).Log(), kPi, 1e-15);
  EXPECT_NEAR(SO2<double>(kPi + 0.2).Log(), -kPi + 0.2, 1e-14);
  EXPECT_NEAR(SO2<double>(-kPi - 0.2).Log(), kPi - 0.2, 1e-14);
  const SO2<double> a(kPi - 0.1), b(-kPi + 0.1);
  EXPECT_NEAR(b.boxminus(a), 0.2, 1e-14);
  EXPECT_NEAR((a * SO2<double>(0.2)).angle(), -kPi + 0.1, 1e-14);
  const auto r = SO2<double>::FromCosSin(0.0, 2.0);
  EXPECT_NEAR(r.angle(), kPi / 2, 1e-15);
  EXPECT_NEAR(r.cos(), 0.0, 1e-15);
  EXPECT_NEAR(r.sin(), 1.0, 1e-15);
}

TEST(SE2, DiscretizeMatchesIndependentLogOracle) {
  // Twist2d logarithm: a = omega*dt/2, c = a*cot(a);
  // vx' = c*vx + a*vy, vy' = -a*vx + c*vy.
  // These constants were evaluated independently, not via SE2.
  EXPECT_TRUE(SE2<double>::Discretize(1.0, -0.5, 2.0, 0.02)
                  .isApprox(Eigen::Vector3d(2.0, 0.9898666631109755,
                                            -0.5199333315554877),
                            1e-13));
  EXPECT_TRUE(SE2<double>::Discretize(1.2, -0.7, 2.4, 0.75)
                  .isApprox(Eigen::Vector3d(2.4, 0.22703523966970274,
                                            -1.5799372231406597),
                            1e-13));
  EXPECT_TRUE(SE2<double>::Discretize(1.0, -0.5, 0.0, 0.02)
                  .isApprox(Eigen::Vector3d(0.0, 1.0, -0.5), 1e-15));
  for (const double period :
       {0.0, -0.1, std::numeric_limits<double>::quiet_NaN(),
        std::numeric_limits<double>::infinity(),
        -std::numeric_limits<double>::infinity()}) {
    const Eigen::Vector3d twist =
        SE2<double>::Discretize(1.0, -0.5, 2.0, period);
    EXPECT_TRUE(twist.allFinite()) << period;
    EXPECT_TRUE(twist.isApprox(Eigen::Vector3d(2.0, 1.0, -0.5), 1e-15))
        << period;
  }
}

TEST(SE2, DiscretizedTwistIntegratesToRequestedPose) {
  auto rng = Rng();
  std::uniform_real_distribution<double> velocity(-3.0, 3.0);
  // Periods up to 2 s take |omega * dt| past pi (yet below 2 pi): the rate
  // must stay omega there instead of wrapping into the opposite turn.
  std::uniform_real_distribution<double> period(0.001, 2.0);
  for (int i = 0; i < 500; ++i) {
    const double vx = velocity(rng), vy = velocity(rng);
    const double omega = velocity(rng), dt = period(rng);
    const auto pose =
        SE2<double>::Exp(SE2<double>::Discretize(vx, vy, omega, dt) * dt);
    EXPECT_NEAR(pose.angle(), omega * dt, 1e-12);
    EXPECT_NEAR(pose.translation().x(), vx * dt, 1e-12);
    EXPECT_NEAR(pose.translation().y(), vy * dt, 1e-12);
  }
}

TEST(SO3, NormalizesNoisyAndReflectedMatrices) {
  const Eigen::Matrix3d reference =
      SO3<double>::Exp(Eigen::Vector3d(0.2, -0.4, 0.7)).rotationMatrix();
  Eigen::Matrix3d stretch = Eigen::Matrix3d::Identity();
  stretch.diagonal() << 1.1, 0.9, 1.05;
  EXPECT_TRUE(SO3<double>::FromMatrixNormalized(reference * stretch)
                  .rotationMatrix()
                  .isApprox(reference, 1e-12));
  stretch(2, 2) = -0.8;
  const Eigen::Matrix3d normalized =
      SO3<double>::FromMatrixNormalized(reference * stretch).rotationMatrix();
  EXPECT_NEAR(normalized.determinant(), 1.0, 1e-12);
  EXPECT_TRUE((normalized.transpose() * normalized)
                  .isApprox(Eigen::Matrix3d::Identity(), 1e-12));
  EXPECT_TRUE(normalized.isApprox(reference, 1e-12));
}

TEST(SO3, RightJacobianInverse) {
  auto rng = Rng();
  for (const double angle : {0.0, 1e-12, 1e-8, 0.01, 1.0, kPi - 1e-8, kPi}) {
    const Eigen::Vector3d w = angle * RandomAxis(rng);
    const Eigen::Matrix3d inverse = SO3<double>::RightJacobianInverse(w);
    EXPECT_TRUE((inverse * SO3<double>::RightJacobianOfExp(w))
                    .isApprox(Eigen::Matrix3d::Identity(), 1e-10));
    EXPECT_TRUE(inverse.isApprox(SE3<double>::LeftVInverse(-w), 1e-8));
  }
}

TEST(SE2, AdjointAndRightJacobian) {
  const double h = 1e-7;
  for (const double angle : {0.0, 1e-10, 0.3, 2.0}) {
    const Eigen::Vector3d tau(angle, 0.7, -0.4);
    const auto pose = SE2<double>::Exp(tau);
    const Eigen::Vector3d delta(0.01, -0.02, 0.03);
    const auto lhs = pose * SE2<double>::Exp(delta);
    const auto rhs = SE2<double>::Exp(pose.adjoint() * delta) * pose;
    EXPECT_NEAR(lhs.angle(), rhs.angle(), 1e-12);
    EXPECT_TRUE(lhs.translation().isApprox(rhs.translation(), 1e-12));
    Eigen::Matrix3d fd;
    for (int k = 0; k < 3; ++k) {
      Eigen::Vector3d step = Eigen::Vector3d::Zero();
      step(k) = h;
      fd.col(k) =
          SE2<double>::Exp(tau + step).boxminus(SE2<double>::Exp(tau - step)) /
          (2.0 * h);
    }
    EXPECT_TRUE(SE2<double>::RightJacobianOfExp(tau).isApprox(fd, 1e-6));
  }
}

// SO3::RightJacobianOfExp and SE3::LeftV must avoid catastrophic cancellation
// near sqrt(eps) where theta >= sqrt(eps) but theta^2 < sqrt(eps).
TEST(SO3, SmallAngleRightJacobianAndSE3LeftVAvoidCancellation) {
  for (const double theta : {1.5e-8, 5e-8, 1e-7, 1e-6, 1e-5, 1e-4}) {
    SCOPED_TRACE(theta);
    const double c = theta / std::sqrt(2.0);
    const Eigen::Vector3d w(c, c, 0.0);
    const double theta_sq = theta * theta;
    const double expected_a = 0.5 - theta_sq / 24.0;
    const double expected_b = 1.0 / 6.0 - theta_sq / 120.0;

    const Eigen::Matrix3d jr = SO3<double>::RightJacobianOfExp(w);
    const double jr_a = -jr(0, 2) / c;
    const double jr_b = jr(0, 1) / (c * c);
    EXPECT_NEAR(jr_a, expected_a, 1e-10);
    EXPECT_NEAR(jr_b, expected_b, 1e-10);

    const Eigen::Matrix3d lv = SE3<double>::LeftV(w);
    const double lv_a = lv(0, 2) / c;
    const double lv_b = lv(0, 1) / (c * c);
    EXPECT_NEAR(lv_a, expected_a, 1e-10);
    EXPECT_NEAR(lv_b, expected_b, 1e-10);
  }
}

TEST(SO3, SmallAngleExpAvoidsCancellation) {
  for (const double theta : {1.5e-8, 2e-8, 5e-8, 1e-7, 1e-6, 1e-5, 1e-4}) {
    SCOPED_TRACE(theta);
    const double c = theta / std::sqrt(2.0);
    const Eigen::Vector3d w(c, c, 0.0);
    const double theta_sq = theta * theta;
    const double expected_a = 1.0 - theta_sq / 6.0;
    const double expected_b = 0.5 - theta_sq / 24.0;

    const Eigen::Matrix3d r = SO3<double>::Exp(w).rotationMatrix();
    const double r_a = r(0, 2) / c;
    const double r_b = r(0, 1) / (c * c);
    EXPECT_NEAR(r_a, expected_a, 1e-10);
    EXPECT_NEAR(r_b, expected_b, 1e-10);
    EXPECT_TRUE(
        (r.transpose() * r).isApprox(Eigen::Matrix3d::Identity(), 1e-12));
  }
}

TEST(SE2, DiscretizeHandlesFullTurnMultiplesAndHugeInputs) {
  // Pure rotation at nonzero 2*pi multiples and huge angular rates stays exact
  // and finite without 0/0 or inf*0 -> NaN.
  for (const double omega :
       {2.0 * kPi, -2.0 * kPi, 4.0 * kPi, 1e200, -1e200, 1e308}) {
    SCOPED_TRACE(omega);
    const Eigen::Vector3d pure = SE2<double>::Discretize(0.0, 0.0, omega, 1.0);
    ASSERT_TRUE(pure.allFinite());
    EXPECT_DOUBLE_EQ(pure(0), omega);
    EXPECT_DOUBLE_EQ(pure(1), 0.0);
    EXPECT_DOUBLE_EQ(pure(2), 0.0);
  }

  // Nonzero linear velocity with huge |omega * dt| or overflowing omega * dt
  // stays finite (no 0/0 -> NaN from underflowed denom or sin(+inf)).
  for (const double omega : {2.0 * kPi, -2.0 * kPi, 1e200, 1e308}) {
    SCOPED_TRACE(omega);
    const Eigen::Vector3d twist =
        SE2<double>::Discretize(1.0, -0.5, omega, 2.0);
    EXPECT_TRUE(twist.allFinite()) << twist.transpose();
    EXPECT_DOUBLE_EQ(twist(0), omega);
  }
}

template <typename Scalar>
void VerifyWrapAngleContract() {
  constexpr Scalar kPiS = std::numbers::pi_v<Scalar>;
  constexpr Scalar kTwoPiS = Scalar(2) * kPiS;
  constexpr Scalar kEps = static_cast<Scalar>(1e-5);

  // Zero and negative zero (and exact even pi multiples) canonicalize to +0.0.
  for (const Scalar z : {Scalar(0), Scalar(-0.0), kTwoPiS, -kTwoPiS,
                         Scalar(4) * kPiS, Scalar(-4) * kPiS}) {
    const Scalar wrapped = WrapAngle(z);
    EXPECT_EQ(wrapped, Scalar(0));
    EXPECT_FALSE(std::signbit(wrapped));
    const auto tried = TryWrapAngle(z);
    ASSERT_TRUE(tried.has_value());
    EXPECT_EQ(*tried, Scalar(0));
    EXPECT_FALSE(std::signbit(*tried));
  }

  // Exact half-open principal interval (-pi, pi]: -pi maps to +pi, just above
  // -pi stays unchanged, and odd pi multiples wrap into (-pi, pi] at +/-pi
  // (up to 1 ULP in float where 3 * pi_f rounds down by 1 ULP).
  EXPECT_EQ(WrapAngle(kPiS), kPiS);
  EXPECT_EQ(WrapAngle(-kPiS), kPiS);
  for (const Scalar odd_pi : {Scalar(3) * kPiS, Scalar(-3) * kPiS}) {
    const Scalar wrapped = WrapAngle(odd_pi);
    EXPECT_GT(wrapped, -kPiS);
    EXPECT_LE(wrapped, kPiS);
    EXPECT_NEAR(std::abs(wrapped), kPiS, kEps);
  }
  const Scalar above_neg_pi = std::nextafter(-kPiS, Scalar(0));
  EXPECT_EQ(WrapAngle(above_neg_pi), above_neg_pi);
  EXPECT_NEAR(WrapAngle(kPiS + static_cast<Scalar>(0.25)),
              -kPiS + static_cast<Scalar>(0.25), kEps);
  EXPECT_NEAR(WrapAngle(-kPiS - static_cast<Scalar>(0.25)),
              kPiS - static_cast<Scalar>(0.25), kEps);

  // Huge finite values remain finite inside (-pi, pi].
  const Scalar huge = std::numeric_limits<Scalar>::max() / Scalar(2);
  for (const Scalar big : {huge, -huge}) {
    const Scalar wrapped = WrapAngle(big);
    ASSERT_TRUE(std::isfinite(wrapped));
    EXPECT_GT(wrapped, -kPiS);
    EXPECT_LE(wrapped, kPiS);
    const auto tried = TryWrapAngle(big);
    ASSERT_TRUE(tried.has_value());
    EXPECT_EQ(*tried, wrapped);
  }

  // Non-finite inputs return NaN from WrapAngle and nullopt from TryWrapAngle.
  const Scalar nan = std::numeric_limits<Scalar>::quiet_NaN();
  const Scalar inf = std::numeric_limits<Scalar>::infinity();
  for (const Scalar bad : {nan, inf, -inf}) {
    EXPECT_TRUE(std::isnan(WrapAngle(bad)));
    EXPECT_FALSE(TryWrapAngle(bad).has_value());
  }
}

TEST(SO2, WrapAngleAndTryWrapAngleContract) {
  VerifyWrapAngleContract<double>();
  VerifyWrapAngleContract<float>();
  // In IEEE-754 double, 3 * pi is exact, so +/-3*pi map exactly to +pi.
  EXPECT_DOUBLE_EQ(WrapAngle(3.0 * std::numbers::pi), std::numbers::pi);
  EXPECT_DOUBLE_EQ(WrapAngle(-3.0 * std::numbers::pi), std::numbers::pi);
}

}  // namespace
}  // namespace talos::geometry
