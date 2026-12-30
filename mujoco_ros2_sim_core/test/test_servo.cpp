// The servo model against what its equations say, with a load that is integrated here: an
// arm on the joint, with or without gravity (the Unity simulator's ServoPendulumTests, whose
// numbers are in its docs/Servo-Model-Validation.md).
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <vector>

#include "mujoco_ros2_sim_core/servo.hpp"

using namespace mujoco_sim::servo;

namespace
{

// The validation report's servo.
Spec reportSpec()
{
  Spec spec;
  spec.p_gain = 20.0; spec.d_gain = 0.5; spec.torque_limit = 2.0; spec.inertia = 2e-3;
  spec.static_friction = 0.15; spec.dynamic_friction = 0.08; spec.stribeck_velocity = 0.1; spec.viscous = 0.005;
  spec.backlash_width = 0.0174; spec.stiffness = 50.0; spec.damping = 0.5;
  return spec;
}

// An arm on the joint: its inertia, the torque of its weight (m g l, 0 without gravity) and
// friction at its bearing; stepped as the physics would, the damper implicitly.
struct Arm
{
  double inertia{0.01}, weight{0.0}, friction{0.0};
  double q{0.0}, w{0.0};
  double torque{0.0};  // the transmission's, at the last step

  void step(const Spec &spec, State &state, double dt)
  {
    const Output out = advance(spec, state, q, w, dt);
    const double spring = out.drive - spec.stiffness * q;  // and - damping_now * w, implicitly:
    double       other  = spring - weight * std::sin(q);
    if (friction > 0.0)
    {
      // Coulomb friction that holds the arm when it is still and nothing overcomes it.
      const double still = std::fabs(w) < 1e-6 ? std::max(-friction, std::min(friction, -(other - out.damping_now * w))) : 0.0;
      other += std::fabs(w) < 1e-6 ? still : -std::copysign(friction, w);
    }
    w      = (w + dt * other / inertia) / (1.0 + dt * out.damping_now / inertia);
    q     += dt * w;
    torque = spring - out.damping_now * w;
  }
};

const double kDt = 0.001;

}  // namespace

TEST(Servo, FrictionCurveOfTheReport)
{
  // "モデル [N m]" of the report's table, section 3.
  const Spec spec = reportSpec();
  EXPECT_NEAR(frictionTorque(spec, 0.05), 0.1348, 5e-5);
  EXPECT_NEAR(frictionTorque(spec, 0.10), 0.1063, 5e-5);
  EXPECT_NEAR(frictionTorque(spec, 0.20), 0.0823, 5e-5);
  EXPECT_NEAR(frictionTorque(spec, 0.50), 0.0825, 5e-5);
  EXPECT_NEAR(frictionTorque(spec, 1.00), 0.0850, 5e-5);
  EXPECT_NEAR(frictionTorque(spec, 2.00), 0.0900, 5e-5);
  EXPECT_NEAR(frictionTorque(spec, -0.05), -0.1348, 5e-5);
}

TEST(Servo, DeadZone)
{
  Spec spec;
  spec.backlash_width = 0.02;  // b = 0.01
  double d, engaged;
  deadZone(spec, 0.0, d, engaged);
  EXPECT_DOUBLE_EQ(d, 0.0);
  EXPECT_DOUBLE_EQ(engaged, 0.0);
  deadZone(spec, 0.01, d, engaged);  // at the gap's edge: 24 % of the stiffness already
  EXPECT_NEAR(d, 0.01 * (1.0 - std::tanh(1.0)), 1e-12);
  EXPECT_NEAR(d / 0.01, 0.238, 1e-3);
  deadZone(spec, 0.1, d, engaged);  // far in: the gap's half is taken off
  EXPECT_NEAR(d, 0.09, 1e-6);
  EXPECT_NEAR(engaged, 1.0, 1e-6);
  deadZone(spec, -0.1, d, engaged);
  EXPECT_NEAR(d, -0.09, 1e-6);
  spec.backlash_width = 0.0;  // no gap: a plain spring
  deadZone(spec, 0.03, d, engaged);
  EXPECT_DOUBLE_EQ(d, 0.03);
  EXPECT_DOUBLE_EQ(engaged, 1.0);
}

// Followed at a steady speed, the servo's error is what its friction asks of its gain: the
// friction is found again from the error (the report's section 3, where the Unity simulator
// is within 0.8 %).
TEST(Servo, FrictionIsFoundFromTheError)
{
  for (const double speed : {0.05, 0.1, 0.2, 0.5, 1.0, 2.0})
  {
    Spec spec       = reportSpec();
    spec.stiffness  = 0.2;  // as the report: the transmission out of the way
    spec.backlash_width = 0.0;
    State state;
    Arm   arm;
    arm.inertia = 0.05;  // heavy enough for the transmission's damper to steady the slow sliding
    double sum = 0.0; int count = 0;
    const int steps = static_cast<int>(8.0 / kDt);
    for (int i = 0; i < steps; ++i)
    {
      const double t = (i + 1) * kDt;
      if (i % 20 == 0)
      {
        // At 50 Hz, as a controller sends them: where to be when the next one comes.
        command(state, speed * (i * kDt + spec.command_period), speed);
      }
      arm.step(spec, state, kDt);
      if (i >= steps * 3 / 4)
      {
        // The rotor's balance at a steady speed: Kp (q_cmd - qm) + Kd (w_cmd - wm) = tau_f + tau_t.
        sum += spec.p_gain * (speed * t - state.rotor_position) + spec.d_gain * (speed - state.rotor_velocity) - state.torque;
        ++count;
      }
    }
    const double measured = sum / count, model = frictionTorque(spec, speed);
    EXPECT_NEAR(state.rotor_velocity, speed, 0.02 * speed) << "at " << speed;
    EXPECT_NEAR(measured, model, 0.01 * model) << "at " << speed;
  }
}

// A slow triangle of a command, no gravity, friction at the arm's bearing: the arm stays
// behind by the gap when the command turns round. The loop is some 20 to 30 % narrower than
// the gap written (the guide says why: the gap's edge is smooth).
TEST(Servo, BacklashShowsAsHysteresis)
{
  Spec spec = reportSpec();
  spec.static_friction = spec.dynamic_friction = 0.0;  // the rotor follows the command closely
  spec.viscous = 0.0;
  State state;
  Arm   arm;
  arm.friction = 0.05;
  const double amplitude = 0.3, speed = 0.075, period = 4.0 * amplitude / speed;
  std::vector<double> up, down;  // the arm's angle when the rotor passes zero, going up and going down
  double before = 0.0;
  for (int i = 0; i < static_cast<int>(3.0 * period / kDt); ++i)
  {
    const double t     = (i + 1) * kDt;
    const double phase = std::fmod(t, period) / period;
    const double goal  = phase < 0.25 ? 4 * amplitude * phase : (phase < 0.75 ? amplitude * (2 - 4 * phase) : amplitude * (4 * phase - 4));
    command(state, goal, 0.0);
    arm.step(spec, state, kDt);
    if (t > period)
    {
      if (before < 0.0 && state.rotor_position >= 0.0) { up.push_back(arm.q); }
      if (before > 0.0 && state.rotor_position <= 0.0) { down.push_back(arm.q); }
    }
    before = state.rotor_position;
  }
  ASSERT_GE(up.size(), 1u);
  ASSERT_GE(down.size(), 1u);
  // Going up the arm is behind (below), going down it is above: the loop's width.
  const double width = down.back() - up.back();
  EXPECT_GT(width, 0.0);
  // The gap less its smooth edge, and the spring's stretch under the bearing's friction on
  // both sides (2 * 0.05 / 50 = 0.002).
  EXPECT_GT(width, 0.7 * spec.backlash_width);
  EXPECT_LT(width, spec.backlash_width + 2.0 * arm.friction / spec.stiffness + 0.002);

  // Without a gap the loop is the spring's stretch alone.
  Spec  tight = spec;
  tight.backlash_width = 0.0;
  State tight_state;
  Arm   tight_arm;
  tight_arm.friction = 0.05;
  up.clear(); down.clear(); before = 0.0;
  for (int i = 0; i < static_cast<int>(3.0 * period / kDt); ++i)
  {
    const double t     = (i + 1) * kDt;
    const double phase = std::fmod(t, period) / period;
    const double goal  = phase < 0.25 ? 4 * amplitude * phase : (phase < 0.75 ? amplitude * (2 - 4 * phase) : amplitude * (4 * phase - 4));
    command(tight_state, goal, 0.0);
    tight_arm.step(tight, tight_state, kDt);
    if (t > period)
    {
      if (before < 0.0 && tight_state.rotor_position >= 0.0) { up.push_back(tight_arm.q); }
      if (before > 0.0 && tight_state.rotor_position <= 0.0) { down.push_back(tight_arm.q); }
    }
    before = tight_state.rotor_position;
  }
  ASSERT_GE(up.size(), 1u);
  ASSERT_GE(down.size(), 1u);
  EXPECT_NEAR(down.back() - up.back(), 2.0 * tight_arm.friction / tight.stiffness, 0.0006);
  EXPECT_GT(width, (down.back() - up.back()) + 0.6 * spec.backlash_width);
}

// A pendulum swept through its lowest point: the command goes one way all the time, the
// weight's torque changes sign, and the gears go over from one flank to the other (the
// report's section 2: the deflection from -b to +b).
TEST(Servo, TheGapIsCrossedWhenTheLoadTurnsRound)
{
  Spec  spec = reportSpec();
  State state;
  Arm   arm;
  arm.inertia = 0.01;
  arm.weight  = 0.5;  // m g l [N m]
  arm.q       = -0.45;
  const double speed = 0.15, b = spec.backlash_width / 2;
  double       before_crossing = 0.0, after_crossing = 0.0;
  for (int i = 0; i < static_cast<int>(8.0 / kDt); ++i)
  {
    const double t    = (i + 1) * kDt;
    const double goal = -0.45 + speed * std::max(0.0, t - 1.0);
    command(state, goal, 0.0);
    arm.step(spec, state, kDt);
    if (std::fabs(arm.q + 0.25) < 0.002) { before_crossing = state.deflection; }
    if (std::fabs(arm.q - 0.25) < 0.002) { after_crossing = state.deflection; }
  }
  // Before the lowest point the weight pulls the arm ahead (the servo holds it back: -),
  // past it the weight pulls back (the servo pushes: +). The deflection is the gap's half
  // and the spring's stretch under 0.5 sin(0.25) = 0.12 N m.
  EXPECT_LT(before_crossing, -0.5 * b);
  EXPECT_GT(after_crossing, 0.5 * b);
  EXPECT_NEAR(before_crossing, -after_crossing, 0.3 * b);
  EXPECT_LT(std::fabs(before_crossing), b + 0.12 / spec.stiffness + 0.5 * b);
}

// Held against gravity the servo sticks: no chatter (the report's section 4).
TEST(Servo, HoldsWithoutChatter)
{
  Spec  spec = reportSpec();
  State state;
  Arm   arm;
  arm.weight = 0.5;
  double low = 1e9, high = -1e9, fastest = 0.0;
  for (int i = 0; i < static_cast<int>(6.0 / kDt); ++i)
  {
    command(state, 0.6, 0.0);
    arm.step(spec, state, kDt);
    if (i > static_cast<int>(4.0 / kDt))
    {
      low = std::min(low, arm.q); high = std::max(high, arm.q);
      fastest = std::max(fastest, std::fabs(arm.w));
    }
  }
  EXPECT_LT(high - low, 1e-4);
  EXPECT_LT(fastest, 1e-3);
  EXPECT_DOUBLE_EQ(state.rotor_velocity, 0.0);  // stuck
  // Where: the weight 0.5 sin(q) through the gap and the spring, the servo's error within
  // what the static friction leaves standing.
  EXPECT_GT(arm.q, 0.6 - (0.5 * std::sin(0.6) + spec.static_friction) / spec.p_gain - spec.backlash_width - 0.01);
  EXPECT_LT(arm.q, 0.6);
}

TEST(Servo, TorqueLimitRotorStopsAndCommands)
{
  // The torque is limited: against a weight of 0.5 N m a servo of 0.18 N m does not get past
  // asin(0.18 / 0.5) = 0.368 rad.
  Spec spec = reportSpec();
  spec.torque_limit = 0.18;
  spec.static_friction = spec.dynamic_friction = 0.0;
  State state;
  Arm   arm;
  arm.weight = 0.5;
  double highest = 0.0;
  for (int i = 0; i < static_cast<int>(30.0 / kDt); ++i)
  {
    command(state, 1.2, 0.0);
    arm.step(spec, state, kDt);
    highest = std::max(highest, arm.q);
  }
  // It swings about that angle and comes to rest there; the swing does not grow: without
  // any loss it would reach 0.77 rad, where the servo's work 0.18 q is the weight's
  // 0.5 (1 - cos q), and with the rotor's viscous friction it stays under that.
  EXPECT_GT(highest, 0.65);
  EXPECT_LT(highest, 0.77);
  EXPECT_NEAR(arm.q, std::asin(0.18 / 0.5), 0.01) << "torque " << arm.torque << " rotor " << state.rotor_position;
  EXPECT_NEAR(arm.torque, 0.18, 0.005);

  // The rotor stops a degree short of the joint's stops.
  Spec  stopped = reportSpec();
  stopped.limited = true; stopped.lower = -0.5; stopped.upper = 0.5;
  State at_stop;
  Arm   free_arm;
  for (int i = 0; i < 3000; ++i)
  {
    command(at_stop, 2.0, 0.0);
    free_arm.q = std::min(free_arm.q, 0.5);  // the joint's own stop
    free_arm.step(stopped, at_stop, kDt);
  }
  EXPECT_NEAR(at_stop.rotor_position, 0.5 - 3.14159265358979 / 180.0, 1e-9);

  // A command with a velocity is a ramp over the command period: its position is reached at
  // the period's end. One without a position keeps the position; no velocity is zero.
  State s;
  reset(s, 0.3);
  EXPECT_TRUE(s.started);
  EXPECT_DOUBLE_EQ(s.target_position, 0.3);
  command(s, std::nan(""), 0.7);
  EXPECT_DOUBLE_EQ(s.target_position, 0.3);
  EXPECT_DOUBLE_EQ(s.target_velocity, 0.7);
  command(s, 1.0, std::nan(""));
  EXPECT_DOUBLE_EQ(s.target_position, 1.0);
  EXPECT_DOUBLE_EQ(s.target_velocity, 0.0);

  EXPECT_GE(substeps(reportSpec(), 0.001), 4);
  EXPECT_LE(substeps(reportSpec(), 0.02), 400);
  EXPECT_GT(substeps(reportSpec(), 0.02), substeps(reportSpec(), 0.001));
}
