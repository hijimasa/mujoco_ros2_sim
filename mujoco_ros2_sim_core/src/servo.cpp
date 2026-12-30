// See servo.hpp. The order of the operations is that of the Unity simulator's
// ServoJointModel.FixedUpdate, so that the two can be compared number by number.
#include "mujoco_ros2_sim_core/servo.hpp"

#include <algorithm>
#include <cmath>

namespace mujoco_sim
{
namespace servo
{
namespace
{

double sign(double x) { return x > 0.0 ? 1.0 : (x < 0.0 ? -1.0 : 0.0); }

}  // namespace

double frictionTorque(const Spec &spec, double w)
{
  const double x         = spec.stribeck_velocity > 1e-9 ? w / spec.stribeck_velocity : 0.0;
  const double magnitude = spec.dynamic_friction + (spec.static_friction - spec.dynamic_friction) * std::exp(-x * x);
  return sign(w) * magnitude + spec.viscous * w;
}

void deadZone(const Spec &spec, double delta, double &d, double &engaged)
{
  const double b = 0.5 * spec.backlash_width;
  if (b > 1e-9)
  {
    const double t = std::tanh(delta / b);
    d              = delta - b * t;
    engaged        = t * t;
  }
  else
  {
    d       = delta;
    engaged = 1.0;
  }
}

int substeps(const Spec &spec, double dt)
{
  // Semi-implicit Euler wants w0 h well under 1; w0 is the highest frequency the rotor sees
  // (the servo's gain and the transmission's spring together).
  const double inertia = std::max(spec.inertia, 1e-9);
  int          n       = static_cast<int>(std::ceil(2.0 * std::sqrt((spec.p_gain + spec.stiffness) / inertia) * dt));
  // The band in which the rotor sticks is tau_s h / Jm: under a quarter of the Stribeck
  // velocity, so that slow sliding near the knee is not forced into stick and slip.
  if (spec.static_friction > 0.0)
  {
    const double band = 0.25 * std::max(spec.stribeck_velocity, 1e-3);
    n                 = std::max(n, static_cast<int>(std::ceil(dt * spec.static_friction / (inertia * band))));
  }
  return std::min(std::max(n, 4), 400);
}

void reset(State &state, double joint_position)
{
  state                 = State();
  state.started         = true;
  state.rotor_position  = joint_position;
  state.target_position = joint_position;
}

void command(State &state, double position, double velocity)
{
  if (std::isfinite(position))
  {
    state.target_position = position;
  }
  state.target_velocity = std::isfinite(velocity) ? velocity : 0.0;
  state.command_age     = 0.0;
}

Output advance(const Spec &spec, State &state, double joint_position, double joint_velocity, double dt)
{
  if (!state.started)
  {
    reset(state, joint_position);
  }
  // What the joint gets over this step: the spring between the rotor and the joint as they
  // are now, both at the step's start. (Taking the rotor at the step's end against the joint
  // at its start, as the Unity simulator's drive target does, stretches the spring by a
  // step of their common travel: K w dt of torque along the motion, which the Unity
  // simulator's implicit drive takes out again and MuJoCo's explicit bias does not. At
  // 1 kHz and K = 50 N m/rad that is 0.25 N m for a joint swinging at 5 rad/s, and a swing
  // grows instead of dying.)
  Output out;
  {
    double d, engaged;
    deadZone(spec, state.rotor_position - joint_position, d, engaged);
    out.damping_now = spec.joint_side_scale * spec.damping * std::max(engaged, 0.1);
    // K (ql + d) = K (qm - b tanh(delta/b)): the anchor of the spring.
    out.drive = spec.joint_side_scale * spec.stiffness * (joint_position + d) + out.damping_now * state.rotor_velocity;
  }

  const double inertia = std::max(spec.inertia, 1e-9);
  const int    n       = substeps(spec, dt);
  const double h       = dt / n;
  for (int i = 0; i < n; ++i)
  {
    // The command on its ramp: the position is reached at the end of the command period.
    const double into    = std::fmod(state.command_age + h * i, spec.command_period);
    const double wanted  = state.target_position - state.target_velocity * (spec.command_period - into);
    double       t_servo = spec.p_gain * (wanted - state.rotor_position) +
                           spec.d_gain * (state.target_velocity - state.rotor_velocity);
    t_servo              = std::min(std::max(t_servo, -spec.torque_limit), spec.torque_limit);

    // The joint goes on moving while the rotor is stepped: the rotor meets it where it is by
    // then, so that the two feel the same spring. (The Unity simulator holds the joint still
    // here, because its joint velocity is a step old; MuJoCo's is the velocity now.)
    const double joint_now = joint_position + joint_velocity * h * i;
    double d, engaged;
    deadZone(spec, state.rotor_position - joint_now, d, engaged);
    const double t_transmission =
        spec.stiffness * d + spec.damping * std::max(engaged, 0.1) * (state.rotor_velocity - joint_velocity);
    const double t_net = t_servo - t_transmission;

    // Karnopp: within the band the rotor stands still until the torque on it is more than
    // the friction can hold.
    const double band = std::max(1e-4, spec.static_friction / inertia * h);
    if (std::fabs(state.rotor_velocity) < band && std::fabs(t_net) <= spec.static_friction)
    {
      state.rotor_velocity = 0.0;
      continue;
    }
    const double t_friction = std::fabs(state.rotor_velocity) < band ? sign(t_net) * spec.static_friction  // breaking away
                                                                     : frictionTorque(spec, state.rotor_velocity);
    state.rotor_velocity += h * (t_net - t_friction) / inertia;
    state.rotor_position += h * state.rotor_velocity;
  }
  state.command_age = std::fmod(state.command_age + dt, spec.command_period);

  if (spec.limited)
  {
    const double margin = spec.prismatic ? 0.0 : 3.14159265358979323846 / 180.0;
    const double low = spec.lower + margin, high = spec.upper - margin;
    if (low <= high && state.rotor_position < low)
    {
      state.rotor_position = low;
      state.rotor_velocity = std::max(state.rotor_velocity, 0.0);
    }
    else if (low <= high && state.rotor_position > high)
    {
      state.rotor_position = high;
      state.rotor_velocity = std::min(state.rotor_velocity, 0.0);
    }
  }

  // For the record: where the step leaves the two.
  double d, engaged;
  state.deflection = state.rotor_position - (joint_position + joint_velocity * dt);
  deadZone(spec, state.deflection, d, engaged);
  state.torque = spec.stiffness * d + spec.damping * std::max(engaged, 0.1) * (state.rotor_velocity - joint_velocity);
  return out;
}

}  // namespace servo
}  // namespace mujoco_sim
