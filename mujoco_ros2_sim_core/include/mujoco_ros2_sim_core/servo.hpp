// The servo of a joint with gearbox friction and backlash: the Unity simulator's
// <servo_model> (ServoJointModel.cs, docs/Servo-Model-Guide.md there), with the same
// equations. Nothing in here knows MuJoCo or ROS.
//
//   <servo_model joint="arm_joint">                       under <robot>; SI units (rad, N m;
//     <motor inertia="2e-3" p_gain="20" d_gain="0.5"      m, N for a prismatic joint)
//            torque_limit="2.0"/>
//     <friction static="0.12" dynamic="0.08" stribeck_velocity="0.1" viscous="0.005"/>
//     <backlash width="0.0175" stiffness="20" damping="0.5"/>
//   </servo_model>
//
// A rotor (the motor seen from the gearbox's output) is kept beside the joint:
//   Jm dwm/dt = tau_servo - tau_f(wm) - tau_t
//   tau_servo = clip(Kp (q_cmd - qm) + Kd (w_cmd - wm), +-tau_max)
//   tau_f(w)  = [tau_c + (tau_s - tau_c) exp(-(w/w_s)^2)] sgn(w) + sigma_v w,  sticking by Karnopp
// and it turns the joint through a spring with a gap (width 2b):
//   delta = qm - ql,  d = delta - b tanh(delta/b),  s = tanh^2(delta/b)
//   tau_t = K d + D max(s, 0.1) (wm - wl)                     the torque on the joint
#pragma once

#include <limits>
#include <string>

namespace mujoco_sim
{
namespace servo
{

struct Spec
{
  std::string joint;  // URDF joint name
  // <motor>
  double p_gain{0.0};  // Kp [N m/rad]; without the attribute, the joint's <drive stiffness> as written
  double d_gain{0.0};  // Kd [N m s/rad]; without it, <drive damping>
  double torque_limit{std::numeric_limits<double>::infinity()};  // without it, <limit effort>
  double inertia{2e-3};  // Jm [kg m^2]
  // <friction>
  double static_friction{0.0}, dynamic_friction{0.0};  // tau_s, tau_c [N m]
  double stribeck_velocity{0.1};                       // w_s [rad/s]
  double viscous{0.0};                                 // sigma_v [N m s/rad]
  // <backlash>
  double backlash_width{0.0};  // 2b [rad]
  double stiffness{20.0};      // K [N m/rad]
  double damping{0.5};         // D [N m s/rad]
  // The joint's stops: the rotor does not pass them (a real horn is stopped by the case).
  // A revolute joint's rotor stops one degree short of them, as in the Unity simulator.
  bool   limited{false}, prismatic{false};
  double lower{0.0}, upper{0.0};
  // A command that comes with a velocity is a point on a ramp: the position commanded is
  // reached at the end of this period, as a servo that gets its commands at that rate goes
  // from one to the next (the Unity simulator's physics frame, at which it takes them).
  double command_period{0.02};
  // What the joint gets of the transmission's spring and damper, as a multiple of what the
  // rotor gives: 1, action and reaction. The Unity simulator's player (measured on v1.6.0)
  // gives the joint 180/pi times as much: its ServoJointModel multiplies the drive's gains
  // by that to make up for a scaling that the player does not do. 57.29578 here reproduces
  // that build; it is not the model.
  double joint_side_scale{1.0};
};

struct State
{
  bool   started{false};  // false: the rotor is put where the joint is at the first step
  double rotor_position{0.0}, rotor_velocity{0.0};
  double target_position{0.0}, target_velocity{0.0};
  double command_age{0.0};  // how far into the command period [s]
  double deflection{0.0};   // delta at the end of the last step
  double torque{0.0};       // tau_t at the end of the last step
};

// What goes to the joint for the step to come. The torque on the joint is
//   drive - joint_side_scale K q - damping_now qdot
// with the joint's q and qdot as they are when the torque is taken: the spring and the
// damper are left to the physics, which keeps a stiff or strongly damped transmission
// steady (in MuJoCo an actuator with this bias; the damper is then integrated implicitly).
struct Output
{
  double drive{0.0};        // K (qm - b tanh(delta/b)) + damping_now wm
  double damping_now{0.0};  // D max(s, 0.1)
};

// tau_f of a rotor that moves at w.
double frictionTorque(const Spec &spec, double w);
// d(delta) and s(delta).
void deadZone(const Spec &spec, double delta, double &d, double &engaged);
// The steps the rotor is integrated in within a step of the physics of dt.
int substeps(const Spec &spec, double dt);

// The rotor where the joint is, at rest, commanded to stay.
void reset(State &state, double joint_position);
// A command: what is not given (NaN) stays as it was; no velocity is zero.
void command(State &state, double position, double velocity);
// The rotor over one step of the physics, the joint being at joint_position and moving at
// joint_velocity.
Output advance(const Spec &spec, State &state, double joint_position, double joint_velocity, double dt);

}  // namespace servo
}  // namespace mujoco_sim
