/*
 * pmsm_plugin.h
 *
 * Gazebo ModelPlugin for Interior Permanent Magnet Synchronous Motor (IPMSM).
 *
 * Simulates the full d-q axis electrical dynamics and applies
 * the resulting electromagnetic torque to a Gazebo revolute joint.
 *
 * Control mode: Voltage control (direct vd, vq command).
 *
 * Reference frames:
 *   - abc: 3-phase stator frame
 *   - αβ:  stationary 2-phase frame (Clarke transform)
 *   - dq:  rotating 2-phase frame (Park transform, aligned to rotor flux)
 */

#ifndef PMSM_PLUGIN_H
#define PMSM_PLUGIN_H

#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/common/Time.hh>
#include <gazebo/common/Events.hh>

#include <ros/ros.h>
#include <std_msgs/Float64MultiArray.h>

#include <string>
#include <mutex>
#include <cmath>

namespace pmsm_gazebo {

// ============================================================
// Motor Parameters
// ============================================================
struct MotorParams
{
  // Electrical
  double Rs;             // Stator resistance [Ohm]
  double Ld;             // d-axis inductance [H]
  double Lq;             // q-axis inductance [H]
  double flux_linkage;   // PM flux linkage λpm [Wb]
  int    pole_pairs;     // Number of pole pairs P

  // Mechanical
  double J;              // Rotor inertia [kg·m²]
  double B;              // Viscous damping [N·m·s/rad]

  // Limits
  double Vdc;            // DC bus voltage [V]
  double max_current;    // Max phase current [A]

  // Control
  std::string robot_namespace;
  std::string command_topic;
  std::string state_topic;
  double      update_rate;

  // Joint
  std::string joint_name;
  double      initial_rotor_angle;  // [rad] electrical
};

// ============================================================
// Motor State (published to ROS)
// ============================================================
struct MotorState
{
  double id;        // d-axis current [A]
  double iq;        // q-axis current [A]
  double vd;        // d-axis voltage command [V]
  double vq;        // q-axis voltage command [V]
  double omega_m;   // Mechanical angular velocity [rad/s]
  double omega_e;   // Electrical angular velocity [rad/s]
  double theta_m;   // Mechanical rotor angle [rad]
  double theta_e;   // Electrical rotor angle [rad]
  double torque;    // Electromagnetic torque [N·m]
  double speed_rpm; // Speed [RPM]
};

// ============================================================
// PMSM Plugin Class
// ============================================================
class PMSMPlugin : public gazebo::ModelPlugin
{
public:
  PMSMPlugin();
  virtual ~PMSMPlugin();

  // Gazebo ModelPlugin interface
  virtual void Load(gazebo::physics::ModelPtr model, sdf::ElementPtr sdf) override;
  virtual void Reset() override;

private:
  // --- Initialization ---
  void loadParams(sdf::ElementPtr sdf);
  void initRos();
  void validateParams();

  // --- Main simulation update ---
  void onUpdate(const gazebo::common::UpdateInfo& info);

  // --- IPMSM electrical dynamics (d-q frame) ---
  // Computes [did/dt, diq/dt] given current state and voltages
  void electricalDerivatives(double id, double iq, double omega_e,
                             double vd, double vq,
                             double& did_dt, double& diq_dt);

  // --- RK4 ODE Solver Step ---
  void rk4Step(double dt, double omega_e, double vd, double vq);

  // --- Torque computation ---
  double computeTorque(double id, double iq);

  // --- Voltage clamping ---
  void clampVoltages(double& vd, double& vq);

  // --- ROS callbacks ---
  void commandCallback(const std_msgs::Float64MultiArray::ConstPtr& msg);

  // --- Publish motor state ---
  void publishState(const gazebo::common::Time& sim_time);

  // --- Transform helpers ---
  double wrapAngle(double angle);

  // ========================================================
  // Member Variables
  // ========================================================

  // Gazebo
  gazebo::physics::ModelPtr  model_;
  gazebo::physics::JointPtr  joint_;
  gazebo::event::ConnectionPtr update_connection_;
  sdf::ElementPtr            sdf_;

  // ROS
  std::unique_ptr<ros::NodeHandle> ros_node_;
  ros::Subscriber                 cmd_sub_;
  ros::Publisher                  state_pub_;
  ros::Time                       last_publish_time_;

  // Parameters & State
  MotorParams params_;
  MotorState  state_;

  // Internal electrical state (d-q currents, updated by RK4)
  double id_;    // d-axis current [A]
  double iq_;    // q-axis current [A]

  // Command voltage (latest received from ROS)
  double vd_cmd_;
  double vq_cmd_;
  bool   cmd_received_;

  // Previous mechanical state (for damping)
  double prev_omega_m_;

  // Mutex for thread-safe command updates
  std::mutex cmd_mutex_;

  // Timing
  gazebo::common::Time last_update_time_;
  double               publish_interval_;
};

} // namespace pmsm_gazebo

#endif // PMSM_PLUGIN_H
