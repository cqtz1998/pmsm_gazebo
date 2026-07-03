/*
 * pmsm_plugin.cpp
 *
 * Gazebo ModelPlugin for IPMSM (Interior Permanent Magnet
 * Synchronous Motor) simulation.
 *
 * === Mathematical Model (d-q rotating reference frame) ===
 *
 * Voltage equations:
 *   vd = Rs·id + Ld·(did/dt) - ωe·Lq·iq
 *   vq = Rs·iq + Lq·(diq/dt) + ωe·(Ld·id + λpm)
 *
 * Solving for derivatives (state-space form):
 *   did/dt = (vd - Rs·id + ωe·Lq·iq) / Ld
 *   diq/dt = (vq - Rs·iq - ωe·(Ld·id + λpm)) / Lq
 *
 * Electromagnetic torque (IPMSM includes reluctance torque):
 *   Te = 1.5 · P · [λpm·iq + (Ld - Lq)·id·iq]
 *
 * Mechanical dynamics:
 *   J·(dωm/dt) = Te - Tl - B·ωm
 *   dθm/dt = ωm
 *   ωe = P·ωm
 *
 * === Numerical Integration ===
 * Uses 4th-order Runge-Kutta (RK4) for the electrical subsystem
 * to ensure numerical stability at typical simulation step sizes.
 */

#include "pmsm_plugin.h"
#include <sdf/sdf.hh>

namespace pmsm_gazebo {

// Register this plugin with Gazebo
GZ_REGISTER_MODEL_PLUGIN(PMSMPlugin)

// ============================================================
// Constructor / Destructor
// ============================================================
PMSMPlugin::PMSMPlugin()
  : id_(0.0)
  , iq_(0.0)
  , vd_cmd_(0.0)
  , vq_cmd_(0.0)
  , cmd_received_(false)
  , prev_omega_m_(0.0)
  , publish_interval_(0.0)
{
}

PMSMPlugin::~PMSMPlugin()
{
}

// ============================================================
// Load — called once when the model is spawned
// ============================================================
void PMSMPlugin::Load(gazebo::physics::ModelPtr model, sdf::ElementPtr sdf)
{
  ROS_INFO("[PMSM Plugin] Loading IPMSM motor plugin...");

  model_ = model;
  sdf_   = sdf;

  // --- Step 1: Load parameters from SDF ---
  loadParams(sdf);
  validateParams();

  // --- Step 2: Get the joint ---
  joint_ = model->GetJoint(params_.joint_name);
  if (!joint_)
  {
    ROS_ERROR("[PMSM Plugin] Joint '%s' not found in model '%s'!",
              params_.joint_name.c_str(), model->GetName().c_str());
    return;
  }

  // --- Step 3: Initialize ROS ---
  initRos();

  // --- Step 4: Initialize state ---
  state_.id       = 0.0;
  state_.iq       = 0.0;
  state_.vd       = 0.0;
  state_.vq       = 0.0;
  state_.omega_m  = 0.0;
  state_.omega_e  = 0.0;
  state_.theta_m  = 0.0;
  state_.theta_e  = params_.initial_rotor_angle;
  state_.torque   = 0.0;
  state_.speed_rpm = 0.0;

  id_ = 0.0;
  iq_ = 0.0;

  // Reset joint position to initial angle
  double init_mech_angle = params_.initial_rotor_angle / params_.pole_pairs;
  joint_->SetPosition(0, init_mech_angle);

  last_update_time_ = gazebo::common::Time::Zero;

  // --- Step 5: Connect to world update event ---
  update_connection_ = gazebo::event::Events::ConnectWorldUpdateBegin(
    std::bind(&PMSMPlugin::onUpdate, this, std::placeholders::_1));

  ROS_INFO("[PMSM Plugin] IPMSM plugin loaded successfully.");
  ROS_INFO("[PMSM Plugin]   Rs=%.4f Ω, Ld=%.4f mH, Lq=%.4f mH, λpm=%.4f Wb, P=%d",
           params_.Rs, params_.Ld * 1e3, params_.Lq * 1e3,
           params_.flux_linkage, params_.pole_pairs);
  ROS_INFO("[PMSM Plugin]   J=%.6f kg·m², B=%.4f N·m·s, Vdc=%.1f V",
           params_.J, params_.B, params_.Vdc);
  ROS_INFO("[PMSM Plugin]   Subscribing to: %s", params_.command_topic.c_str());
  ROS_INFO("[PMSM Plugin]   Publishing to:  %s", params_.state_topic.c_str());
}

// ============================================================
// Reset — called when simulation is reset
// ============================================================
void PMSMPlugin::Reset()
{
  id_  = 0.0;
  iq_  = 0.0;
  vd_cmd_ = 0.0;
  vq_cmd_ = 0.0;
  cmd_received_ = false;
  prev_omega_m_ = 0.0;

  state_.id      = 0.0;
  state_.iq      = 0.0;
  state_.vd      = 0.0;
  state_.vq      = 0.0;
  state_.omega_m = 0.0;
  state_.omega_e = 0.0;
  state_.theta_e = params_.initial_rotor_angle;
  state_.torque  = 0.0;
  state_.speed_rpm = 0.0;

  last_update_time_ = gazebo::common::Time::Zero;

  double init_mech_angle = params_.initial_rotor_angle / params_.pole_pairs;
  joint_->SetPosition(0, init_mech_angle);

  ROS_INFO("[PMSM Plugin] Reset to initial state.");
}

// ============================================================
// loadParams — extract parameters from SDF
// ============================================================
void PMSMPlugin::loadParams(sdf::ElementPtr sdf)
{
  // Helper lambda for safe double reading
  auto readDouble = [&](const std::string& tag, double default_val) -> double {
    if (sdf->HasElement(tag))
      return sdf->Get<double>(tag);
    ROS_WARN("[PMSM Plugin] SDF missing <%s>, using default: %.4f",
             tag.c_str(), default_val);
    return default_val;
  };

  auto readString = [&](const std::string& tag, const std::string& default_val) -> std::string {
    if (sdf->HasElement(tag))
      return sdf->Get<std::string>(tag);
    ROS_WARN("[PMSM Plugin] SDF missing <%s>, using default: %s",
             tag.c_str(), default_val.c_str());
    return default_val;
  };

  // --- Electrical parameters ---
  params_.Rs           = readDouble("Rs", 2.875);
  params_.Ld           = readDouble("Ld", 0.0085);
  params_.Lq           = readDouble("Lq", 0.0228);
  params_.flux_linkage = readDouble("fluxLinkage", 0.175);
  params_.pole_pairs   = static_cast<int>(readDouble("polePairs", 4.0));

  // --- Mechanical parameters ---
  params_.J = readDouble("rotorInertia", 0.0008);
  params_.B = readDouble("dampingCoeff", 0.001);

  // --- Limits ---
  params_.Vdc         = readDouble("Vdc", 300.0);
  params_.max_current = readDouble("maxCurrent", 20.0);

  // --- ROS interface ---
  params_.robot_namespace = readString("robotNamespace", "pmsm");
  params_.command_topic   = readString("commandTopic", "motor_cmd");
  params_.state_topic     = readString("stateTopic", "motor_state");
  params_.update_rate     = readDouble("updateRate", 10000.0);

  // --- Joint ---
  params_.joint_name          = readString("jointName", "rotor_joint");
  params_.initial_rotor_angle = readDouble("initialRotorAngle", 0.0);
}

// ============================================================
// validateParams — sanity check on parameter values
// ============================================================
void PMSMPlugin::validateParams()
{
  if (params_.Rs <= 0.0)
    ROS_WARN("[PMSM Plugin] Rs=%f should be positive!", params_.Rs);
  if (params_.Ld <= 0.0)
    ROS_WARN("[PMSM Plugin] Ld=%f should be positive!", params_.Ld);
  if (params_.Lq <= 0.0)
    ROS_WARN("[PMSM Plugin] Lq=%f should be positive!", params_.Lq);
  if (params_.flux_linkage <= 0.0)
    ROS_WARN("[PMSM Plugin] flux_linkage=%f should be positive!", params_.flux_linkage);
  if (params_.pole_pairs < 1)
    ROS_WARN("[PMSM Plugin] pole_pairs=%d should be >= 1!", params_.pole_pairs);
  if (params_.J <= 0.0)
    ROS_WARN("[PMSM Plugin] J=%f should be positive!", params_.J);

  // IPMSM check: Ld should be < Lq for IPMSM
  if (params_.Ld > params_.Lq)
    ROS_WARN("[PMSM Plugin] Ld (%f) > Lq (%f) — this is unusual for IPMSM. "
             "SPMSM typically has Ld ≈ Lq.", params_.Ld, params_.Lq);
  else
    ROS_INFO("[PMSM Plugin] Ld < Lq confirmed — IPMSM with reluctance torque.");

  // Publish interval
  publish_interval_ = 1.0 / params_.update_rate;
}

// ============================================================
// initRos — set up ROS node, subscriber, publisher
// ============================================================
void PMSMPlugin::initRos()
{
  // Check if ROS is initialized; if not, initialize it
  if (!ros::isInitialized())
  {
    int argc = 0;
    char** argv = nullptr;
    ros::init(argc, argv, "pmsm_gazebo_plugin",
              ros::init_options::NoSigintHandler);
  }

  ros_node_.reset(new ros::NodeHandle(params_.robot_namespace));

  // Subscriber: receive vd/vq commands
  cmd_sub_ = ros_node_->subscribe<std_msgs::Float64MultiArray>(
    params_.command_topic, 10,
    &PMSMPlugin::commandCallback, this);

  // Publisher: motor state
  state_pub_ = ros_node_->advertise<std_msgs::Float64MultiArray>(
    params_.state_topic, 10);

  ROS_INFO("[PMSM Plugin] ROS interfaces initialized in namespace '%s'.",
           params_.robot_namespace.c_str());
}

// ============================================================
// onUpdate — main simulation update loop
// ============================================================
void PMSMPlugin::onUpdate(const gazebo::common::UpdateInfo& info)
{
  // --- Guard: skip if no joint or first call ---
  if (!joint_)
    return;

  gazebo::common::Time sim_time = info.simTime;

  // Compute delta time since last update
  double dt = (sim_time - last_update_time_).Double();

  // Skip zero / negative dt (first call or reset)
  if (dt <= 0.0)
  {
    last_update_time_ = sim_time;
    return;
  }

  // Clamp dt to avoid huge steps after pause
  if (dt > 0.01)
  {
    ROS_WARN_THROTTLE(1.0, "[PMSM Plugin] Large dt=%.4f s, clamping to 1ms", dt);
    dt = 0.001;
  }

  // --- 1. Read mechanical state from Gazebo joint ---
  double theta_m = joint_->Position(0);          // Mechanical angle [rad]
  double omega_m = joint_->GetVelocity(0);       // Mechanical speed [rad/s]

  // --- 2. Compute electrical angle and speed ---
  int    P       = params_.pole_pairs;
  double theta_e = wrapAngle(static_cast<double>(P) * theta_m);
  double omega_e = static_cast<double>(P) * omega_m;

  // --- 3. Get latest voltage command (thread-safe) ---
  double vd, vq;
  {
    std::lock_guard<std::mutex> lock(cmd_mutex_);
    vd = vd_cmd_;
    vq = vq_cmd_;
  }

  // Clamp voltages to DC bus limit
  clampVoltages(vd, vq);

  // --- 4. Solve electrical dynamics with RK4 ---
  rk4Step(dt, omega_e, vd, vq);

  // --- 5. Compute electromagnetic torque ---
  double Te = computeTorque(id_, iq_);

  // --- 6. Apply torque to Gazebo joint ---
  // Gazebo's SetForce on a revolute joint applies a generalized force
  // (torque, in N·m) along the joint axis.
  // The mechanical ODE (J·dω/dt = Te - Tl - B·ω) is handled by
  // Gazebo's physics engine using the joint's inertia and damping.
  // We apply ONLY the electromagnetic torque here.
  // Gazebo adds: inertial forces, damping, and any external loads.
  joint_->SetForce(0, Te);

  // --- 7. Update internal state for publishing ---
  state_.id        = id_;
  state_.iq        = iq_;
  state_.vd        = vd;
  state_.vq        = vq;
  state_.omega_m   = omega_m;
  state_.omega_e   = omega_e;
  state_.theta_m   = theta_m;
  state_.theta_e   = theta_e;
  state_.torque    = Te;
  state_.speed_rpm = omega_m * 60.0 / (2.0 * M_PI);

  prev_omega_m_ = omega_m;
  last_update_time_ = sim_time;

  // --- 8. Publish state at configured rate ---
  publishState(sim_time);

  // --- 9. Spin ROS callbacks (non-blocking) ---
  ros::spinOnce();
}

// ============================================================
// electricalDerivatives — IPMSM d-q axis state equations
// ============================================================
void PMSMPlugin::electricalDerivatives(
    double id, double iq, double omega_e,
    double vd, double vq,
    double& did_dt, double& diq_dt)
{
  // Voltage equations:
  //   vd = Rs·id + Ld·did/dt - ωe·Lq·iq
  //   vq = Rs·iq + Lq·diq/dt + ωe·(Ld·id + λpm)
  //
  // Rearranged for derivatives:
  //   did/dt = (vd - Rs·id + ωe·Lq·iq) / Ld
  //   diq/dt = (vq - Rs·iq - ωe·Ld·id - ωe·λpm) / Lq

  double Rs   = params_.Rs;
  double Ld   = params_.Ld;
  double Lq   = params_.Lq;
  double lmda = params_.flux_linkage;  // λpm

  double back_emf_d = omega_e * Lq * iq;              // Speed EMF on d-axis
  double back_emf_q = omega_e * (Ld * id + lmda);     // Speed EMF on q-axis

  did_dt = (vd - Rs * id + back_emf_d) / Ld;
  diq_dt = (vq - Rs * iq - back_emf_q) / Lq;
}

// ============================================================
// rk4Step — 4th-order Runge-Kutta integration
// ============================================================
void PMSMPlugin::rk4Step(double dt, double omega_e, double vd, double vq)
{
  // State vector: [id, iq]
  // Derivative function: f(id, iq) = [did/dt, diq/dt]

  auto f = [&](double id, double iq) -> std::pair<double, double> {
    double did_dt, diq_dt;
    electricalDerivatives(id, iq, omega_e, vd, vq, did_dt, diq_dt);
    return {did_dt, diq_dt};
  };

  // RK4 coefficients
  double k1_id, k1_iq;
  auto k1 = f(id_, iq_);
  k1_id = k1.first;
  k1_iq = k1.second;

  double k2_id, k2_iq;
  auto k2 = f(id_ + 0.5 * dt * k1_id, iq_ + 0.5 * dt * k1_iq);
  k2_id = k2.first;
  k2_iq = k2.second;

  double k3_id, k3_iq;
  auto k3 = f(id_ + 0.5 * dt * k2_id, iq_ + 0.5 * dt * k2_iq);
  k3_id = k3.first;
  k3_iq = k3.second;

  double k4_id, k4_iq;
  auto k4 = f(id_ + dt * k3_id, iq_ + dt * k3_iq);
  k4_id = k4.first;
  k4_iq = k4.second;

  // Update state
  id_ += (dt / 6.0) * (k1_id + 2.0 * k2_id + 2.0 * k3_id + k4_id);
  iq_ += (dt / 6.0) * (k1_iq + 2.0 * k2_iq + 2.0 * k3_iq + k4_iq);

  // --- Current limiting (soft clamping) ---
  double I_max = params_.max_current;
  double I_mag = std::sqrt(id_ * id_ + iq_ * iq_);
  if (I_mag > I_max)
  {
    double scale = I_max / I_mag;
    id_ *= scale;
    iq_ *= scale;
  }
}

// ============================================================
// computeTorque — IPMSM electromagnetic torque
// ============================================================
double PMSMPlugin::computeTorque(double id, double iq)
{
  // Te = 1.5 * P * [λpm * iq + (Ld - Lq) * id * iq]
  //
  // Term 1: 1.5 * P * λpm * iq          → PM torque (alignment torque)
  // Term 2: 1.5 * P * (Ld - Lq) * id * iq → Reluctance torque
  //
  // For IPMSM, typically Ld < Lq, so (Ld - Lq) < 0.
  // To produce positive reluctance torque, id should be negative
  // (field-weakening region or MTPA control).

  double P    = static_cast<double>(params_.pole_pairs);
  double lmda = params_.flux_linkage;
  double Ld   = params_.Ld;
  double Lq   = params_.Lq;

  double pm_torque       = lmda * iq;
  double reluctance_torque = (Ld - Lq) * id * iq;

  double Te = 1.5 * P * (pm_torque + reluctance_torque);

  return Te;
}

// ============================================================
// clampVoltages — limit vd/vq to DC bus voltage
// ============================================================
void PMSMPlugin::clampVoltages(double& vd, double& vq)
{
  double Vdc = params_.Vdc;

  // The maximum phase voltage magnitude in d-q frame is Vdc/sqrt(3)
  // for space-vector modulation. For safety, we use a slightly
  // conservative limit.
  double V_max = Vdc / 1.732;  // Vdc / sqrt(3)

  double V_mag = std::sqrt(vd * vd + vq * vq);
  if (V_mag > V_max)
  {
    double scale = V_max / V_mag;
    vd *= scale;
    vq *= scale;
  }

  // Also apply hard per-axis limits
  if (vd >  Vdc) vd =  Vdc;
  if (vd < -Vdc) vd = -Vdc;
  if (vq >  Vdc) vq =  Vdc;
  if (vq < -Vdc) vq = -Vdc;
}

// ============================================================
// commandCallback — receive vd/vq command from ROS
// ============================================================
void PMSMPlugin::commandCallback(
    const std_msgs::Float64MultiArray::ConstPtr& msg)
{
  std::lock_guard<std::mutex> lock(cmd_mutex_);

  if (msg->data.size() >= 2)
  {
    vd_cmd_ = msg->data[0];
    vq_cmd_ = msg->data[1];
    cmd_received_ = true;
  }
  else
  {
    ROS_WARN_THROTTLE(1.0,
      "[PMSM Plugin] motor_cmd expects [vd, vq] (2 elements), got %zu",
      msg->data.size());
  }
}

// ============================================================
// publishState — publish motor state to ROS topic
// ============================================================
void PMSMPlugin::publishState(const gazebo::common::Time& sim_time)
{
  if (state_pub_.getNumSubscribers() == 0)
    return;

  // Throttle to configured rate
  ros::Time now = ros::Time::now();
  if (!last_publish_time_.isZero() &&
      (now - last_publish_time_).toSec() < publish_interval_)
    return;
  last_publish_time_ = now;

  std_msgs::Float64MultiArray msg;
  msg.layout.dim.push_back(std_msgs::MultiArrayDimension());
  msg.layout.dim[0].size   = 10;
  msg.layout.dim[0].stride = 10;
  msg.layout.dim[0].label  = "motor_state";

  // Data layout:
  // [0] id        — d-axis current [A]
  // [1] iq        — q-axis current [A]
  // [2] vd        — d-axis voltage command [V]
  // [3] vq        — q-axis voltage command [V]
  // [4] omega_m   — mechanical speed [rad/s]
  // [5] omega_e   — electrical speed [rad/s]
  // [6] theta_m   — mechanical angle [rad]
  // [7] theta_e   — electrical angle [rad]
  // [8] torque    — electromagnetic torque [N·m]
  // [9] speed_rpm — rotor speed [RPM]
  msg.data.resize(10);
  msg.data[0] = state_.id;
  msg.data[1] = state_.iq;
  msg.data[2] = state_.vd;
  msg.data[3] = state_.vq;
  msg.data[4] = state_.omega_m;
  msg.data[5] = state_.omega_e;
  msg.data[6] = state_.theta_m;
  msg.data[7] = state_.theta_e;
  msg.data[8] = state_.torque;
  msg.data[9] = state_.speed_rpm;

  state_pub_.publish(msg);
}

// ============================================================
// wrapAngle — wrap angle to (-π, π]
// ============================================================
double PMSMPlugin::wrapAngle(double angle)
{
  angle = std::fmod(angle, 2.0 * M_PI);
  if (angle > M_PI)
    angle -= 2.0 * M_PI;
  else if (angle <= -M_PI)
    angle += 2.0 * M_PI;
  return angle;
}

} // namespace pmsm_gazebo
