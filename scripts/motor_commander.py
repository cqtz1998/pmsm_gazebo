#!/usr/bin/env python3
"""
motor_commander.py — Test control script for IPMSM Gazebo simulation.

Sends d-q axis voltage commands to the motor and displays the motor state.

Usage:
  # Send constant vd=0, vq=10V
  python motor_commander.py --vd 0.0 --vq 10.0

  # Send voltage ramp from 0 to 50V over 5 seconds
  python motor_commander.py --ramp --vq-max 50.0 --ramp-time 5.0

  # Interactive mode
  python motor_commander.py --interactive

  # Specify namespace
  python motor_commander.py --ns pmsm --vd 0 --vq 20

Command Topics:
  Publishes to:  /<ns>/motor_cmd   (Float64MultiArray: [vd, vq])
  Subscribes to: /<ns>/motor_state (Float64MultiArray)

State Layout (index):
  [0] id        — d-axis current [A]
  [1] iq        — q-axis current [A]
  [2] vd        — d-axis voltage [V]
  [3] vq        — q-axis voltage [V]
  [4] omega_m   — mechanical speed [rad/s]
  [5] omega_e   — electrical speed [rad/s]
  [6] theta_m   — mechanical angle [rad]
  [7] theta_e   — electrical angle [rad]
  [8] torque    — electromagnetic torque [N·m]
  [9] speed_rpm — rotor speed [RPM]
"""

import rospy
import argparse
import sys
import time
import threading
import math

from std_msgs.msg import Float64MultiArray


class MotorCommander:
    """Send voltage commands to IPMSM and monitor state."""

    def __init__(self, namespace="pmsm", vd=0.0, vq=0.0, rate=100):
        self.namespace = namespace
        self.vd = vd
        self.vq = vq
        self.rate = rate

        self.state = None
        self.lock = threading.Lock()

        # Publisher: command topic
        cmd_topic = f"/{namespace}/motor_cmd"
        self.cmd_pub = rospy.Publisher(cmd_topic, Float64MultiArray, queue_size=10)
        rospy.loginfo(f"Publishing commands to: {cmd_topic}")

        # Subscriber: state topic
        state_topic = f"/{namespace}/motor_state"
        self.state_sub = rospy.Subscriber(
            state_topic, Float64MultiArray, self._state_callback)
        rospy.loginfo(f"Subscribing to state: {state_topic}")

        # Wait for publisher to connect
        rospy.sleep(0.5)

    def _state_callback(self, msg):
        """Store latest motor state."""
        with self.lock:
            self.state = msg.data

    def send_command(self, vd=None, vq=None):
        """Send a single vd/vq command."""
        if vd is not None:
            self.vd = vd
        if vq is not None:
            self.vq = vq

        msg = Float64MultiArray()
        msg.data = [self.vd, self.vq]
        self.cmd_pub.publish(msg)

    def print_state(self):
        """Print current motor state."""
        with self.lock:
            if self.state is None:
                return
            s = self.state

        rospy.loginfo(
            "\r[Motor] vd=%(vd)+7.2f V | vq=%(vq)+7.2f V | "
            "id=%(id)+7.3f A | iq=%(iq)+7.3f A | "
            "Te=%(te)+7.3f Nm | ωm=%(wm)+8.2f rad/s | "
            "%(rpm)+8.1f RPM" %
            {
                'vd':  s[2], 'vq':  s[3],
                'id':  s[0], 'iq':  s[1],
                'te':  s[8], 'wm':  s[4], 'rpm': s[9],
            }
        )

    def run_constant(self, duration=None):
        """Run with constant vd/vq command."""
        rospy.loginfo(f"Starting constant mode: vd={self.vd}V, vq={self.vq}V")
        rate = rospy.Rate(self.rate)

        start_time = time.time()
        try:
            while not rospy.is_shutdown():
                self.send_command()
                self.print_state()
                rate.sleep()

                if duration and (time.time() - start_time) > duration:
                    break
        except KeyboardInterrupt:
            pass
        finally:
            # Send zero command on exit
            self.send_command(0.0, 0.0)
            rospy.loginfo("Motor stopped.")

    def run_ramp(self, vq_max=50.0, ramp_time=5.0, hold_time=3.0):
        """Run voltage ramp from 0 to vq_max."""
        rospy.loginfo(f"Starting ramp mode: 0 → {vq_max}V over {ramp_time}s")
        rate = rospy.Rate(self.rate)

        start_time = time.time()
        try:
            while not rospy.is_shutdown():
                elapsed = time.time() - start_time

                if elapsed < ramp_time:
                    # Ramp up
                    vq = (elapsed / ramp_time) * vq_max
                elif elapsed < ramp_time + hold_time:
                    # Hold
                    vq = vq_max
                else:
                    break

                self.send_command(0.0, vq)
                self.print_state()
                rate.sleep()
        except KeyboardInterrupt:
            pass
        finally:
            self.send_command(0.0, 0.0)
            rospy.loginfo("Ramp complete, motor stopped.")

    def run_interactive(self):
        """Interactive control mode."""
        print("\n" + "=" * 60)
        print("  IPMSM Motor Interactive Control")
        print("=" * 60)
        print("  Commands:")
        print("    vd <value>   — Set d-axis voltage [V]")
        print("    vq <value>   — Set q-axis voltage [V]")
        print("    stop / 0     — Set both to zero")
        print("    state / s    — Print current state")
        print("    quit / q     — Exit")
        print("=" * 60 + "\n")

        rate = rospy.Rate(self.rate)

        def input_thread():
            while not rospy.is_shutdown():
                try:
                    cmd = sys.stdin.readline().strip().lower()
                    if not cmd:
                        continue

                    parts = cmd.split()
                    if parts[0] in ('q', 'quit', 'exit'):
                        rospy.signal_shutdown("User quit")
                        return
                    elif parts[0] in ('stop', '0'):
                        self.send_command(0.0, 0.0)
                        print(f"  → vd=0, vq=0")
                    elif parts[0] == 'vd' and len(parts) > 1:
                        self.vd = float(parts[1])
                        self.send_command()
                        print(f"  → vd={self.vd}")
                    elif parts[0] == 'vq' and len(parts) > 1:
                        self.vq = float(parts[1])
                        self.send_command()
                        print(f"  → vq={self.vq}")
                    elif parts[0] in ('s', 'state'):
                        self.print_state()
                    elif parts[0] == 'help':
                        print("  vd <v> | vq <v> | stop | state | quit")
                    else:
                        print(f"  Unknown: '{cmd}'. Type 'help' for commands.")
                except (EOFError, ValueError) as e:
                    pass

        # Start input thread
        t = threading.Thread(target=input_thread, daemon=True)
        t.start()

        try:
            while not rospy.is_shutdown():
                self.send_command()
                rate.sleep()
        except KeyboardInterrupt:
            pass
        finally:
            self.send_command(0.0, 0.0)
            print("\nMotor stopped.")


# ================================================================
# Main
# ================================================================
def main():
    parser = argparse.ArgumentParser(
        description="IPMSM Motor Commander — send vd/vq commands to Gazebo simulation.")
    parser.add_argument("--ns", default="pmsm",
                        help="ROS namespace (default: pmsm)")
    parser.add_argument("--vd", type=float, default=0.0,
                        help="d-axis voltage [V] (default: 0)")
    parser.add_argument("--vq", type=float, default=0.0,
                        help="q-axis voltage [V] (default: 0)")
    parser.add_argument("--duration", type=float, default=None,
                        help="Run for N seconds (default: run until Ctrl+C)")
    parser.add_argument("--rate", type=int, default=100,
                        help="Command publish rate [Hz] (default: 100)")
    parser.add_argument("--ramp", action="store_true",
                        help="Run voltage ramp mode")
    parser.add_argument("--vq-max", type=float, default=50.0,
                        help="Max vq for ramp [V] (default: 50)")
    parser.add_argument("--ramp-time", type=float, default=5.0,
                        help="Ramp duration [s] (default: 5)")
    parser.add_argument("--interactive", "-i", action="store_true",
                        help="Interactive control mode")
    args = parser.parse_args()

    rospy.init_node("motor_commander", anonymous=True)

    commander = MotorCommander(
        namespace=args.ns,
        vd=args.vd,
        vq=args.vq,
        rate=args.rate,
    )

    if args.interactive:
        commander.run_interactive()
    elif args.ramp:
        commander.run_ramp(
            vq_max=args.vq_max,
            ramp_time=args.ramp_time,
        )
    else:
        commander.run_constant(duration=args.duration)


if __name__ == "__main__":
    main()
