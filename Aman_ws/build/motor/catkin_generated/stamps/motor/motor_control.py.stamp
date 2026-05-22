#!/usr/bin/env python2
# -*- coding: utf-8 -*-
"""
IMU Straight-Line PID Controller
---------------------------------
Subscribes to motion-detector Twist commands (topics.MOTOR_TOPIC) and uses
the commanded linear.x as the base drive speed.  The PID corrects heading
drift via the IMU while honouring whatever speed (including 0 or negative)
the ML node has dictated.

State mapping from motion_detector.py:
    CLEAR   -> linear.x =  0.15  (cruise)
    CAUTION -> linear.x =  0.05  (slow)
    STOP    -> linear.x =  0.00  (halt)  then backup phase:
    BACKUP  -> linear.x = -0.08  (reverse, no heading correction applied)
"""
#!/usr/bin/env python2
import sys
import os

# motor_control.py is in /motor/src/. Go up 3 levels to get to workspace 'src/'
workspace_src = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sensors_package = os.path.join(workspace_src, 'sensors')
import rospy
from sense_lib.imu_driver import mpu6050
import rospy
from sensor_msgs.msg import Imu
from geometry_msgs.msg import Twist
from sense_lib import topics
from motor_lib.motorDriver import DaguWheelsDriver


class IMUStraightLinePID:
    def __init__(self):
        rospy.init_node("imu_pid_controller", anonymous=False)
        rospy.loginfo("[PID] Initializing IMU Heading-Hold PID Controller...")


        self.motor = DaguWheelsDriver()

        # --- PID TUNING PARAMETERS ---
        self.Kp = 1.9
        self.Ki = 0.38
        self.Kd = 0.20

        # Maximum fraction of base_speed the correction is allowed to consume.
        # At 0.8 the correction can slow one wheel to 20% of base but never
        # reverse it, which avoids wheel-fighting at low speeds (0.05 / 0.15).
        self.max_correction_fraction = 0.8

        # --- PID STATE ---
        self.target_heading  = 0.0
        self.current_heading = 0.0
        self.integral_error  = 0.0
        self.last_error      = 0.0
        self.last_time       = rospy.get_time()

        # --- MOTION COMMAND STATE (set by motion detector) ---
        # base_speed > 0  : drive forward at this speed (PID heading correction active)
        # base_speed == 0 : halt (PID correction paused)
        # base_speed < 0  : reverse / backup (PID correction disabled, go straight back)
        self.base_speed = 0.0
        self.is_moving  = False

        # --- SUBSCRIPTIONS ---
        self.cmd_sub = rospy.Subscriber(
            '/motor/cmd', Twist,
            self.cmd_callback, queue_size=5
        )
        self.imu_sub = rospy.Subscriber(
            '/sensor/imu', Imu,
            self.imu_callback, queue_size=10
        )

        rospy.on_shutdown(self.cleanup)
        rospy.loginfo("[PID] Ready. Waiting for motion-detector commands...")
        rospy.spin()

    # ------------------------------------------------------------------
    # CMD CALLBACK — fired every time motion_detector publishes a Twist
    # ------------------------------------------------------------------
    def cmd_callback(self, msg):
        """
        Interpret the Twist from motion_detector:
          linear.x > 0  -> forward motion, allow PID to run
          linear.x == 0 -> full stop, freeze PID state
          linear.x < 0  -> backup/reverse phase, skip PID correction
        """
        new_speed = msg.linear.x
        rospy.loginfo("[PID] cmd received: linear.x = %.3f", new_speed)

        if new_speed > 0.0:
            # CLEAR or CAUTION: engage forward motion with heading hold
            if not self.is_moving:
                # Re-engaging after a stop/backup — reset integral to avoid windup
                rospy.loginfo("[PID] Motion ENABLED at speed %.2f. Resetting integral.", new_speed)
                self.integral_error = 0.0
                self.last_error     = 0.0
                self.target_heading = self.current_heading  # re-zero heading target
            self.is_moving  = True
            self.base_speed = new_speed

        elif new_speed == 0.0:
            # STOP command: halt immediately, freeze PID state
            rospy.loginfo("[PID] STOP command received. Halting.")
            self.is_moving  = False
            self.base_speed = 0.0
            self.motor.set_wheels_speed(0, 0)

        else:
            # BACKUP phase (linear.x < 0): reverse straight, no yaw correction
            rospy.loginfo("[PID] BACKUP command received (speed %.2f). Reversing.", new_speed)
            self.is_moving  = False
            self.base_speed = new_speed
            # Clamp to [-1.0, 1.0] — DaguWheelsDriver accepts negative values for reverse
            reverse = max(new_speed, -1.0)
            self.motor.set_wheels_speed(reverse, reverse)

    # ------------------------------------------------------------------
    # IMU CALLBACK — runs the PID loop on every gyro sample
    # ------------------------------------------------------------------
    def imu_callback(self, msg):
        current_time = rospy.get_time()
        dt = current_time - self.last_time
        if dt <= 0.0:
            return

        # Integrate gyro-Z (rad/s) to track cumulative heading
        yaw_rate = msg.angular_velocity.z
        self.current_heading += yaw_rate * dt
        self.last_time = current_time

        # Only apply PID correction when actively driving forward
        if not self.is_moving or self.base_speed <= 0.0:
            return

        # --- PID CALCULATION ---
        error = self.target_heading - self.current_heading

        # Proportional
        p_term = self.Kp * error

        # Integral with anti-windup clamp
        self.integral_error += error * dt
        self.integral_error  = max(min(self.integral_error, 1.0), -1.0)
        i_term = self.Ki * self.integral_error

        # Derivative
        derivative = (error - self.last_error) / dt
        d_term = self.Kd * derivative
        self.last_error = error

        correction = p_term + i_term + d_term

        # --- CLAMP CORRECTION relative to base_speed ---
        # Without this, at base_speed=0.05 a correction of 0.06 would push one
        # wheel negative and the other to 0.11 — the robot spins instead of nudges.
        max_correction = self.base_speed * self.max_correction_fraction
        correction = max(min(correction, max_correction), -max_correction)

        # --- APPLY TO WHEELS ---
        # Positive correction -> drifting left -> speed up right, slow down left
        left_speed  = self.base_speed - correction
        right_speed = self.base_speed + correction

        # FIX: clamp to [-1.0, 1.0], NOT [0.0, 1.0]
        # Clamping at 0.0 was causing one wheel to stall while the other
        # compensated, making the robot spin at apparent full speed.
        left_speed  = max(min(left_speed,  1.0), -1.0)
        right_speed = max(min(right_speed, 1.0), -1.0)

        self.motor.set_wheels_speed(left_speed, right_speed)
    # ------------------------------------------------------------------
    # CLEANUP
    # ------------------------------------------------------------------
    def cleanup(self):
        rospy.loginfo("[PID] Shutdown: stopping motors.")
        self.is_moving = False
        self.motor.set_wheels_speed(0, 0)


if __name__ == "__main__":
    try:
        IMUStraightLinePID()
    except rospy.ROSInterruptException:
        pass