#!/usr/bin/env python3
import sys
import select
import termios
import tty
import rospy
from geometry_msgs.msg import Twist
from std_msgs.msg import String

MSG = """
==============================================
   Kontrol Robot AGV (Manual WASD + Autonomous)
==============================================
   W : Maju terus          (otomatis -> MANUAL)
   S : Mundur terus        (otomatis -> MANUAL)
   A : Belok Kiri halus    (otomatis -> MANUAL)
   D : Belok Kanan halus   (otomatis -> MANUAL)
   Spasi / X : BERHENTI    (otomatis -> MANUAL)

   M : Ganti Mode (MANUAL <-> AUTO)
   E / Q     : Naik / Turun Kecepatan
   Ctrl+C    : Keluar
==============================================
* Klik jendela terminal ini agar tombol terbaca.
* Menekan WASD/Spasi langsung mengambil alih kendali (MANUAL).
* Tekan M untuk menyerahkan kendali ke mode otonom (AUTO).
"""

def get_key(settings, timeout=0.05):
    tty.setraw(sys.stdin.fileno())
    rlist, _, _ = select.select([sys.stdin], [], [], timeout)
    key = sys.stdin.read(1) if rlist else ''
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
    return key

def main():
    settings = termios.tcgetattr(sys.stdin)
    rospy.init_node('teleop_wasd')
    pub = rospy.Publisher('/cmd_vel', Twist, queue_size=10)
    mode_pub = rospy.Publisher('/robot_mode', String, queue_size=1, latch=True)

    linear_speed = 0.45   # m/s (stabil & tidak licin)
    angular_speed = 0.55  # rad/s (belok halus, tidak gasing)

    twist = Twist()
    state = "BERHENTI"
    mode = "MANUAL"
    mode_pub.publish(String(data=mode))
    print(MSG)
    print(f"Mode: [{mode}] | Status: [{state}] | Linear: {linear_speed:.2f} m/s | Angular: {angular_speed:.2f} rad/s", flush=True)

    try:
        while not rospy.is_shutdown():
            key = get_key(settings, timeout=0.05).lower()
            changed = False

            if key == 'm':
                mode = "AUTO" if mode == "MANUAL" else "MANUAL"
                mode_pub.publish(String(data=mode))
                if mode == "MANUAL":
                    twist = Twist()
                    state = "BERHENTI"
                    pub.publish(twist)
                else:
                    state = "OTONOM"
                changed = True
            elif key == 'w':
                if mode != "MANUAL":
                    mode = "MANUAL"
                    mode_pub.publish(String(data=mode))
                twist.linear.x = linear_speed
                twist.angular.z = 0.0
                state = "MAJU"
                changed = True
            elif key == 's':
                if mode != "MANUAL":
                    mode = "MANUAL"
                    mode_pub.publish(String(data=mode))
                twist.linear.x = -linear_speed
                twist.angular.z = 0.0
                state = "MUNDUR"
                changed = True
            elif key == 'a':
                if mode != "MANUAL":
                    mode = "MANUAL"
                    mode_pub.publish(String(data=mode))
                twist.linear.x = 0.0
                twist.angular.z = angular_speed
                state = "BELOK KIRI"
                changed = True
            elif key == 'd':
                if mode != "MANUAL":
                    mode = "MANUAL"
                    mode_pub.publish(String(data=mode))
                twist.linear.x = 0.0
                twist.angular.z = -angular_speed
                state = "BELOK KANAN"
                changed = True
            elif key in (' ', 'x'):
                if mode != "MANUAL":
                    mode = "MANUAL"
                    mode_pub.publish(String(data=mode))
                twist.linear.x = 0.0
                twist.angular.z = 0.0
                state = "BERHENTI"
                changed = True
            elif key == 'e':
                linear_speed = min(1.5, round(linear_speed + 0.1, 2))
                angular_speed = min(1.5, round(angular_speed + 0.1, 2))
                # Update kecepatan aktif jika sedang jalan
                if state == "MAJU": twist.linear.x = linear_speed
                elif state == "MUNDUR": twist.linear.x = -linear_speed
                elif state == "BELOK KIRI": twist.angular.z = angular_speed
                elif state == "BELOK KANAN": twist.angular.z = -angular_speed
                changed = True
            elif key == 'q':
                linear_speed = max(0.15, round(linear_speed - 0.1, 2))
                angular_speed = max(0.20, round(angular_speed - 0.1, 2))
                if state == "MAJU": twist.linear.x = linear_speed
                elif state == "MUNDUR": twist.linear.x = -linear_speed
                elif state == "BELOK KIRI": twist.angular.z = angular_speed
                elif state == "BELOK KANAN": twist.angular.z = -angular_speed
                changed = True
            elif key == '\x03':  # Ctrl+C
                break

            if changed:
                print(f"\rMode: [{mode:6s}] | Status: [{state:11s}] | Linear: {linear_speed:.2f} m/s | Angular: {angular_speed:.2f} rad/s   ", end='', flush=True)

            if mode == "MANUAL":
                pub.publish(twist)
    finally:
        pub.publish(Twist())
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        print("\nBerhenti.")

if __name__ == '__main__':
    main()
