#!/usr/bin/env python2
import sys
import os

# 1. Dynamically find the absolute path to the 'motor' directory
# __file__ is 'src/manual_control.py'. 
# dirname(__file__) gets 'src/'
# dirname(dirname(__file__)) gets the parent folder ('motor/')
current_dir = os.path.dirname(os.path.abspath(__file__))
package_root = os.path.dirname(current_dir)

# 2. Force append it to Python's search path
if package_root not in sys.path:
    sys.path.insert(0, package_root)

# 3. Now you can safely import your library
import tty
import termios
import select
from motor_lib.motorDriver import DaguWheelsDriver 

# =========================================================
# Rest of your script logic below (get_key(), main(), etc.)
# ========================================================= the same folder
from motor_lib.motorDriver import DaguWheelsDriver
def get_key():
    """Reads a single keypress from the terminal stream without needing Enter."""
    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)
    try:
        tty.setraw(sys.stdin.fileno())
        # Check if a key is waiting (timeout after 0.1 seconds)
        rlist, _, _ = select.select([sys.stdin], [], [], 0.1)
        if rlist:
            key = sys.stdin.read(1)
        else:
            key = '' # No key was hit
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
    return key

def main():
    print("=========================================")
    print("  Robot Manual Control (SSH/Terminal)   ")
    print("=========================================")
    print("  W : Forward      A : Turn Left")
    print("  S : Backward     D : Turn Right")
    print("  Spacebar / X : STOP")
    print("  Esc : Quit")
    print("=========================================")
    
    driver = DaguWheelsDriver()
    
    # Adjust these values to your liking (0.0 to 1.0)
    speed = 0.6
    turn = 0.4

    try:
        while True:
            key = get_key()
            
            if key == 'w':
                print("Moving Forward")
                driver.set_wheels_speed(speed, speed)
            elif key == 's':
                print("Moving Backward")
                driver.set_wheels_speed(-speed, -speed)
            elif key == 'a':
                print("Turning Left")
                driver.set_wheels_speed(-turn, turn)
            elif key == 'd':
                print("Turning Right")
                driver.set_wheels_speed(turn, -turn)
            elif key == ' ' or key.lower() == 'x':
                print("Stopping")
                driver.set_wheels_speed(0.0, 0.0)
            elif key == '\x1b': # Escape key
                print("\nExiting...")
                break
                
    except KeyboardInterrupt:
        print("\nInterrupted by user.")
    finally:
        print("Cleaning up GPIO and stopping motors...")
        driver.close()

if __name__ == '__main__':
    main()