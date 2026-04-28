#!/usr/bin/env python3
"""
Offset Terminal Control for robot steering bias (ROS2).
Lightweight terminal-based alternative to offset_gui_v2.py.
Works well over SSH/VPN — no X11 forwarding needed.

Controls:
  LEFT  arrow  : Decrease offset (steer more left)
  RIGHT arrow  : Increase offset (steer more right)
  UP    arrow  : Increase increment step
  DOWN  arrow  : Decrease increment step
  s            : Set offset directly (type value + Enter)
  i            : Set increment directly (type value + Enter)
  r            : Reset offset to 0.0
  q / Ctrl+C   : Quit

Publishes std_msgs/Float32 on /robot_offset, matching ROS1 behavior.
"""

import sys
import tty
import termios
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32

# Increment presets (UP/DOWN cycles through these)
INCREMENTS = [0.001, 0.005, 0.01, 0.02, 0.03, 0.04, 0.05, 0.1]
DEFAULT_INCREMENT_IDX = 2  # 0.01
DEFAULT_OFFSET = -0.03


class OffsetTerminal(Node):
    def __init__(self):
        super().__init__('ai_offset_terminal')
        self.pub = self.create_publisher(Float32, 'robot_offset', 1)
        self.offset = DEFAULT_OFFSET
        self.inc_idx = DEFAULT_INCREMENT_IDX
        self.publish_offset()

    @property
    def increment(self):
        return INCREMENTS[self.inc_idx]

    def publish_offset(self):
        msg = Float32()
        msg.data = float(self.offset)
        self.pub.publish(msg)

    def increase_offset(self):
        self.offset += self.increment
        self.publish_offset()

    def decrease_offset(self):
        self.offset -= self.increment
        self.publish_offset()

    def inc_step_up(self):
        if self.inc_idx < len(INCREMENTS) - 1:
            self.inc_idx += 1

    def inc_step_down(self):
        if self.inc_idx > 0:
            self.inc_idx -= 1

    def reset_offset(self):
        self.offset = 0.0
        self.publish_offset()

    def set_offset_direct(self, val):
        self.offset = val
        self.publish_offset()

    def set_increment_direct(self, val):
        # Find closest preset or add custom
        self.inc_idx = min(range(len(INCREMENTS)), key=lambda i: abs(INCREMENTS[i] - val))


def read_key():
    """Read a single keypress (handles arrow key escape sequences)."""
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    try:
        tty.setraw(fd)
        ch = sys.stdin.read(1)
        if ch == '\x1b':
            ch2 = sys.stdin.read(1)
            if ch2 == '[':
                ch3 = sys.stdin.read(1)
                return {
                    'A': 'UP',
                    'B': 'DOWN',
                    'C': 'RIGHT',
                    'D': 'LEFT',
                }.get(ch3, None)
        return ch
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)


def read_line_input(prompt):
    """Temporarily restore terminal to read a full line."""
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    try:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        sys.stdout.write(prompt)
        sys.stdout.flush()
        return input()
    except (EOFError, KeyboardInterrupt):
        return None
    finally:
        pass  # caller will set raw again


def display(node):
    """Print current status (single line, overwrite)."""
    sys.stdout.write(
        f'\r\033[K'
        f'  Offset: \033[1;33m{node.offset:+.6f}\033[0m'
        f'  |  Step: \033[1;36m{node.increment:.4f}\033[0m'
        f'  |  [LEFT/RIGHT] offset  [UP/DOWN] step  [s]et  [i]nc  [r]eset  [q]uit'
    )
    sys.stdout.flush()


def main():
    rclpy.init()
    node = OffsetTerminal()

    print('\n\033[1;32m=== Robot Offset Terminal Control ===\033[0m')
    print(f'  Initial offset: {node.offset:+.6f}')
    print(f'  Publishing on: /robot_offset\n')

    try:
        while True:
            display(node)
            key = read_key()

            if key == 'RIGHT':
                node.decrease_offset()
            elif key == 'LEFT':
                node.increase_offset()
            elif key == 'UP':
                node.inc_step_up()
            elif key == 'DOWN':
                node.inc_step_down()
            elif key == 'r':
                node.reset_offset()
            elif key == 's':
                sys.stdout.write('\n')
                val = read_line_input('  Enter offset value: ')
                if val is not None:
                    try:
                        node.set_offset_direct(float(val))
                    except ValueError:
                        sys.stdout.write('  Invalid number.\n')
            elif key == 'i':
                sys.stdout.write('\n')
                val = read_line_input(f'  Enter increment (current {node.increment}): ')
                if val is not None:
                    try:
                        node.set_increment_direct(float(val))
                    except ValueError:
                        sys.stdout.write('  Invalid number.\n')
            elif key in ('q', '\x03'):  # q or Ctrl+C
                break

    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        sys.stdout.write('\n\033[0m')
        print(f'Final offset: {node.offset:+.6f}')
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
