#!/usr/bin/env python3
"""
Offset GUI for robot steering bias (ROS2).
Publishes std_msgs/Float32 on /robot_offset, matching ROS1 offset_gui_v2 behavior.
"""

import rclpy
from rclpy.node import Node
import tkinter as tk
from tkinter import ttk, messagebox
from std_msgs.msg import Float32


class OffsetGui(Node):
    def __init__(self):
        super().__init__('ai_offset_gui')
        self.pub = self.create_publisher(Float32, 'robot_offset', 1)

        # State
        self.crr_offset = -0.03
        self.offset_increment = 0.01
        self.selected_multiplier = 1

        # Tk setup
        self.root = tk.Tk()
        self.root.title('Robot Offset Control')

        offset_frame = ttk.Frame(self.root)
        offset_frame.pack(pady=10, padx=10, fill=tk.X)

        ttk.Label(offset_frame, text='Current Offset:').grid(row=0, column=0, sticky=tk.W, padx=5)
        self.offset_display_var = tk.StringVar()
        ttk.Label(offset_frame, textvariable=self.offset_display_var,
                  font=('TkDefaultFont', 10, 'bold')).grid(row=0, column=1, sticky=tk.W, padx=5)

        ttk.Label(offset_frame, text='Set Offset (Enter to save):').grid(row=1, column=0, sticky=tk.W, padx=5, pady=5)
        self.offset_value_entry = ttk.Entry(offset_frame, width=12)
        self.offset_value_entry.grid(row=1, column=1, sticky=tk.W, padx=5, pady=5)
        self.offset_value_entry.bind('<Return>', self.set_offset_from_entry)
        self.offset_value_entry.insert(0, f'{self.crr_offset:.6f}')

        increment_frame = ttk.Frame(self.root)
        increment_frame.pack(pady=10, padx=10, fill=tk.X)
        increment_frame.columnconfigure(1, weight=1)
        ttk.Label(increment_frame, text='Increment Presets:').grid(row=0, column=0, columnspan=5, sticky=tk.W, padx=5, pady=(0, 5))

        self.increment_buttons = {
            1: ttk.Button(increment_frame, text='0.01', command=lambda: self.set_increment_preset(0.01, 1)),
            2: ttk.Button(increment_frame, text='0.02', command=lambda: self.set_increment_preset(0.02, 2)),
            3: ttk.Button(increment_frame, text='0.03', command=lambda: self.set_increment_preset(0.03, 3)),
            4: ttk.Button(increment_frame, text='0.04', command=lambda: self.set_increment_preset(0.04, 4)),
        }
        self.increment_buttons[1].grid(row=1, column=0, padx=5, pady=5)
        self.increment_buttons[2].grid(row=1, column=1, padx=5, pady=5)
        self.increment_buttons[3].grid(row=1, column=2, padx=5, pady=5)
        self.increment_buttons[4].grid(row=1, column=3, padx=5, pady=5)

        ttk.Label(increment_frame, text='Custom Increment:').grid(row=2, column=0, sticky=tk.W, padx=5, pady=5)
        self.value_entry = ttk.Entry(increment_frame, width=12)
        self.value_entry.grid(row=2, column=1, columnspan=4, sticky=tk.W, padx=5, pady=5)
        self.value_entry.insert(0, str(self.offset_increment))
        self.value_entry.bind('<Return>', self.update_increment_from_entry)

        button_frame_bottom = ttk.Frame(self.root)
        button_frame_bottom.pack(pady=10)
        ttk.Button(button_frame_bottom, text='+', command=self.increase_offset).grid(row=0, column=0, padx=10, pady=5)
        ttk.Button(button_frame_bottom, text='-', command=self.decrease_offset).grid(row=0, column=1, padx=10, pady=5)

        # Styles
        style = ttk.Style()
        style.configure('TButton', padding=6, relief='raised')
        style.configure('Selected.TButton', background='#90EE90', padding=6, relief='sunken')

        self.update_offset_display()
        self.update_button_styles()

        # Close handler
        self.root.protocol('WM_DELETE_WINDOW', self.on_close)

        # Kick initial publish so downstream gets the default offset
        self.publish_offset()

    # ----- UI actions -----
    def increase_offset(self):
        self.crr_offset += self.offset_increment
        self.update_offset_and_publish()

    def decrease_offset(self):
        self.crr_offset -= self.offset_increment
        self.update_offset_and_publish()

    def set_increment_preset(self, value, multiplier_id):
        self.offset_increment = value
        self.selected_multiplier = multiplier_id
        self.value_entry.delete(0, tk.END)
        self.value_entry.insert(0, str(self.offset_increment))
        self.update_button_styles()

    def update_increment_from_entry(self, event=None):
        try:
            new_increment = float(self.value_entry.get())
            self.offset_increment = new_increment
            self.selected_multiplier = None
            self.update_button_styles()
            print(f'Offset increment set to: {self.offset_increment}')
        except ValueError:
            messagebox.showerror('Error', 'Invalid increment value. Please enter a number.')
            self.value_entry.delete(0, tk.END)
            self.value_entry.insert(0, str(self.offset_increment))

    def set_offset_from_entry(self, event=None):
        try:
            new_offset = float(self.offset_value_entry.get())
            self.crr_offset = new_offset
            print(f'Offset directly set to: {self.crr_offset}')
            self.update_offset_and_publish()
        except ValueError:
            messagebox.showerror('Error', 'Invalid offset value. Please enter a number.')
            self.offset_value_entry.delete(0, tk.END)
            self.offset_value_entry.insert(0, f'{self.crr_offset:.6f}')

    # ----- Helpers -----
    def update_offset_and_publish(self):
        self.update_offset_display()
        self.offset_value_entry.delete(0, tk.END)
        self.offset_value_entry.insert(0, f'{self.crr_offset:.6f}')
        self.publish_offset()

    def update_offset_display(self):
        self.offset_display_var.set(f'{self.crr_offset:.6f}')

    def update_button_styles(self):
        for mult_id, button in self.increment_buttons.items():
            if mult_id == self.selected_multiplier:
                button.config(style='Selected.TButton')
            else:
                button.config(style='TButton')

    def publish_offset(self):
        msg = Float32()
        msg.data = float(self.crr_offset)
        self.pub.publish(msg)

    def on_close(self):
        print('Shutting down GUI and ROS2 node...')
        self.destroy_node()
        rclpy.shutdown()
        self.root.destroy()

    def spin(self):
        # We don't need rclpy.spin() since we only publish on UI events.
        # Run Tk mainloop; ROS2 shutdown occurs in on_close.
        self.root.mainloop()


def main():
    rclpy.init()
    node = OffsetGui()
    node.spin()


if __name__ == '__main__':
    main()
