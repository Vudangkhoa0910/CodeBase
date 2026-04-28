# ros_imu_bno08x
 ROS driver for the BNO08X IMU using serial communication.
## 1. Requisites
* Ubuntu with ROS1
* IMU BNO08X 
* USB Serial Converter
## 2. Hardware setup

**To use the IMU in this package**, it must be configured in **UART mode** to be able to communicate with the serial to USB converter. Therefore PS0 = 0 and PS1 = 1. Remember that on this board the solder bridges are inverted, so the PS1 bridge must be unsolder.
**![image](https://github.com/user-attachments/assets/99b9e193-58c7-474e-90f3-a7389ffd9240)
**

Finally, connect the IMU to the serial to USB converter. The Rx and Tx cables are crossed. The power of the BNO08X module is 5V

![IMU drawio](https://github.com/user-attachments/assets/7acb2239-429e-424b-9eab-0191498711b8)
## 3. Installation

Install ros_imu_bno08x package

```
$ cd ~/catkin_ws/src
$ git clone git@github.com:AlphaAsimov/ros_imu_bno08x.git
```

It is important to compile the package so that the libraries are added correctly

```
$ cd ~/catkin_ws
$ catkin_make --pkg ros_imu_bno08x
$ source devel/setup.bash
```
run 
```
$ roslaunch ros_imu_bno08x ros_imu_bno08x.launch
```
## 4. Calibration step
![Calib step](./utils/calibration_step.png)
