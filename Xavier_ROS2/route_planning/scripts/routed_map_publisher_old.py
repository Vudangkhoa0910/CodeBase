#!/usr/bin/env python3
import io
import rospy
import numpy as np
import time,datetime
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import xml.etree.ElementTree as ET
import PIL
import cv2
import utm
import math
from cv_bridge import CvBridge
from os.path import expanduser
from sensor_msgs.msg import Image, NavSatFix, Imu
from cargobot_msgs.msg import GlobalPath, RobotStatus

# Constants:
METER_PER_LAT_LON = 111111.0    # 1 lat/long equal to 111111 meters
INCH_PER_MERTER = 39.3700787    # Inch per meter.

ROUTED_MAP_SIZE_METERS =  50.0      # Figure size with robot in center of figure
ROUTED_MAP_SIZE_PIXELS = 160        # Set the size of routed map figure in pixel
MAP_RATIO = 5000.0                  # 1 cm in map equal to X cm on earth

FIG_SIZE_DEFAULT_INCH = 10.0

ROUTED_MAP_SIZE_DRAFT_METERS = ROUTED_MAP_SIZE_METERS * np.sqrt(2)                                              # Ensure bounding box after rotate 45 degree 
WIDTH_DRAFT_PIXELS = np.int32(ROUTED_MAP_SIZE_PIXELS * ROUTED_MAP_SIZE_DRAFT_METERS / ROUTED_MAP_SIZE_METERS)   # Set the width of the figure in pixels 256
HEIGHT_DRAFT_PIXELS = np.int32(ROUTED_MAP_SIZE_PIXELS * ROUTED_MAP_SIZE_DRAFT_METERS / ROUTED_MAP_SIZE_METERS)  # Set the height of the figure in pixels
DPI = ROUTED_MAP_SIZE_PIXELS / (ROUTED_MAP_SIZE_METERS * INCH_PER_MERTER / MAP_RATIO)                           # Set the dots per inch (resolution)

rospy.init_node('routed_map_publisher', anonymous=True)
ROUTED_MAP_PUB_RATE = rospy.Rate(45)     # Hz
ROUTED_MAP_PUBLISHER = rospy.Publisher('/routed_map', Image, queue_size=1)

DISTANCE_MIN_PATH = 40
DISTANCE_MIN_START_END = 20
STORE_COMMING = 4
CUSTOMER_COMMING = 7 
CHECK_POINT_COMMING = 4

def points_utm_from_gpss(global_path_gps):
    points = []
    for i in range(len(global_path_gps)):
        __utm = utm.from_latlon(global_path_gps[i].latitude,global_path_gps[i].longitude)
        point=[__utm[0],__utm[1]]
        points.append(point)
    return points

def euclidean_distance(point1, point2):
        return math.sqrt((point1[0] - point2[0]) ** 2 + (point1[1] - point2[1]) ** 2)

class GnssReceiver:
    def __init__(self):
        # # PNK
        # self.lat = 20.959346
        # self.lon = 105.747132

        # OCP
        self.lat = 20.990993
        self.lon = 105.946184
        rospy.Subscriber("/ekf4/gps/filtered", NavSatFix, self.gnssCallback)    
        # rospy.Subscriber("/ublox/fix", NavSatFix, self.gnssCallback)    

    def gnssCallback(self, data):
        self.lat = data.latitude
        self.lon = data.longitude
        

class ImuReceiver:
    """
    Take "earth coordinate" as the reference frame.
        x: to the East
        y: to the North
        degree: positive angle from x-axis to y-axis
    """
    def __init__(self):
        self.w = 0.0
        self.x = 0.0
        self.y = 0.0
        self.z = 0.0
        self.robot_orient_rad = 0.0
        self.robot_orient_degree = 0.0    
        #rospy.Subscriber("/ekf4/imu/filtered", Imu, self.imuCallback)
        rospy.Subscriber("/ekf4/imu/filtered", Imu, self.imuCallback)
        
    def euler_from_quaternion(self, x, y, z, w):
        """
        Convert a quaternion into euler angles (roll, pitch, yaw)
            roll is rotation around x in radians (counterclockwise)
            pitch is rotation around y in radians (counterclockwise)
            yaw is rotation around z in radians (counterclockwise)
        """
        t0 = +2.0 * (w * x + y * z)
        t1 = +1.0 - 2.0 * (x * x + y * y)
        roll_x = np.arctan2(t0, t1)
        
        t2 = +2.0 * (w * y - z * x)
        t2 = +1.0 if t2 > +1.0 else t2
        t2 = -1.0 if t2 < -1.0 else t2
        pitch_y = np.arcsin(t2)
        
        t3 = +2.0 * (w * z + x * y)
        t4 = +1.0 - 2.0 * (y * y + z * z)
        yaw_z = np.arctan2(t3, t4)
        
        return roll_x, pitch_y, yaw_z   # in radians

    def imuCallback(self, data):
        yaw = self.euler_from_quaternion(data.orientation.x, data.orientation.y, data.orientation.z, data.orientation.w)[2]
        self.robot_orient_rad = yaw
        self.robot_orient_degree = np.rad2deg(yaw)

class GlobalPathReceiver:
    def __init__(self, map_address = None , file_path = None ):
        self.file_path = ''
        self.emb_map = ''
        self.new_emb_map = ''
        self.route = []
        self.new_global_path = []
        self.global_path_utm = []
        self.is_new_global_path_message = False
        self.is_new_route = False
        self.first_route = False
        rospy.Subscriber("/global_path_gps", GlobalPath, self.globalPathCallback)
        
    def globalPathCallback(self, data):
        self.new_emb_map = data.map_name
        self.new_global_path = data.routes
        self.is_new_global_path_message = True

    def getNewMap(self):
        self.emb_map = self.new_emb_map
        self.file_path = expanduser("~") + '/robot_ws/src/dev/map_osm/' + self.emb_map + '/map.osm'
        #self.file_path = expanduser("~") + '/tele_ws/src/map_osm/' + self.emb_map + '/map.osm'
        # print(self.file_path)

    def checkNewGlobalPathMsg(self):
        if self.new_emb_map != self.emb_map:
            self.getNewMap()
            self.is_new_route = True
            if (len(self.route) == 0) and (len(self.new_global_path) != 0):
                self.first_route = True
        else:   
            if len(self.new_global_path) != len(self.route):
                self.is_new_route = True
            else:
                _last_index = len(self.new_global_path)-1
                _is_new_start_point = (self.new_global_path[0].latitude != self.route[0].latitude) or (self.new_global_path[0].longitude != self.route[0].longitude)
                _is_new_end_point = (self.new_global_path[_last_index].latitude != self.route[_last_index].latitude) or (self.new_global_path[_last_index].longitude != self.route[_last_index].longitude)
                self.is_new_route = _is_new_start_point or _is_new_end_point
                
        if self.is_new_route == True:
            self.route = self.new_global_path

        self.is_new_global_path_message = False

class RobotStatusReceiver:
    def __init__(self):
        self.robot_status_msg = RobotStatus()
        rospy.Subscriber("/robot_status", RobotStatus, self.RobotStatusCallback)    

    def RobotStatusCallback(self, data):
        self.robot_status_msg = data


class RoutedMapVisualizer:
    def __init__(self, file_path, global_path_gps):
        self.file_path = file_path
        self.global_path_gps = global_path_gps
        self.bridge = CvBridge()
        self.fig_lat_min = 0.0
        self.fig_lon_min = 0.0
        self.fig_lat_max = 0.0
        self.fig_lon_max = 0.0
        self.width_meter = 0.0
        self.height_meter = 0.0
        self.remove_path_start_end = False
        self.global_path_utm = []

    def initMap(self):
        tree = ET.parse(self.file_path)
        root = tree.getroot()
        nodes = {}
        ways = []

        for node in root.iter("node"):
            node_id = node.attrib["id"]
            lat = float(node.attrib["lat"])
            lon = float(node.attrib["lon"])
            nodes[node_id] = {"lat": lat, "lon": lon}
            
        for way in root.iter("way"):
            way_nodes = [nd.attrib["ref"] for nd in way.iter("nd")]
            ways.append(way_nodes)

        self.fig, self.ax = plt.subplots(figsize=(FIG_SIZE_DEFAULT_INCH, FIG_SIZE_DEFAULT_INCH), dpi=DPI)
        self.fig.patch.set_facecolor('white')
        plt.subplots_adjust(left=0, right=1, top=1, bottom=0)

        self.ax = plt.gca()
        self.ax.axis('off')
        self.ax.grid(False)

        # Plot ways in map
        for way in ways:
            x = [nodes[node]["lon"] for node in way if node in nodes]
            y = [nodes[node]["lat"] for node in way if node in nodes]
            # self.ax.plot(x, y, color='white', linewidth=1)      # (!!!) Take a lot of time to plot
            self.ax.plot(x, y, color='black', linewidth=1)      # (!!!) Take a lot of time to plot

        self.setFigureSizeOfMapBoundRoute()
        self.drawGlobalPath()

    def removeGlobalPath(self):
        _path_all = self.plot_global_path.pop(0)
        _path_all.remove()
        if self.remove_path_start_end:
            _path_start = self.plot_global_path_start.pop(0)
            _path_start.remove()
            _path_end = self.plot_global_path_end.pop(0)
            _path_end.remove()
            self.remove_path_start_end = False
        
        print("Removed")

    def setFigureSizeOfMapBoundRoute(self):
        route_max_lat = 0.0
        route_min_lat = 0.0
        route_max_lon = 0.0
        route_min_lon = 0.0

        for node_gps in self.global_path_gps:
            if route_max_lat == 0.0: route_max_lat = node_gps.latitude
            if route_min_lat == 0.0: route_min_lat = node_gps.latitude
            if route_max_lon == 0.0: route_max_lon = node_gps.longitude
            if route_min_lon == 0.0: route_min_lon = node_gps.longitude

            if node_gps.latitude > route_max_lat: route_max_lat = node_gps.latitude
            if node_gps.latitude < route_min_lat: route_min_lat = node_gps.latitude
            if node_gps.longitude > route_max_lon: route_max_lon = node_gps.longitude
            if node_gps.longitude < route_min_lon: route_min_lon = node_gps.longitude

        # Get max/min latitude and max/lin longtitude of ROUTE. Add margin to the corner point.
        self.fig_lat_min = route_min_lat - ROUTED_MAP_SIZE_METERS/METER_PER_LAT_LON
        self.fig_lon_min = route_min_lon - ROUTED_MAP_SIZE_METERS/METER_PER_LAT_LON
        self.fig_lat_max = route_max_lat + ROUTED_MAP_SIZE_METERS/METER_PER_LAT_LON
        self.fig_lon_max = route_max_lon + ROUTED_MAP_SIZE_METERS/METER_PER_LAT_LON

        # Get the size of the map in meter to fit the route with the margin.
        self.width_meter = (route_max_lon - route_min_lon)*METER_PER_LAT_LON + 2*ROUTED_MAP_SIZE_METERS
        self.height_meter = (route_max_lat - route_min_lat)*METER_PER_LAT_LON + 2*ROUTED_MAP_SIZE_METERS
        # print("Width meter ", self.width_meter)
        # print("Height meter ", self.height_meter)
        # print()

        # Set the size of figure in Inch, with the MAP_RATIO coefficient.
        _fig_size_width_inch = self.width_meter*INCH_PER_MERTER/MAP_RATIO
        _fig_size_height_inch = self.height_meter*INCH_PER_MERTER/MAP_RATIO
        # print("_fig_size_width_inch ", _fig_size_width_inch)
        # print("_fig_size_height_inch ", _fig_size_height_inch)
        # print()

        self.fig.set_size_inches(_fig_size_width_inch, _fig_size_height_inch)
        
        # Set the x and y limits to control the zoom level of big map with global path
        self.ax.set_xlim(self.fig_lon_min, self.fig_lon_max)
        self.ax.set_ylim(self.fig_lat_min, self.fig_lat_max)
        self.ax.set_aspect('equal', adjustable='box')

    def drawGlobalPath(self):
        # Plot global path
        self.global_path_utm = points_utm_from_gpss(self.global_path_gps)
        _start_distance = 0
        _end_distance = 0
        _start_index = 0
        _total_distance = 0
        _end_index = len(self.global_path_utm) - 1

        x_path = [node.longitude for node in self.global_path_gps]
        y_path = [node.latitude for node in self.global_path_gps]
        self.plot_global_path = self.ax.plot(x_path, y_path, color="red", linewidth=1)
        
        if len(self.global_path_utm) > 2:
            self.remove_path_start_end = True
            for i in range(len(self.global_path_utm) - 1):
                _total_distance += euclidean_distance(self.global_path_utm[i], self.global_path_utm[i + 1])
                if _total_distance >= DISTANCE_MIN_PATH:
                    break

            if _total_distance < DISTANCE_MIN_PATH: 
                self.plot_global_path_start = self.ax.plot(x_path[:len(x_path)//2], y_path[:len(y_path)//2], color="green", linewidth=1)
                self.plot_global_path_end = self.ax.plot(x_path[len(x_path)//2:], y_path[len(y_path)//2:], color="blue", linewidth=1)
            else:
                # get _start_index
                for i in range(len(self.global_path_utm) - 1):
                    _start_distance += euclidean_distance(self.global_path_utm[i], self.global_path_utm[i + 1])
                    if _start_distance >= DISTANCE_MIN_START_END:
                        _start_index = i
                        break
                
                # get _end_index
                for i in range(len(self.global_path_utm) - 1, 0, -1):
                    _end_distance += euclidean_distance(self.global_path_utm[i], self.global_path_utm[i - 1])
                    if _end_distance >= DISTANCE_MIN_START_END:
                        _end_index = i
                        break
                    
                #print(len(self.global_path_utm))
                #print(_end_index)
                self.plot_global_path_start = self.ax.plot(x_path[:_start_index], y_path[:_start_index], color="g", linewidth=1)
                self.plot_global_path_end = self.ax.plot(x_path[_end_index:], y_path[_end_index:], color="b", linewidth=1)
        else:
            self.remove_path_start_end = False
            pass
        # Convert the Matplotlib figure to a byte array
        buf = io.BytesIO()
        self.fig.savefig(buf, format='png')         # (!!!) SLOWEST STEP
        buf.seek(0)

        # Convert the byte array to a PIL PIL.Image
        self.pil_raw_image = PIL.Image.open(buf)

        # Get the size of the PIL image
        self.width_pixel, self.height_pixel = self.pil_raw_image.size
        # print(f"PIL raw image size: {self.width_pixel} x {self.height_pixel}")
        # print()

    def getRobotPositionInPixel(self, robot_position_gps_lat, robot_position_gps_lon):
        robot_position_pixel_x = np.int64((robot_position_gps_lon - self.fig_lon_min) * METER_PER_LAT_LON/self.width_meter*self.width_pixel)
        robot_position_pixel_y = self.height_pixel - np.int64((robot_position_gps_lat - self.fig_lat_min) * METER_PER_LAT_LON/self.height_meter*self.height_pixel)
        return robot_position_pixel_x, robot_position_pixel_y

    def getRoutedMap(self, robot_position, robot_orientation):
        """
        - Zoom in and crop to draft size,
        - Rotate image to robot orientation,
        - Zoom in and crop to target size of AI's routed map.
        """
        # Crop the image to the desired area
        _draft_left = np.int64(robot_position[0] - WIDTH_DRAFT_PIXELS/2.0)
        _draft_top = np.int64(robot_position[1] - HEIGHT_DRAFT_PIXELS/2.0)
        _draft_right = np.int64(robot_position[0] + WIDTH_DRAFT_PIXELS/2.0)
        _draft_bottom = np.int64(robot_position[1] + HEIGHT_DRAFT_PIXELS/2.0)

        self.draft_image = self.pil_raw_image.crop((_draft_left, _draft_top, _draft_right, _draft_bottom))

        # Rotate the PIL Image
        rotation_angle_deg = np.rad2deg(np.pi/2 - robot_orientation)
        self.rotated_draft_image = self.draft_image.rotate(rotation_angle_deg)

        # Crop the image from the center
        _draft_width, _draft_height = self.rotated_draft_image.size
        _routed_map_left = np.int64((_draft_width - ROUTED_MAP_SIZE_PIXELS)/2)
        _routed_map_top = np.int64((_draft_height - ROUTED_MAP_SIZE_PIXELS)/2)
        _routed_map_right = np.int64((_draft_width + ROUTED_MAP_SIZE_PIXELS)/2)
        _routed_map_bottom = np.int64((_draft_height + ROUTED_MAP_SIZE_PIXELS)/2)

        self.routed_map_image = self.rotated_draft_image.crop((_routed_map_left, _routed_map_top, _routed_map_right, _routed_map_bottom))
        
        # Get the size of the image
        # _width, _height = self.routed_map_image.size
        # print(f"Routed map size: {_width} x {_height}")

    def publishFigureCv(self, image):
        cropped_array = np.array(image)         # Convert PIL Image to a numpy array
        cropped_array = cv2.cvtColor(cropped_array, cv2.COLOR_RGB2BGR)          # Convert RGB to BGR (OpenCV uses BGR by default)
        msg = self.bridge.cv2_to_imgmsg(cropped_array, encoding="passthrough")         # Convert the numpy array to a ROS Image message

        # Update the header
        msg.header.seq += 1        
        msg.header.stamp = rospy.Time.now()

        # Publish the image message
        ROUTED_MAP_PUBLISHER.publish(msg)

def main():
    gnss_receiver = GnssReceiver()
    imu_receiver = ImuReceiver()
    global_path_receiver = GlobalPathReceiver()
    robot_status = RobotStatusReceiver()

    while not rospy.is_shutdown():
        if global_path_receiver.is_new_global_path_message:
            global_path_receiver.checkNewGlobalPathMsg()
            if global_path_receiver.is_new_route:
                if global_path_receiver.first_route:
                    routed_map_visualizer = RoutedMapVisualizer(global_path_receiver.file_path, global_path_receiver.route)
                    routed_map_visualizer.initMap()
                    global_path_receiver.first_route = False

                else:
                    routed_map_visualizer.global_path_gps = global_path_receiver.route
                    routed_map_visualizer.removeGlobalPath()
                    routed_map_visualizer.setFigureSizeOfMapBoundRoute()
                    routed_map_visualizer.drawGlobalPath()

                global_path_receiver.is_new_route = False

        try: 
            if robot_status.robot_status_msg.delivery_state in [STORE_COMMING, CUSTOMER_COMMING] or robot_status.robot_status_msg.cruise_state == CHECK_POINT_COMMING:       
                robot_position_pixel_x, robot_position_pixel_y = routed_map_visualizer.getRobotPositionInPixel(gnss_receiver.lat, gnss_receiver.lon)
                routed_map_visualizer.getRoutedMap([robot_position_pixel_x, robot_position_pixel_y], imu_receiver.robot_orient_rad)
                routed_map_visualizer.publishFigureCv(routed_map_visualizer.routed_map_image)
            else:
                pass
        except:
            print("Exception.")
            pass

        ROUTED_MAP_PUB_RATE.sleep()

if __name__ == '__main__':
    try:
        main()
    except rospy.ROSInterruptException:
        pass
