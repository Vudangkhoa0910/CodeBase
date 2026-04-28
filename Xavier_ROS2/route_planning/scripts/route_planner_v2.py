#!/usr/bin/python3
# V23-perf: Thread limits BEFORE library imports (same pattern as AI node)
import os
os.environ.setdefault('OMP_NUM_THREADS', '1')
os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
os.environ.setdefault('MKL_NUM_THREADS', '1')

from os.path import expanduser
import rclpy, sys, logging, time
from rclpy.node import Node as RclpyNode
from ament_index_python.packages import get_package_share_directory
import math 
import xml.etree.ElementTree as ET
from PIL import Image
from threading import Thread
import numpy as np
import utm
import osmnx as ox
import networkx as nx
from scipy.spatial import cKDTree
from scipy.ndimage import uniform_filter1d  # V23-perf: module-level import (was inside method)
from sensor_msgs.msg import NavSatFix
from sensor_msgs.msg import Imu
from geometry_msgs.msg import Vector3
from nav_msgs.msg import Odometry
from cargobot_msgs.msg import RoutePlanningNew
from cargobot_msgs.msg import ServerCommand
from cargobot_msgs.msg import DeliveryState
from cargobot_msgs.msg import CruiseState
from cargobot_msgs.msg import OperationState, CollectData, GlobalPath, Node, MapStatus
from std_msgs.msg import Int8

# Define constant variables:
ROBOT_RADIUS = 0.4

GPS_ACCEPTABLE_THRES = 2.0      # in meter

THRESHOLD_DISTANCE_NODE_AVAILABLE = 100.0     # radius (in meter) in that location is considered as available
THRESHOLD_DISTANCE_NODE_REACH = 10.0       # in meter


DEACTIVATE = 0
CRUISE     = 1
DEVELOPER  = 2
DELIVERY   = 3

FILE_PATH = None
MAP = None
TREE = None
ROOT = None

# KDTree cache for nearest_node lookup (replacement for ox.nearest_nodes that needs scikit-learn)
_MAP_KDTREE = None
_MAP_NODES = None

def _nearest_node(graph, lon, lat):
    """
    Find nearest node in graph to (lon, lat) using scipy KDTree.
    Replacement for ox.nearest_nodes() which requires scikit-learn on unprojected graph.
    """
    global _MAP_KDTREE, _MAP_NODES
    if _MAP_KDTREE is None:
        _MAP_NODES = list(graph.nodes())
        # Build KDTree using (lat, lon) order
        coords = np.array([(graph.nodes[n]['y'], graph.nodes[n]['x']) for n in _MAP_NODES])
        _MAP_KDTREE = cKDTree(coords)
    _, idx = _MAP_KDTREE.query([lat, lon])
    return _MAP_NODES[idx]

# Coordinates in UTM
zone_number = 49
zone_letter = 'Q'

# ---------------------------LOG-----------------------------------
current_path = os.path.dirname(os.path.realpath(__file__))


# ----------------------------------------------------------------------------------------------------------------
# --------------------------------------------- INDEPENDENT FUNCTION ---------------------------------------------
# ----------------------------------------------------------------------------------------------------------------

def getDistance(A_utm, B_utm):
    """
    Get distance in meter from point A to point B
    """
    distance = np.sqrt((A_utm['x'] - B_utm['x']) ** 2 + (A_utm['y'] - B_utm['y']) ** 2)
    return distance
    
def getAngle(A_utm, B_utm):
    """
    Get angle of the vector (from point A to point B) with respect to x-axis ( -Pi  to Pi)
    """
    delta_y = np.float32(B_utm['y'] - A_utm['y'])
    delta_x = np.float32(B_utm['x'] - A_utm['x'])
    return np.arctan2(delta_y, delta_x)

def getValidAngle(angle):
        """
        Return angle in range -pi to pi radians
        """
        return np.arctan2(np.sin(angle), np.cos(angle))


def gpsToUtm(gps):
    """
    Convert from GPS to UTM coordinate
    """
    
    __location_utm = utm.from_latlon(gps['lat'], gps['long'])
    location_utm = {'x': __location_utm[0], 'y': __location_utm[1]}
    return location_utm

def utm_to_gps(easting, northing, zone_number, zone_letter):
    # Define the UTM projection
    #utm_proj = Proj(proj='utm', zone=zone_number, ellps='WGS84', datum='WGS84', units='m')
    try:
        lat, lon = utm.to_latlon(easting, northing, zone_number, zone_letter)

        # Convert UTM to GPS coordinates
        #lon, lat = utm_proj(easting, northing, inverse=True)

        return lat, lon
    except Exception as E:
        pass  # print(E), print("easting, northing", easting, northing)

def euler_from_quaternion(x, y, z, w):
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
    
    return roll_x, pitch_y, yaw_z  # in radians


# ----------------------------------------------------------------------------------------------------------------
# ------------------------------------------------ SENSOR CALLBACK -----------------------------------------------
# ----------------------------------------------------------------------------------------------------------------

class GnssReceiver:
    """
    Class for GNSS device
    Convert from (lat, long) coordinate to UTM coordinate
    """
    def __init__(self, node):
        self.lat = 0
        self.long = 0
        self.error = 0.0

        self.utm_zone = '48Q'
        self.utm_east = 0
        self.utm_north = 0
        self.current_gps = {'lat': 20.9608839, 'long': 105.7452849}
        self.current_utm = {'x': 0.0, 'y': 0.0}
        # Subscribe to EKF-filtered GPS (same as ROS1)
        self.gnss_sub = node.create_subscription(NavSatFix, '/ekf/gps/filtered', self.gnss_callback, 1)

    def gnss_callback(self, data):
        """ 
        Receive GNSS data from ublox_node
        """
        self.lat = data.latitude
        self.long = data.longitude
        self.error = (data.position_covariance[0] + data.position_covariance[4]) * 0.5

        self.current_gps = {'lat': self.lat, 'long': self.long}
        utm_conversion = utm.from_latlon(self.lat, self.long)
        utm_east = utm_conversion[0]
        utm_north = utm_conversion[1]
        self.current_utm = {'x': utm_east, 'y': utm_north}

class ImuReceiver:
    def __init__(self, node):
        self.w = 0.0
        self.x = 0.0
        self.y = 0.0
        self.z = 0.0
        self.robot_orient_degree = 0.0    
        self.yaw = 0.0
        self.imu_sub = node.create_subscription(Imu, '/imu/data', self.imu_callback, 1)  # V23-perf: depth=1

    def imu_callback(self, data):
        """
        Topic "/imu/mag" return orientation in vector with:
            x: to the North
            y: to the East
        Conversion is needed to transform magnetic-orientation to "earth coordinate"
        Return angle from -180 to 180 degree 
        lane_follow_cmd
        """
        self.w = data.angular_velocity.z          # angular velocity z (same as ROS1)
        self.acc = data.linear_acceleration.x    # linear acceleration x (same as ROS1)
        self.x = data.orientation.x
        self.y = data.orientation.y
        self.z = data.orientation.z
        # V22-perf: compute yaw ONCE (robot_orient_degree and yaw were identical)
        yaw = euler_from_quaternion(self.x, self.y, self.z, data.orientation.w)[2]
        self.robot_orient_degree = yaw
        self.yaw = yaw

        # print("robot_orient_degree: ", self.robot_orient_degree)
        

# ----------------------------------------------------------------------------------------------------------------
# ------------------------------------------------ OPEN STREET MAP -----------------------------------------------
# ----------------------------------------------------------------------------------------------------------------

# Class for OpenStreetMap
# Generate route(node id array) from current node to destination node
#
class OsmPlanner:
    def __init__(self, node):
        self.current_gps = {'lat': 105.7452849, 'long': 105.7452849}
        self.current_utm = {'x': 0.0, 'y': 0.0}

        self.store_location = Vector3()
        self.store_gps = {'lat': 0.0, 'long': 0.0}
        self.store_utm = {'x': 0.0, 'y': 0.0}

        self.customer_location = Vector3()
        self.customer_gps = {'lat': 0.0, 'long': 0.0}
        self.customer_utm = {'x': 0.0, 'y': 0.0}

        self.is_node_near_robot = 0
        self.is_node_near_store = 0
        self.is_node_near_customer = 0

        self.path_from_robot_to_store = []
        self.path_from_store_to_customer = []
        self.path_from_robot_to_customer = []
        self.path_from_customer_to_store = []

        self.is_path_to_store = 0
        self.is_path_to_customer = 0
        self.route_check = 0
        self.delivery_state = 1
        self.map_old = None
        self.file_path = None
        self.osm = None
        self.map_name = None

        self._node = node   # lưu để dùng get_logger() trong _load_map
        self._cmd_session = 0  # tăng mỗi khi store_gps thay đổi → RoutePlanner biết có order mới
        self.server_cmd_sub = node.create_subscription(ServerCommand, '/server_cmd', self.server_command_callback, 10)
    
    # Get customer location

    def get_map_name(self):
        return self.map_name

    # Map name aliases: server may send different variants → normalize to folder name
    MAP_ALIASES = {
        'OCP': 'OCP', 'OCP3': 'OCP', 'ocp': 'OCP', 'ocp3': 'OCP', 'ECOPARK': 'OCP', 'EcoPark': 'OCP',
        'ECO': 'ECO', 'eco': 'ECO',
        'PNK': 'PNK', 'pnk': 'PNK', 'PHENIKAA': 'PNK', 'Phenikaa': 'PNK',
    }

    def _load_map(self, map_emb):
        """
        Load OSM map by name. Only reloads if map_emb differs from current.
        map_old is updated ONLY after a successful load.
        Supports aliases: OCP3 → OCP, Phenikaa → PNK, etc.
        """
        if not map_emb or map_emb.strip() == "":
            return
        # Normalize via alias table; fallback to original if not in table
        map_emb = self.MAP_ALIASES.get(map_emb, map_emb)
        if self.map_old == map_emb:
            return  # Already loaded

        global FILE_PATH, MAP, TREE, ROOT, _MAP_KDTREE, _MAP_NODES
        try:
            pkg_share = get_package_share_directory('route_planning')
            file_path = os.path.join(pkg_share, 'map', map_emb, 'map.osm')
            # Bug 1 fix: kiểm tra file tồn tại TRƯỚC khi load — tránh crash +
            # tránh map_old bị set thành tên map lỗi (khiến các lần sau bỏ qua reload)
            if not os.path.exists(file_path):
                self._node.get_logger().error(
                    f'[MAP] File not found: {file_path} — map \'{map_emb}\' NOT loaded. '
                    f'map_old remains: {self.map_old!r}')
                return   # map_old KHÔNG bị cập nhật → lần sau vẫn thử reload
            FILE_PATH = file_path
            MAP = ox.graph_from_xml(FILE_PATH, simplify=False)
            TREE = ET.parse(FILE_PATH)
            ROOT = TREE.getroot()
            self.map_name = map_emb
            _MAP_KDTREE = None   # Reset KDTree cache for the new map
            _MAP_NODES = None
            self.map_old = map_emb  # Bug 3: chỉ cập nhật SAU KHI load thành công
            self._node.get_logger().info(f"[MAP] Loaded map: '{map_emb}' from {FILE_PATH}")
        except Exception as e:
            # Bug 2 fix: dùng get_logger() thay vì print() → hiển thị đúng trong ros2 launch
            # map_old KHÔNG bị cập nhật → lần sau vẫn thử reload
            self._node.get_logger().error(f"[MAP] Failed to load map '{map_emb}': {e}")

    def server_command_callback(self, data):
        try:
            __store_gps = data.store_location
            __customer_gps = data.customer_location
            map_emb = getattr(data, 'emb_map', '') or ''

            # Track changes to bump session and clear cached paths
            _changed = False
            _has_payload = False

            if __store_gps.x != 0. and __store_gps.y != 0.:
                _has_payload = True
                _new_store = {'lat': __store_gps.x, 'long': __store_gps.y}
                if _new_store != self.store_gps:
                    _changed = True
                    self._node.get_logger().info(
                        f"[SERVER_CMD] store_gps updated: {self.store_gps} → {_new_store}")
                self.store_gps = _new_store
            self.store_utm = gpsToUtm(self.store_gps)

            if __customer_gps.x != 0. and __customer_gps.y != 0.:
                _has_payload = True
                _new_customer = {'lat': __customer_gps.x, 'long': __customer_gps.y}
                if _new_customer != self.customer_gps:
                    _changed = True
                    self._node.get_logger().info(
                        f"[SERVER_CMD] customer_gps updated: {self.customer_gps} → {_new_customer}")
                self.customer_gps = _new_customer
            self.customer_utm = gpsToUtm(self.customer_gps)

            if map_emb:
                # Normalize and load map; _load_map updates map_old only on success
                prev_map = self.map_name
                self._load_map(map_emb)
                if self.map_name != prev_map:
                    _changed = True
            else:
                pass  # map not provided; keep current

            # Bump session on ANY change (store or customer or map) to force fresh routing
            if _changed or _has_payload:
                self._cmd_session += 1
                # Clear cached paths so new order never reuses old leg
                self.path_from_robot_to_store = []
                self.path_from_store_to_customer = []
                self.path_from_robot_to_customer = []
                self.path_from_customer_to_store = []
                self.route_check = 0
                self._node.get_logger().info(
                    f"[SERVER_CMD] session={self._cmd_session} map={self.map_name!r} (paths cleared)")
        except Exception as e:
            pass  # print(f"[ERROR] server_command_callback: {e}")


    # Get shortest path from current node to destination node
    def checkRouteDelivery(self, current_gps):
        if not MAP:
            # print('[WARN] checkRouteDelivery: MAP not loaded yet (map_name=%s)' % self.map_name)
            return 1
        # print(f'[DEBUG] checkRouteDelivery: robot={current_gps}, store={self.store_gps}, customer={self.customer_gps}')
        route_check_robot_to_store, self.path_from_robot_to_store = self.checkRoute(current_gps, self.store_gps)
        route_check_store_to_customer, self.path_from_store_to_customer = self.checkRoute(self.store_gps, self.customer_gps)
        # print("route_check_robot_to_store: ", route_check_robot_to_store)
        # print("route_check_store_to_customer: ", route_check_store_to_customer)
        self.route_check = 1 + np.uint8(route_check_robot_to_store > 1 and route_check_store_to_customer > 1)
        # print(f'[INFO] checkRouteDelivery result: route_check={self.route_check}')
        return self.route_check
            
    def checkRouteCruise(self, current_gps):
        if not MAP:
            # print('[WARN] checkRouteCruise: MAP not loaded yet (map_name=%s)' % self.map_name)
            return 1
        # print(f'[DEBUG] checkRouteCruise: robot={current_gps}, store={self.store_gps}')
        route_check_robot_to_store, self.path_from_robot_to_store = self.checkRoute(current_gps, self.store_gps)
        self.route_check = 1 + np.uint8(route_check_robot_to_store > 1)
        # print(f'[INFO] checkRouteCruise result: route_check={self.route_check} (raw={route_check_robot_to_store})')
        return self.route_check
    
    def checkRouteStore(self, current_gps):
        if not MAP:
            # print('[WARN] checkRouteStore: MAP not loaded yet')  # CPU opt
            return 1
        route_check_robot_to_store, self.path_from_robot_to_store = self.checkRoute(current_gps, self.store_gps)
        self.route_check = 1 + np.uint8(route_check_robot_to_store > 1)
        return self.route_check
    
    def checkRouteCustomer(self, current_gps):
        if not MAP:
            # print('[WARN] checkRouteCustomer: MAP not loaded yet')  # CPU opt
            return 1
        route_check_robot_to_customer, self.path_from_robot_to_customer = self.checkRoute(current_gps, self.customer_gps)
        self.route_check = 1 + np.uint8(route_check_robot_to_customer > 1)
        return self.route_check

    def checkRoute(self, A, B):
        # Guard: reject obviously invalid GPS coordinates (default/unset values)
        if A is None or B is None:
            # print('[WARN] checkRoute: GPS not ready (None)')  # CPU opt
            return 1, []
        if A.get('lat', 0) == 0.0 or A.get('long', 0) == 0.0:
            # print(f'[WARN] checkRoute: invalid A GPS {A}')  # CPU opt
            return 1, []
        if B.get('lat', 0) == 0.0 or B.get('long', 0) == 0.0:
            # print(f'[WARN] checkRoute: invalid B GPS (destination not set) {B}')  # CPU opt
            return 1, []

        A_node = _nearest_node(MAP, A['long'], A['lat'])
        A_utm = gpsToUtm(A)
        A_node_gps = {'lat': MAP.nodes[A_node]['y'], 'long': MAP.nodes[A_node]['x']}
        A_node_utm = gpsToUtm(A_node_gps)
        A2node_dist = getDistance(A_utm, A_node_utm)

        B_node = _nearest_node(MAP, B['long'], B['lat'])
        B_utm = gpsToUtm(B)
        B_node_gps = {'lat': MAP.nodes[B_node]['y'], 'long': MAP.nodes[B_node]['x']}
        B_node_utm = gpsToUtm(B_node_gps)
        B2node_dist = getDistance(B_utm, B_node_utm)
        # V22-perf: removed bare print — use ROS2 logger if needed for debugging
        # self._node.get_logger().debug(f'checkRoute A2node={A2node_dist:.1f}m B2node={B2node_dist:.1f}m')
        try:
            path_from_A_to_B = nx.shortest_path(MAP, A_node, B_node, weight='length')   
        except Exception as E:
            # print(E)  # CPU opt
            return 1, []


        is_node_near_A = np.uint8(A2node_dist < THRESHOLD_DISTANCE_NODE_AVAILABLE)
        is_node_near_B = np.uint8(B2node_dist < THRESHOLD_DISTANCE_NODE_AVAILABLE)
        is_path_A_to_B = np.uint8(np.size(path_from_A_to_B) > 0)
        
        return 1 + np.uint8(is_node_near_A and is_node_near_B and is_path_A_to_B), path_from_A_to_B

# ----------------------------------------------------------------------------------------------------------------
# ------------------------------------------------- ROUTE PLANNER ------------------------------------------------
# ----------------------------------------------------------------------------------------------------------------

class RoutePlanner(RclpyNode):
    """
    Main class for planning route and navigate Robot
    The reference coordinate is UTM as 'earth' frame (x: to-the-East, y: to-the-North)
      - Get current position
      - Get next Node location as destination to go
      - Create 'destination_vector' from current position to destination position
          --> Determine positive 'angle_to_next_node' from x-axis to 'destination_vector'
      - Create 'orientation_vector' of robot
          --> Determine positive 'current_orient' from x-axis to 'orientation_vector'
      - Compare (current_orient - angle_to_next_node) with THRESHOLD_ANGLE
          --> If exceed, stop robot and change direction
    
    """
    def __init__(self):
        super().__init__('route_planner_node')
        self.osm_planner = OsmPlanner(self)
        self.gnss_receiver = GnssReceiver(self)
        self.imu_receiver = ImuReceiver(self)
        self.high_cmd_msg = Int8()
        self.global_path_gps_msg = GlobalPath()
        self.map_status_msg = MapStatus()
        # Create Route planner node
        
        self.collect_data_gps_msg = CollectData()
        self.route_planner_msg = RoutePlanningNew()
        self.collect_data_gps_msg = CollectData()
        self.route_plan_publisher = self.create_publisher(RoutePlanningNew, 'route_planner', 10)
        # V23-perf: QoS depth=1 for state topics (only latest state matters)
        self.delivery_state_sub = self.create_subscription(DeliveryState, '/delivery_state', self.delivery_state_callback, 1)
        self.cruise_state_sub = self.create_subscription(CruiseState, '/cruise_state', self.cruise_state_callback, 1)
        self.operation_state_sub = self.create_subscription(OperationState, '/operation_state', self.operation_mode_callback, 1)

        self.pub_map_status = self.create_publisher(MapStatus, 'map_status', 10)
        self.pub_global_path_gps = self.create_publisher(GlobalPath, 'global_path_gps', 10)
        self.reset_flag = True
        
        self.operation_mode = DEACTIVATE
        self.path_to_goal = []
        self.path_offset_to_goal = []
        self.global_path_gps = []
        self.waypoints_offset = []
        self.waypoints_gps = []
        self.width_paths = []
        self.waypoints = []
        # Bug 4 fix: khởi tạo trước reset_variables() vì hàm đó gọi _cancel_navigation_timer()
        self._navigation_timer = None
        self._nav_timer_sig = None
        self.reset_variables()
        # session tracking: tăng trong server_command_callback khi GPS được cập nhật lần đầu
        self._route_checked_session = 0  # session mà checkRouteDelivery đã chạy lần cuối
        
        # Create timer at 5Hz (same as ROS1 Rate(5))
        self.main_timer = self.create_timer(0.2, self.planRoute)  # 5Hz — match ROS1

        # Odometry subscriber for dead reckoning (same as ROS1)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odomCallback, 1)  # V23-perf: depth=1

        # Load default map on startup via ROS2 parameter (so route planning works even
        # before the web server sends emb_map in a ServerCommand message)
        self.declare_parameter('map_name', 'OCP')
        default_map = self.get_parameter('map_name').get_parameter_value().string_value
        if default_map:
            self.get_logger().info(f'Loading startup map: {default_map}')
            self.osm_planner._load_map(default_map)
        
    def points_utm_new(self, path):
        points = []

        for i in range(len(path)):
            __utm = utm.from_latlon(MAP.nodes[path[i]]['y'], MAP.nodes[path[i]]['x'])
            points.append({'x': __utm[0], 'y': __utm[1]})
        return points


    def reset_variables(self):
        self.delivery_state = 0
        self.cruise_state = 0
        self.destination = 0    # None,   1: Store,   2: Customer,   3: Gara
        self.moving_state = 0   # 0: None,   1: Coming,   2: Arrived
        self.return_package = False
        self.high_cmd = 0  

        self.gps_error = 0.
        self.gps_inaccurate = 0

        self.velocity_angular_z = 0.
        self.velocity_linear_x = 0.

        # Current location
        self.current_utm = 0.
        self.current_orient = 0.

        # Navigation information
        self.next_node_utm = 0.
        self.angle_to_next_node = 0.
        self.angle_to_path = 0.
        self.distance_to_next_node = 0.
        self.distance_to_current_path = 0.
        self.current_path_angle = 0.
        self.stanley_angle_left = 0.
        self.stanley_angle_right = 0.

        # Current localization signals
        self.route_plan_ready = 1
        self.is_reached_node = 0
        self.enable_route_change_direct = 0.0
        self.is_wrong_direct = 0
        self.service = 0
        self.width = 0.0
        self.nearest_node_orient = 0

        # Navigation timer tracking (prevent timer accumulation)
        # Bug 1 fix: gọi _cancel_navigation_timer() THAY VÌ gán None trực tiếp
        # → ROS2 timer object được huỷ đúng cách, tránh zombie timer tiếp tục fire
        self._cancel_navigation_timer()   # huỷ timer cũ (cruise) nếu đang chạy
        self._nav_arrived = False   # True when navigation_step confirms robot reached goal

        # Bug 3 fix: xoá path cũ từ cruise → tránh delivery dùng route sai
        # nếu checkRouteStore/Delivery fail, path sẽ là [] thay vì path cruise cũ
        self.osm_planner.path_from_robot_to_store    = []
        self.osm_planner.path_from_store_to_customer = []
        self.osm_planner.path_from_robot_to_customer = []
        self.osm_planner.path_from_customer_to_store = []
        self.osm_planner.route_check = 1

        # Turn detection parameters (same as ROS1)
        self.turn_hold_distance = 5.0
        self.lookahead_dist = 8.0
        self.nearest_index = -1
        self.last_high_cmd = 0
        self.last_turn_index = -1
        self.last_turn_hold_index = -1
        self.in_turn = False

        # Dead reckoning / location fusion (same as ROS1)
        self.crr_location = None      # Current location used for planning (GPS or dead-reckoned)
        self.latest_location = None   # Last trusted GPS location
        self.mode = "normal"          # "normal" (GPS OK) or "hlc" (dead reckoning)
        self.hlc_threshold = 0.5      # GPS error threshold in meters; above this → dead reckoning
        self.odom_theta = 0.0         # Integrated heading from odometry
        self._last_dead_reckon_update = None


    def delivery_state_callback(self, data):
        """
        Delivery state:
          0: Undefined state
          1: Order Waiting
          2: Order Received
          3: Route Available
          4: Store Coming
          5: Store Arrived
          6: Package Sent
          7: Customer Coming
          8: Customer Arrived
          9: Customer Encountered
          10: Package Delivered
          101: Route Unavailable
        
        """
        if self.delivery_state != data.delivery_state_monitor:
            self._state_changed = True
            # Bug 4 fix: khi chuyển về state 1 (waiting order), reset session counter
            # → đảm bảo state 2 sẽ đợi ServerCommand mới trước checkRouteDelivery
            if data.delivery_state_monitor == 1:
                self._route_checked_session = 0
            # Reliable _nav_arrived reset on entering navigation states (4=store, 7=customer).
            # Timer-loop resets in state 3/6 are normally sufficient, but if the server
            # transitions 2→3→4 without waiting for our publish, the timer may not fire
            # state 3 before state 4 checks _nav_arrived.  Resetting here in the callback
            # guarantees a clean slate regardless of server timing.
            if data.delivery_state_monitor in (4, 7):
                self._nav_arrived = False
                self._cancel_navigation_timer()
        self.delivery_state = data.delivery_state_monitor
        self.osm_planner.delivery_state = data.delivery_state_monitor
    
    def cruise_state_callback(self, data):
        """
        Delivery state:
          0: Undefined state
          1: Order Waiting
          2: Order Received
          3: Route Available
          4: Store Coming
          5: Store Arrived
          101: Route Unavailable
        
        """
        if self.cruise_state != data.cruise_state_monitor:
            self._state_changed = True
            # Same pattern as delivery: reset nav state on entering state 4 (checkpoint coming)
            if data.cruise_state_monitor == 4:
                self._nav_arrived = False
                self._cancel_navigation_timer()
        self.cruise_state = data.cruise_state_monitor
    
    def operation_mode_callback(self, msg):
        if self.operation_mode != msg.operation_mode_state:
            self._state_changed = True
            # Bug 2 fix: khi chuyển sang DELIVERY từ bất kỳ mode nào,
            # reset map_old → _load_map sẽ reload map dù cùng tên với cruise.
            # Đảm bảo delivery session luôn dùng map đúng từ ServerCommand mới nhất.
            if msg.operation_mode_state == DELIVERY:
                self.osm_planner.map_old = None
                self.get_logger().info(
                    '[MODE→DELIVERY] map_old reset — will reload map from next ServerCommand')
        self.operation_mode = msg.operation_mode_state

    def odomCallback(self, msg):
        """Odometry callback: store latest velocities (same as ROS1)."""
        self.velocity_linear_x = msg.twist.twist.linear.x
        self.velocity_angular_z = msg.twist.twist.angular.z

    def update_location(self):
        """
        Update crr_location based on GPS accuracy (ported from ROS1).
        - Normal mode (error < hlc_threshold): use GPS directly.
        - HLC mode (error >= hlc_threshold): dead reckoning via odometry.
        """
        if self._last_dead_reckon_update is None:
            self._last_dead_reckon_update = self.get_clock().now()

        gps_error = self.gnss_receiver.error
        if gps_error < self.hlc_threshold:
            self.crr_location = self.gnss_receiver.current_gps.copy()
            self.latest_location = self.crr_location.copy()
            self.mode = "normal"
            self._last_dead_reckon_update = self.get_clock().now()
        else:
            # Dead reckoning via odometry
            now = self.get_clock().now()
            dt = (now - self._last_dead_reckon_update).nanoseconds * 1e-9
            self._last_dead_reckon_update = now

            if self.latest_location is None:
                self.latest_location = self.gnss_receiver.current_gps.copy()
            if self.crr_location is None:
                self.crr_location = self.latest_location.copy()

            velocity_threshold = 0.005  # m/s
            if abs(self.velocity_linear_x) > velocity_threshold:
                self.crr_location = self._update_location_using_odom(self.crr_location, dt)
                # Sync current_utm with dead-reckoned position
                utm_conversion = utm.from_latlon(self.crr_location['lat'], self.crr_location['long'])
                self.gnss_receiver.current_utm = {'x': utm_conversion[0], 'y': utm_conversion[1]}
            self.mode = "hlc"

    def _update_location_using_odom(self, last_location, dt):
        """
        Dead reckoning using odometry (linear + angular velocity).
        Returns updated {'lat', 'long'} dict. (Ported from ROS1)
        """
        velocity = self.velocity_linear_x
        angular_velocity = self.velocity_angular_z
        self.odom_theta += angular_velocity * dt

        last_utm = utm.from_latlon(last_location['lat'], last_location['long'])
        dx = velocity * np.cos(self.odom_theta) * dt
        dy = velocity * np.sin(self.odom_theta) * dt
        new_x = last_utm[0] + dx
        new_y = last_utm[1] + dy

        new_lat, new_lon = utm.to_latlon(new_x, new_y, last_utm[2], last_utm[3])
        return {'lat': new_lat, 'long': new_lon}


    def check_road_service(self, pre_node_id, target_node_id):
        """
        Check service of road
        """
        service = 0
        edge = MAP.edges[pre_node_id, target_node_id, 0]
        if 'service' in edge:
            if len(edge['service']) <= 1:
                service = int(edge['service'])
        return service

    
    def width_of_path(self, pre_node_id, target_node_id):
        """
        Return Width of Path
        """
        edge = MAP.edges[pre_node_id, target_node_id, 0]
        width = 0 
        if 'width' in edge :
            try:
                width = float(edge['width'])
            except Exception as e:
                width = 4.0
        return width
    
    
    def nextnode_in_front_of_robot(self, next_node, next_node_orient, robot_position):
        """ Check Next node in front of Robot or Not """
        angle_next_node_to_robot = getAngle(next_node, robot_position)
        # print(" Front _robot: ", np.rad2deg(abs(angle_next_node_to_robot - next_node_orient)))
        if abs(angle_next_node_to_robot - next_node_orient) > math.pi/2:
            return True
        return False
    
    def calc_nearest_node(self, robot_pos, waypoint, index):
        """Return index of nearest point — V22-perf: NumPy vectorized."""
        if len(waypoint) == 0:
            return 0
        pts = np.array([[p['x'], p['y']] for p in waypoint])
        d = (pts[:, 0] - robot_pos['x'])**2 + (pts[:, 1] - robot_pos['y'])**2
        return int(np.argmin(d))
    
    def calc_target_point(self, robot_pos, waypoint, index):

        len_waypoint = len(waypoint)
        nearest_index = self.calc_nearest_node(robot_pos, waypoint, index)
        target_index = nearest_index + 2
        if target_index >= len_waypoint:
            target_index = len_waypoint - 1
        return target_index, nearest_index

    def is_goal(self, robot_pos, goal, width):
        d = np.sqrt((robot_pos['x'] - goal['x'])**2 + (robot_pos['y'] - goal['y'])**2)
        if width/2.0 < THRESHOLD_DISTANCE_NODE_REACH:
            r = THRESHOLD_DISTANCE_NODE_REACH
        else:
            r = width/2
        if d < r:
            return True
        return False
    def offset(self, list, widths):
        x_l = []
        y_l = []
        x_r = []
        y_r = []
        x = []
        y = []
        points_right = []
        l = len(list)
        widths.insert(0, widths[0])
      
        for i in range(l):
            
            offset = widths[i] / 2
          
            alpha1 = 0.0
            alpha2 = 0.0
            alpha_r_of = 0.0
            alpha_l_of = 0.0
            l = len(list)
            if i == 0:
                alpha2 = math.atan2(list[i+1][1] - list[i][1], list[i+1][0] - list[i][0])
                alpha1 = alpha2
            elif i == l - 1:
                alpha1 = math.atan2(list[i][1] - list[i-1][1], list[i][0] - list[i-1][0])
                alpha2 = alpha1
            else:
                alpha1 = math.atan2(list[i][1] - list[i-1][1], list[i][0] - list[i-1][0])
                alpha2 = math.atan2(list[i+1][1] - list[i][1], list[i+1][0] - list[i][0])
            
            alpha_r_of = (alpha1 + alpha2) / 2 + math.pi / 2
            alpha_l_of = (alpha1 + alpha2) / 2 - math.pi / 2
            if widths[i]:
                x1_r = list[i][0] + offset / math.cos((alpha2 - alpha1) / 2) * math.cos(alpha_r_of)
                y1_r = list[i][1] + offset / math.cos((alpha2 - alpha1) / 2) * math.sin(alpha_r_of)

                x1_l = list[i][0] + offset / math.cos((alpha2 - alpha1) / 2) * math.cos(alpha_l_of)
                y1_l = list[i][1] + offset / math.cos((alpha2 - alpha1) / 2) * math.sin(alpha_l_of)
            else:
               
                x1_r = list[i][0] 
                y1_r = list[i][1] 

                x1_l = list[i][0]
                y1_l = list[i][1] 
            if x1_l and y1_l:
                points_right.append([x1_l , y1_l])
            else:
                pass 
            if  1:
                x.append(list[i][0])
                y.append(list[i][1])
            x_r.append(x1_r)
            y_r.append(y1_r)
            x_l.append(x1_l)
            y_l.append(y1_l)
        

        #self.plot(x_l,y_l,x,y)
        #return(points_right)
        return points_right

    def service_of_path(self, pre_node_id, target_node_id):
        """
        Return Width of Path
        """
        edge = MAP.edges[pre_node_id, target_node_id, 0]
        service = 0 
        if 'service' in edge :
                service = float(edge['service'])
        return  service
    
    def divide_into_spaced_segments(self, path, widths, services):
        path_divided = []
        width_divided = []
        service_divided = []

        # Calculate the length of the line segment AB
        for cout in range(len(path) - 1):
            
            point_A = np.array([path[cout][0], path[cout][1]])  # [x, y] coordinates of point A
            point_B = np.array([path[cout+1][0], path[cout+1][1]])  # [x, y] coordinates of point B
            line_length = np.linalg.norm(point_B - point_A)

            # Calculate the direction vector of the line segment AB
            direction_vector = (point_B - point_A) / line_length

            # Subdivide the line into equal segments 1 meter apart
            segment_length = 1

            num_segments = int(line_length / segment_length)

            # Create the coordinates for the line segments
            if num_segments < 50:
                for i in range(num_segments + 1):
                    if (point_A[0] + i * direction_vector[0] * segment_length) > 0 and (point_A[1] + i * direction_vector[1] * segment_length) > 0:
                        path_divided.append([point_A[0] + i * direction_vector[0] * segment_length, point_A[1] + i * direction_vector[1] * segment_length])
            else:
                
                if point_A[0] > 0 and point_A[1] > 0:
                    path_divided.append([point_A[0], point_A[1]])
        return path_divided
    
    def calculate_distance(self, point1, point2):
        # Calculate Euclidean distance between two points
        return math.sqrt((point2[0] - point1[0])**2 + (point2[1] - point1[1])**2)

    def calculate_distance_v1(self, point1, point2):
        # Calculate Euclidean distance between two points
        return math.sqrt((point2[0] - point1[0])**2 + (point2[1] - point1[1])**2)

    def find_nearest_point(self, target_point, point_list):
        nearest_distance = float('inf')  # Set initial distance to infinity
        nearest_point = None
        nearest_index = None

        for index, point in enumerate(point_list):
            distance = self.calculate_distance(target_point, point)
            if distance < nearest_distance:
                nearest_distance = distance
                nearest_point = point
                nearest_index = index

        return nearest_point, nearest_distance, nearest_index

    def check_point_near(self, points):
        target_point = self.gnss_receiver.current_utm
        a, b, c = self.find_nearest_point(target_point, points)
        return a, c, b

    def points_utm(self, gps):
        points = []
        for i in range(len(gps)):
            __utm = utm.from_latlon(gps[i][0], gps[i][1])
            point = [__utm[0], __utm[1]]
            if __utm[0] > 0 and __utm[1] > 0:
                points.append(point)
            else:
                pass
        return points
            
    def list_points(self, path):
        # print(path)
        coords = []
        widths = []
        services = []
        i = 0
        node_old = 0
        for node in path:
            node_coords_gps = (MAP.nodes[node]['y'], MAP.nodes[node]['x'])   
            coords.append(node_coords_gps)
            if i:
                width = self.width_of_path(node_old, node)
                if width == None:
                    widths.append(0)
                else:
                    widths.append(width)
            i = i + 1
            node_old = node 

        coords_utm = self.points_utm(coords) 
        points_utm_offset = self.offset(coords_utm, widths)
        points_utm_offset_return = []
        for coord in points_utm_offset:
            if coord[0] > 0 and coord[1] > 0:
                points_utm_offset_return.append({"x": coord[0], "y": coord[1]})

        return points_utm_offset_return, widths
    
    def calculate_distance(self, point1, point2):
        # Calculate Euclidean distance between two points
        return math.sqrt((point2['x'] - point1['x'])**2 + (point2['y'] - point1['y'])**2)

    def find_nearest_point(self, target_point, point_list):
        nearest_distance = float('inf')  # Set initial distance to infinity
        nearest_point = None
        nearest_index = None

        for index, point in enumerate(point_list):
            distance = self.calculate_distance(target_point, point)
            if distance < nearest_distance:
                nearest_distance = distance
                nearest_point = point
                nearest_index = index
        
        return nearest_point, nearest_distance, nearest_index

    
    def publish_global_path_gps(self, global_path_utm):
        # ROS1-exact: convert UTM offset path to GPS nodes and publish directly.
        # No prepend/append of robot position — path is OSM node-based (same as ROS1).
        self.global_path_gps = [utm_to_gps(node_utm['x'], node_utm['y'], zone_number, zone_letter) for node_utm in global_path_utm]
        self.global_path_gps_msg.routes = []
        if len(self.global_path_gps):
            for point_gloal_path_gps in self.global_path_gps:
                self.global_path_gps_msg.routes.append(Node(longitude = point_gloal_path_gps[1], latitude = point_gloal_path_gps[0] ))
            map_name = self.osm_planner.get_map_name()
            self.global_path_gps_msg.map_name =  map_name
            self.pub_global_path_gps.publish(self.global_path_gps_msg)

    def check_point_near(self, points):
        target_point = self.gnss_receiver.current_utm
        a, b, c = self.find_nearest_point(target_point, points)
        return a, c, b
    

    def distance_to_goal(self, robot_pos, goal):
        return np.sqrt((robot_pos['x'] - goal['x'])**2 + (robot_pos['y'] - goal['y'])**2)
        
    def _cancel_navigation_timer(self):
        """Cancel existing navigation timer if any."""
        if self._navigation_timer is not None:
            try:
                self._navigation_timer.cancel()
                self.destroy_timer(self._navigation_timer)
            except Exception:
                pass
            self._navigation_timer = None
            self._nav_timer_sig = None

    def navigation(self, path_to_destination, state, operation_mode):
        """
        In certain route, navigate robot from node to node.
        Uses a single 5Hz timer (same rate as ROS1). Guards against
        creating duplicate timers when called repeatedly for the same route.
        """ 
        if len(path_to_destination) < 2:
            return

        # Avoid creating duplicate timers for the same route/state
        route_sig = (tuple(path_to_destination), state, operation_mode)
        if self._nav_timer_sig == route_sig and self._navigation_timer is not None:
            return  # Timer already running for this exact route

        # Cancel any existing timer before creating a new one
        self._cancel_navigation_timer()
        self._nav_arrived = False  # Reset — new navigation starting

        self.waypoints_offset, self.width_paths = self.list_points(path_to_destination)
        robot_pos = self.gnss_receiver.current_utm
        waypoints = self.points_utm_new(path_to_destination)
        self.waypoints = waypoints
        nearest_index = self.calc_nearest_node(robot_pos, waypoints, 0)
        goal = waypoints[-1]
        goal_index = len(waypoints) - 1

        self._nav_timer_sig = route_sig
        # 5Hz timer — same rate as ROS1 navigation loop
        self._navigation_timer = self.create_timer(0.2, lambda: self.navigation_step(
            path_to_destination, waypoints, goal, goal_index, state, operation_mode
        ))

    def navigation_step(self, path_to_destination, waypoints, goal, goal_index, state, operation_mode):
        """
        Single step of navigation loop (5Hz, same as ROS1)
        """
        self.update_location()
        self.path_to_goal = path_to_destination
        robot_pos = self.gnss_receiver.current_utm
        nearest_index = self.calc_nearest_node(robot_pos, waypoints, 0)
        target_index, nearest_index = self.calc_target_point(robot_pos, waypoints, nearest_index)

        if len(waypoints) > 1 :
            goal_orient = getAngle(waypoints[-2], goal)
            if not self.nextnode_in_front_of_robot(goal, goal_orient, robot_pos) and (nearest_index == goal_index) and (self.distance_to_goal(robot_pos, goal) < THRESHOLD_DISTANCE_NODE_REACH) :
                self._nav_arrived = True   # Robot reached goal (passed/close)
                self._cancel_navigation_timer()
                return
        else:
            self._nav_arrived = True   # Path too short, consider arrived
            self._cancel_navigation_timer()
            return

        if self.operation_mode != operation_mode and self.operation_mode != DEACTIVATE and self.operation_mode != DEVELOPER:
            self._cancel_navigation_timer()
            return
        if (self.delivery_state != state and self.operation_mode == DELIVERY):
            self._cancel_navigation_timer()
            return
        if (self.cruise_state != state and self.operation_mode == CRUISE):
            self._cancel_navigation_timer()
            return

        width_path = 0.0
        if (self.is_goal(robot_pos, goal, width_path)):
            self._nav_arrived = True   # Robot reached goal (is_goal)
            self._cancel_navigation_timer()
            return

        next_node = waypoints[target_index]
        
        if target_index == 0 :
            upcoming_node = waypoints[target_index+1]
            next_node_orient = getAngle(next_node, upcoming_node)
        else :
            pre_node = waypoints[target_index-1]
            next_node_orient = getAngle( pre_node, next_node)
        
        nearest_node = waypoints[nearest_index]
        if nearest_index == 0 :
            upcoming_node = waypoints[nearest_index+1]
            self.service = self.check_road_service(path_to_destination[nearest_index], path_to_destination[nearest_index+1])
            nearest_node_orient = getAngle(nearest_node, upcoming_node)
            width_path = self.width_of_path(path_to_destination[nearest_index], path_to_destination[nearest_index+1])
        else :
            pre_node = waypoints[nearest_index-1]
            self.service = self.check_road_service(path_to_destination[nearest_index-1], path_to_destination[nearest_index])
            nearest_node_orient = getAngle( pre_node, nearest_node)
            width_path = self.width_of_path(path_to_destination[nearest_index-1], path_to_destination[nearest_index])
        
        self.nearest_node_orient = nearest_node_orient
        self.width = width_path
        # Use geometry-based turn detection (same as ROS1 primary algorithm)
        self.high_cmd = self.calculate_high_cmd_grok(waypoints, nearest_index)
        self.publish_map_status(self.high_cmd, self.service, width_path)
        self.publishRouteCommand() 
        self.publish_global_path_gps(self.waypoints_offset)

    def find_element_by_id(self, pre_node_id, target_node_id):
        edge = MAP.edges[pre_node_id, target_node_id, 0]
        element_id = int(edge["osmid"])
        # Find the element with the specified ID using XPath
        xpath_expression = f".//*[@id='{element_id}']"
        target_element = ROOT.find(xpath_expression)
        if target_element is not None:
            # Search for the 'layer' attribute within the element
            layer_tag = target_element.find("./tag[@k='layer']")
            if layer_tag is not None:
                layer_value = layer_tag.attrib['v']
                #print(f"Value of 'layer' tag for element with ID {element_id}: {layer_value}")
            else:
                layer_value = 0
                #print(f"No 'layer' tag found for element with ID {element_id}.")
        else:
            layer_value = 0
            #print(f"No element found with ID {element_id}.")
    
        return int(layer_value)

    def publish_map_status(self, high_cmd, service, width_path):
        try:
            self.map_status_msg.header.stamp = self.get_clock().now().to_msg()
            self.map_status_msg.service = service 
            self.map_status_msg.high_cmd = high_cmd 
            self.map_status_msg.width_of_path = width_path

            self.pub_map_status.publish(self.map_status_msg)
            
        except Exception as E:
            # print("1348 error", E)  # CPU opt
            return 0

    def smooth_waypoints(self, waypoints, window_size=3):
        """
        Apply a moving average to smooth the waypoints to reduce noise.
        V22-perf: NumPy uniform_filter1d instead of Python double loop.
        """
        n = len(waypoints)
        if n < window_size:
            return waypoints
        xs = np.array([p['x'] for p in waypoints])
        ys = np.array([p['y'] for p in waypoints])
        xs_s = uniform_filter1d(xs, size=window_size, mode='nearest')
        ys_s = uniform_filter1d(ys, size=window_size, mode='nearest')
        return [{'x': float(xs_s[i]), 'y': float(ys_s[i])} for i in range(n)]

    def calculate_high_cmd_grok(self, waypoints, nearest_index):
        """
        Enhanced geometry-based turn detection (ported from ROS1 primary algorithm):
        - Smooth waypoints to reduce noise.
        - Analyze multiple segments within lookahead_dist to determine dominant turn direction.
        - Use voting to decide left (1) or right (-1) turn based on cross products.
        - Maintain turn command until turn_hold_distance is traveled or path becomes straight.
        """
        self.nearest_index = nearest_index
        self.angle = 0.0
        angle_threshold_deg = 70
        angle_threshold_rad = math.radians(angle_threshold_deg)
        lookahead_dist = self.lookahead_dist
        n = len(waypoints)
        if n < 3 or nearest_index >= n - 2:
            self.last_high_cmd = 0
            self.last_turn_index = -1
            self.last_turn_hold_index = -1
            self.in_turn = False
            return 0

        # If in a turn and within hold distance, maintain last command
        if self.last_high_cmd != 0 and nearest_index <= self.last_turn_hold_index:
            return self.last_high_cmd

        # Smooth waypoints to reduce noise
        smoothed_waypoints = self.smooth_waypoints(waypoints)

        # Collect turn directions within lookahead distance
        turn_votes = []
        max_angle = 0.0
        dist_accum = 0.0
        turn_index = -1
        for i in range(nearest_index, n - 2):
            p0 = smoothed_waypoints[i]
            p1 = smoothed_waypoints[i + 1]
            p2 = smoothed_waypoints[i + 2]
            seg_dist = math.hypot(p1['x'] - p0['x'], p1['y'] - p0['y'])
            dist_accum += seg_dist
            if dist_accum > lookahead_dist:
                break
            v1 = [p1['x'] - p0['x'], p1['y'] - p0['y']]
            v2 = [p2['x'] - p1['x'], p2['y'] - p1['y']]
            norm1 = math.hypot(v1[0], v1[1])
            norm2 = math.hypot(v2[0], v2[1])
            if norm1 == 0 or norm2 == 0:
                continue
            v1n = [v1[0] / norm1, v1[1] / norm1]
            v2n = [v2[0] / norm2, v2[1] / norm2]
            dot = max(-1.0, min(1.0, v1n[0] * v2n[0] + v1n[1] * v2n[1]))
            angle = math.acos(dot)
            if angle > max_angle:
                max_angle = angle
            cross = v1n[0] * v2n[1] - v1n[1] * v2n[0]
            if angle > angle_threshold_rad:
                turn_votes.append(1 if cross > 0 else -1)
                if turn_index == -1:
                    turn_index = i + 1
            else:
                turn_votes.append(0)

        self.angle = max_angle

        # Hysteresis: Check if path is straight to exit turn
        if self.in_turn:
            straight_segments = sum(1 for vote in turn_votes if vote == 0)
            if straight_segments >= len(turn_votes) * 0.75:
                self.in_turn = False
                self.last_high_cmd = 0
                self.last_turn_index = -1
                self.last_turn_hold_index = -1
                return 0

        # If not in a turn, determine new turn direction
        if not self.in_turn and turn_votes:
            left_votes = sum(1 for vote in turn_votes if vote == 1)
            right_votes = sum(1 for vote in turn_votes if vote == -1)
            if left_votes > right_votes and left_votes >= len(turn_votes) * 0.6:
                hold_dist = 0.0
                hold_idx = turn_index if turn_index != -1 else nearest_index
                for j in range(hold_idx, n - 1):
                    seg = math.hypot(waypoints[j + 1]['x'] - waypoints[j]['x'], waypoints[j + 1]['y'] - waypoints[j]['y'])
                    hold_dist += seg
                    if hold_dist >= self.turn_hold_distance:
                        hold_idx = j + 1
                        break
                    else:
                        hold_idx = j + 1
                self.last_high_cmd = 1
                self.last_turn_index = turn_index
                self.last_turn_hold_index = hold_idx
                self.in_turn = True
                return 1
            elif right_votes > left_votes and right_votes >= len(turn_votes) * 0.6:
                hold_dist = 0.0
                hold_idx = turn_index if turn_index != -1 else nearest_index
                for j in range(hold_idx, n - 1):
                    seg = math.hypot(waypoints[j + 1]['x'] - waypoints[j]['x'], waypoints[j + 1]['y'] - waypoints[j]['y'])
                    hold_dist += seg
                    if hold_dist >= self.turn_hold_distance:
                        hold_idx = j + 1
                        break
                    else:
                        hold_idx = j + 1
                self.last_high_cmd = -1
                self.last_turn_index = turn_index
                self.last_turn_hold_index = hold_idx
                self.in_turn = True
                return -1

        # No significant turn detected
        self.last_high_cmd = 0
        self.last_turn_index = -1
        self.last_turn_hold_index = -1
        self.in_turn = False
        return 0

    def check_high_cmd(self, service, waypoints, path_to_destination, nearest_index, nearest_node_orient):
        try:
            if service == 1 :
                for i in range(nearest_index, len(waypoints) - 1):
                    service_of_path = self.check_road_service(path_to_destination[i], path_to_destination[i+1])
                    high_cmd = self.find_element_by_id(path_to_destination[i], path_to_destination[i+1])
                    if high_cmd == None:
                        pass
                    else:
                        if  service_of_path == 1:
                            if high_cmd == 0:
                                pass
                            else:
                                return high_cmd   
                        else:
                            return high_cmd
                return 0 # 
            else:
                return 0
            
        except Exception as E:
            # print("1348 error", E)  # CPU opt
            return 0
                
    def publishRouteCommand(self):
        """ 
        Publish velocity of Route planner 
        """
        # Convert numpy types to native Python types for ROS2 message compatibility
        self.route_planner_msg.gps_inaccurate = int(self.gps_inaccurate)
        self.route_planner_msg.gps_error = float(self.gnss_receiver.error)

        self.route_planner_msg.distance_to_next_node = float(self.distance_to_next_node)
        self.route_planner_msg.angle_to_next_node = float(self.angle_to_next_node)
        self.route_planner_msg.angle_to_path = float(self.angle_to_path)
        self.route_planner_msg.too_wrong_direct = int(self.is_wrong_direct)
        self.route_planner_msg.enable_route_change_direct = float(self.enable_route_change_direct)
        self.route_planner_msg.route_plan_ready = int(self.route_plan_ready)

        self.route_planner_msg.route_check = int(self.osm_planner.route_check)
        self.route_planner_msg.destination = int(self.destination)
        self.route_planner_msg.moving_state = int(self.moving_state)
        self.route_planner_msg.return_package = bool(self.return_package)

        self.route_planner_msg.angular_velocity_left = float(self.stanley_angle_left)
        self.route_planner_msg.angular_velocity_right = float(self.stanley_angle_right)
        self.route_planner_msg.service = int(self.service)
        self.route_planner_msg.width = float(self.width)
        self.route_planner_msg.distance_to_path = float(self.distance_to_current_path)  #0# self.distance_to_path
        self.route_plan_publisher.publish(self.route_planner_msg)
            
    def deliveryMode(self):
        self.update_location()  # Update crr_location (GPS or dead reckoning) - same as ROS1
        if (self.delivery_state == 1):          # Waiting order
            if self.reset_flag :
                self.reset_variables()
                self.reset_flag = False
            self.publishRouteCommand()   
        elif (self.delivery_state == 2):        # Received order
            self.reset_flag = True
            # Bug 4 fix: chỉ tính route khi _cmd_session > _route_checked_session
            # → đảm bảo server_command_callback đã nhận GPS mới cho delivery này
            # → tránh race condition: state 2 arrive trước ServerCommand → dùng GPS cruise cũ
            _cur_session = self.osm_planner._cmd_session
            if _cur_session > self._route_checked_session:
                if self.crr_location is not None:
                    self.get_logger().info(
                        f'[DELIVERY-2] checkRouteDelivery: store={self.osm_planner.store_gps} '
                        f'session={_cur_session} map={self.osm_planner.map_name!r}')
                    self.osm_planner.checkRouteDelivery(self.crr_location)
                    self._route_checked_session = _cur_session
                else:
                    self.get_logger().warn('[DELIVERY-2] crr_location=None, waiting for GPS...',
                                           throttle_duration_sec=5.0)
            else:
                # ServerCommand chưa đến với GPS mới — đợi thêm (không tính route với GPS cũ)
                self.get_logger().warn(
                    f'[DELIVERY-2] Waiting for ServerCommand (session={_cur_session} '
                    f'checked={self._route_checked_session}) — store_gps may be stale',
                    throttle_duration_sec=5.0)
            self.publishRouteCommand()
        
        elif (self.delivery_state == 3):        # Route available
            self.reset_flag = True
            self.destination = 1                # Store
            self.moving_state = 1               # Moving
            self.publishRouteCommand()   

        elif (self.delivery_state == 4):        # Store coming
            self.reset_flag = True
            if self._nav_arrived:
                # Navigation completed — signal ARRIVED (matches ROS1 blocking pattern)
                self.destination = 1
                self.moving_state = 2
            else:
                # Only calculate route and start navigation when timer isn't running.
                # In ROS1, navigation() blocks so checkRouteStore runs ONCE.
                # Without this guard, checkRouteStore runs every 200ms, potentially
                # recalculating the path and restarting the navigation timer — causing
                # global_path_gps to flicker/spin.
                if self._navigation_timer is None:
                    self.osm_planner.checkRouteStore(self.crr_location)
                    if self.return_package:
                        self.return_package = True
                        path = self.osm_planner.path_from_customer_to_store
                    else:
                        path = self.osm_planner.path_from_robot_to_store
                    self.navigation(path, self.delivery_state, self.operation_mode)
                self.destination = 1
                self.moving_state = 1
            self.publishRouteCommand()

        elif (self.delivery_state == 5):        # Store arrived
            self.reset_flag = True
            self.publishRouteCommand()

        elif (self.delivery_state == 6):        # Package sent
            self.reset_flag = True
            self.destination = 2                # Customer
            self.moving_state = 1               # Moving
            self.publishRouteCommand()                  

        elif (self.delivery_state == 7):        # Customer coming
            self.reset_flag = True
            if self._nav_arrived:
                # Navigation completed — signal ARRIVED (matches ROS1 blocking pattern)
                self.destination = 2
                self.moving_state = 2
            else:
                # Only calculate route and start navigation when timer isn't running
                if self._navigation_timer is None:
                    self.osm_planner.checkRouteCustomer(self.crr_location)
                    path = self.osm_planner.path_from_robot_to_customer
                    self.navigation(path, self.delivery_state, self.operation_mode)
                self.destination = 2
                self.moving_state = 1
            self.publishRouteCommand()
            
        elif (self.delivery_state == 8):        # Customer arrived
            # print("Customer arrived")
            self.publishRouteCommand()

        elif (self.delivery_state == 102):       # Customer don't receive
            self.reset_flag = True
            self.return_package = True
            self.destination = 1                # Store
            self.moving_state = 1               # Moving
            self.publishRouteCommand()   
        
        elif (self.delivery_state == 9):        # Customer encountered confirmed
            self.reset_flag = True
            # print("Customer encountered")
            self.publishRouteCommand()
            
        elif (self.delivery_state == 10):        # Package delivered comfirmed
            self.reset_flag = True
            # print("Package delivered")
            self.publishRouteCommand()

        elif (self.delivery_state == 101):        # Package delivered comfirmed
            self.reset_flag = True
            # print("Can not find route")
            # ThangND insert 
            if self.crr_location is not None:
                self.osm_planner.checkRouteDelivery(self.crr_location)
            self.publishRouteCommand()
            
    def cruiseMode(self):
        self.update_location()  # Update crr_location (GPS or dead reckoning) - same as ROS1
        if (self.cruise_state == 1):          # Waiting order
            if self.reset_flag :
                self.reset_variables()
                self.reset_flag = False
            self.publishRouteCommand()   
        elif (self.cruise_state == 2):        # Received order
            self.reset_flag = True
            if self.crr_location is None:
                # print('[WARN] cruiseMode: crr_location is None, waiting for GPS...')  # CPU opt
                self.publishRouteCommand()
                return
            self.osm_planner.checkRouteCruise(self.crr_location)
            self.publishRouteCommand()
        
        elif (self.cruise_state == 3):        # Route available
            self.reset_flag = True
            self.destination = 1                # Store
            self.moving_state = 1               # Moving
            # ROS1: no global_path_gps publish at state 3.
            # Navigation at state 4 will publish waypoints_offset via navigation_step.
            self.publishRouteCommand()   

        elif (self.cruise_state == 4):        # Check point coming
            self.reset_flag = True
            self.destination = 1
            if self._nav_arrived:
                # Navigation completed — signal ARRIVED so state machine transitions 4→5
                self.moving_state = 2
            else:
                # Still navigating — start/continue navigation, signal MOVING
                path = self.osm_planner.path_from_robot_to_store
                self.navigation(path, self.cruise_state, self.operation_mode)
                self.moving_state = 1
                # Periodically re-publish global_path_gps so late-joining subscribers get route data.
                # Use self.waypoints_offset (computed once in navigation()) — same data as
                # what navigation_step publishes, avoids recalculating list_points.
                _now = time.time()
                if _now - getattr(self, '_last_global_path_pub_time', 0) > 5.0:
                    self._last_global_path_pub_time = _now
                    if len(self.waypoints_offset) > 0:
                        self.publish_global_path_gps(self.waypoints_offset)
            self.publishRouteCommand()
        
        elif (self.cruise_state == 101):        # Package delivered comfirmed
            self.reset_flag = True
            # print("Can not find route")
            # ThangND insert
            if self.crr_location is not None:
                self.osm_planner.checkRouteCruise(self.crr_location)
            self.publishRouteCommand()

    def planRoute(self):
        """
        Main function for route planning (5Hz timer — same as ROS1 Rate(5)).
        """
        self.update_location()
        if self.operation_mode == DELIVERY:
            self.deliveryMode()
        elif self.operation_mode == CRUISE:
            self.cruiseMode()
        # ROS1-compat: only publish idle map_status when NOT navigating.
        # In ROS1, navigation() is a blocking while-loop, so this line
        # NEVER executes during active navigation. In ROS2, navigation()
        # is non-blocking (timer), so without this guard, planRoute()
        # publishes high_cmd=0 every 200ms, overriding navigation_step's
        # real high_cmd — causing high_cmd flicker (turn→straight→turn).
        if self._navigation_timer is None:
            self.publish_map_status(0, 0, 0)

def main(args=None):
    rclpy.init(args=args)
    route_planner = RoutePlanner()
    rclpy.spin(route_planner)
    route_planner.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    try:
        main()
    except rclpy.exceptions.ROSInterruptException:
        pass
