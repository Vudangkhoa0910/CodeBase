#!/usr/bin/env python3
import sys
sys.stdout.reconfigure(line_buffering=True)

import math
import time
import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup, MutuallyExclusiveCallbackGroup
import xml.etree.ElementTree as ET
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import String
from os.path import expanduser
import os


class AddNode(Node):
   def __init__(self):
       super().__init__('master_edit_map')
       self.filename = '/bulldog01_ros2_ws/src/map_osm/DEV/map.osm'
       # Auto-create DEV folder and map.osm if missing
       self.ensure_osm_file_exists()
       self.tree = ET.parse(self.filename)
       self.root = self.tree.getroot()
       self.gps_mgs = NavSatFix()
       # Initialize max node id from existing positive IDs in the file (cache in memory)
       self.max_node_id = self.get_max_node_id()
       self.nodes_collect = []
       self.key = None
       # HPE (horizontal position error) cached from GNSS callback: meters
       self.hpe_m = 0.0
       # Initialize way ID counter from existing ways in the file
       self.way_id_counter = self.get_max_way_id() + 1
       # ROS2 Subscribers
       self.group_sub   = ReentrantCallbackGroup()       # Reentrant → GPS & keyboard run simultaneously, always have a thread available
       self.group_timer = MutuallyExclusiveCallbackGroup()      # MutuallyExclusive → only 1 instance control_loop exists at a time
       self.sub_gps = self.create_subscription(NavSatFix, "/ublox/fix", self.gnssCallback, 10, callback_group=self.group_sub) 
       self.sub_key = self.create_subscription(String, "/keyboard_input", self.KeyBoardCallback, 1, callback_group=self.group_sub) 
       self.timer = self.create_timer(0.2, self.control_loop, callback_group=self.group_timer) 
       self.get_logger().info("Init node master_edit_map") 

   def get_max_node_id(self):
       """Get the maximum node ID from existing nodes in the OSM file"""
       node_ids = []
       for node in self.root.findall('node'):
           node_id = int(node.get('id'))
           if node_id > 0:
               node_ids.append(node_id)
       return max(node_ids) if node_ids else 0


   def get_max_way_id(self):
       """Get the maximum way ID from existing ways in the OSM file"""
       way_ids = []
       for way in self.root.findall('way'):
           way_id = int(way.get('id'))
           way_ids.append(way_id)
       return max(way_ids) if way_ids else 0


   def ensure_osm_file_exists(self):
       """Create DEV folder and basic map.osm file if they don't exist"""
       dir_path = os.path.dirname(self.filename)
       if not os.path.exists(dir_path):
           os.makedirs(dir_path)
       if not os.path.exists(self.filename):
           root = ET.Element('osm', version='0.6', generator='collect_map_gps')
           ET.SubElement(root, 'bounds', minlat='0', minlon='0', maxlat='0', maxlon='0')
           self.indent_xml(root)
           tree = ET.ElementTree(root)
           tree.write(self.filename, encoding='UTF-8', xml_declaration=True)
           try:
               os.chmod(self.filename, 0o666)
           except Exception:
               pass


   def indent_xml(self, elem, level=0):
       """Add proper indentation to XML elements"""
       i = "\n" + level * "  "
       if len(elem):
           if not elem.text or not elem.text.strip():
               elem.text = i + "  "
           if not elem.tail or not elem.tail.strip():
               elem.tail = i
           for child in elem:
               self.indent_xml(child, level + 1)
           if not child.tail or not child.tail.strip():
               child.tail = i
       else:
           if level and (not elem.tail or not elem.tail.strip()):
               elem.tail = i
  
   def KeyBoardCallback(self, data):
       print(str(data))
       self.key = data.data


   def is_gps_valid(self):
       """Check if GPS data is valid"""
       # Check if coordinates are not (0,0)
       if self.gps_mgs.latitude == 0.0 and self.gps_mgs.longitude == 0.0:
           return False
       # Check if coordinates are within reasonable bounds
       if abs(self.gps_mgs.latitude) > 90 or abs(self.gps_mgs.longitude) > 180:
           return False
       # Check if error is reasonable (less than 1000 meters)
       error = self.gps_mgs.position_covariance[0] + self.gps_mgs.position_covariance[4]
       if error > 1000:
           return False
       return True


   def add_node_to_xml(self):
       nodes_id = []
       while self.key == '1':
           # Only add node if GPS data is valid
           if not self.is_gps_valid():
               print("GPS data invalid (lat={}, lon={}, error={}), skipping...".format(
                   self.gps_mgs.latitude, self.gps_mgs.longitude,
                   self.gps_mgs.position_covariance[0] + self.gps_mgs.position_covariance[4]))
               time.sleep(0.2)
               continue    # Continue to the next iteration of the loop
           new_node = ET.Element("node")
           new_node_id = self.max_node_id + 1
           new_node.set("id", str(new_node_id))
           new_node.set("lat", str(self.gps_mgs.latitude))
           new_node.set("lon", str(self.gps_mgs.longitude))
           # Write HPE in meters computed in GNSS callback
           new_node.set("deviation", str(self.hpe_m))
           new_node.set("version", '1')
           self.root.append(new_node)
           # Format XML with proper indentation
           self.indent_xml(self.root)
           self.tree.write(self.filename, encoding='utf-8', xml_declaration=True)
           print("Added node ID: {} at lat: {}, lon: {}".format(new_node_id, self.gps_mgs.latitude, self.gps_mgs.longitude))
           nodes_id.append(new_node_id)
           # Update cached max_node_id in memory
           self.max_node_id = new_node_id
           time.sleep(0.2)
       return nodes_id


   def add_way(self, id, way_nodes):
       way_elem = ET.Element('way', {'id': str(id), 'visible': 'true' , 'version': '1'})
       self.root.append(way_elem)
       for node_id in way_nodes:
           nd_elem = ET.SubElement(way_elem, 'nd', {'ref': str(node_id)})
       tag_elem = ET.SubElement(way_elem, 'tag', {'k': 'highway', 'v': 'service'})
       # Format XML with proper indentation
       self.indent_xml(self.root)
       self.tree.write(self.filename, encoding='utf-8', xml_declaration=True)
       print("Add way")


   def gnssCallback(self, data):
       self.gps_mgs = data
       cov = self.gps_mgs.position_covariance
       var_x = cov[0] if len(cov) > 0 else 0.0
       var_y = cov[4] if len(cov) > 4 else 0.0
       if var_x < 0.0 or var_y < 0.0:
           hpe_m = 0.0
       else:
           hpe_m = math.sqrt(var_x + var_y)
       self.hpe_m = hpe_m


   def control_loop(self):
       if self.key == '1':
           print("Creating a new way")
           self.nodes_collect = self.add_node_to_xml()
           if self.nodes_collect:
               self.add_way(self.way_id_counter, self.nodes_collect)
               self.way_id_counter += 1


def main(args=None):
   rclpy.init(args=args)
   add_node = AddNode()
  
   # Use MultiThreadedExecutor to handle the Callback Groups
   executor = MultiThreadedExecutor(num_threads=4)
   executor.add_node(add_node)
  
   try:
       # VERY IMPORTANT: Must use executor.spin() instead of rclpy.spin()
       executor.spin()
   except KeyboardInterrupt:
       pass
   finally:
       # Release resources correctly
       # executor.shutdown()
       add_node.destroy_node()
       rclpy.shutdown()

if __name__ == '__main__':
   main()









