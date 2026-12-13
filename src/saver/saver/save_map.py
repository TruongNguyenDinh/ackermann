"""Save the current slam_toolbox map in one command.

ros2 run saver save_map my_map
  -> MAPS_DIR/my_map.posegraph + .data  (for robot.launch.py slam_map_file:=...)
  -> MAPS_DIR/my_map.pgm + .yaml        (image, for viewing)
A name containing '/' is used as a path as-is.
"""

import os
import sys

import rclpy
from slam_toolbox.srv import SaveMap, SerializePoseGraph

MAPS_DIR = '/home/rosdev/ros2_ws/maps'


def call(node, srv_type, name, request):
    client = node.create_client(srv_type, name)
    if not client.wait_for_service(timeout_sec=5.0):
        node.get_logger().error(f'{name} not available: is slam_toolbox running?')
        return None
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=60.0)
    return future.result()


def main():
    args = rclpy.utilities.remove_ros_args(sys.argv)[1:]
    if len(args) != 1:
        print('usage: ros2 run saver save_map <name>')
        sys.exit(2)
    path = args[0] if '/' in args[0] else os.path.join(MAPS_DIR, args[0])
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)

    rclpy.init()
    node = rclpy.create_node('map_saver_cmd')
    ok = True

    req = SerializePoseGraph.Request()
    req.filename = path
    res = call(node, SerializePoseGraph, '/slam_toolbox/serialize_map', req)
    ok &= res is not None and res.result == 0
    print(('OK  ' if ok else 'FAIL') + f' pose graph: {path}.posegraph/.data')

    req = SaveMap.Request()
    req.name.data = path
    res = call(node, SaveMap, '/slam_toolbox/save_map', req)
    img_ok = res is not None and res.result == 0
    print(('OK  ' if img_ok else 'FAIL') + f' image:      {path}.pgm/.yaml')

    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if ok and img_ok else 1)


if __name__ == '__main__':
    main()
