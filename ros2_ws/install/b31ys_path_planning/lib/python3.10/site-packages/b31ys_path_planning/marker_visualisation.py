from visualization_msgs.msg import Marker , MarkerArray
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy


class MarkerViz(Node):
    def __init__(self, origin, res):
            super().__init__('marker_visualisation')
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.marker_pub = self.create_publisher(MarkerArray, '/prm_roadmap', qos)
            self.res = res
            self.origin = origin

    def make_marker(self, ns, type, scale, id):
        marker = Marker()
        marker.header.frame_id = 'map'
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = ns
        marker.id = id
        marker.type = type
        marker.scale.x = marker.scale.y = marker.scale.z = scale
        marker.action = 0
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = 50/255, 183/255, 164/255, 1.0
        marker.pose.orientation.w = 1.0

        return marker
         
    def publish_markers (self, graph, samples):

        points = self.make_marker('points', Marker.SPHERE_LIST, 0.06, 0)
        for item in samples:
            points.points.append(Point(x=float(self.origin[0] + item[0] * self.res),y=float(self.origin[1] +  item[1] * self.res), z=0.03))

        edges = self.make_marker('edges', Marker.LINE_LIST, 0.01, 1)
        for key, value in graph.items():
            for item in value:
                edges.points.extend([Point(x=float(self.origin[0] + key[0] * self.res), y=float(self.origin[1] + key[1] * self.res), z=0.005), Point(x=float(self.origin[0] + item[0] * self.res), y=float(self.origin[1] + item[1] * self.res), z=0.005) ])

        
        self.marker_pub.publish(MarkerArray(markers=[points, edges]))
         