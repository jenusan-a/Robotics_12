"""Mission path, map and inspection marker publishers."""

import math

from geometry_msgs.msg import Point as RosPoint
from nav_msgs.msg import OccupancyGrid, Path as RosPath
from visualization_msgs.msg import Marker, MarkerArray

from ..common.geometry import Point, transform
from .ros_io import occupancy_grid_message, pose_message


class MissionDisplay:
    def __init__(self, create_publisher, get_clock, qos, frame="odom"):
        self.frame = frame
        self.get_clock = get_clock
        self.path_publisher = create_publisher(RosPath, "/parking/active_path", qos)
        self.inspection_publisher = create_publisher(MarkerArray, "/parking/inspection_markers", qos)
        self.map_publisher = create_publisher(OccupancyGrid, "/parking/evidence_map", qos)
        self.inspection_marker_counts = {}
        self.last_grid = -math.inf

    def publish_evidence_map(self, grid, now):
        if grid is not None and now-self.last_grid >= 1.0:
            data = grid.probabilities()
            self.map_publisher.publish(occupancy_grid_message(grid, data, self.get_clock().now().to_msg(),
                                                             self.frame))
            self.last_grid = now

    def publish_path(self, points, frame, publisher=None):
        path = RosPath()
        path.header.frame_id, path.header.stamp = frame, self.get_clock().now().to_msg()
        path.poses = [pose_message(point, frame, path.header.stamp) for point in points]
        (publisher if publisher is not None else self.path_publisher).publish(path)

    def show_inspection(self, scenario, detail, outlines=(), returns=(), *, fill=False):
        stamp = self.get_clock().now().to_msg()
        markers = []

        def marker(kind, color):
            item = Marker()
            item.header.frame_id, item.header.stamp = self.frame, stamp
            item.ns, item.id = f"parking_test_{scenario}", len(markers)
            item.type, item.action = kind, Marker.ADD
            item.pose.orientation.w = 1.0
            item.color.r, item.color.g, item.color.b, item.color.a = (*color, 1.0)
            item.lifetime.sec = 10
            markers.append(item)
            return item

        if not detail.startswith("Rejected"):
            outlines, returns = (), ()
        for pose, bounds, color in outlines:
            back, front, width = bounds
            corners = [transform(Point(x, y, 0, 0), (pose.x, pose.y, pose.yaw))
                       for x, y in ((back, -width), (front, -width), (front, width),
                                    (back, width), (back, -width))]
            outline = marker(Marker.LINE_STRIP, color)
            outline.scale.x = 0.15
            outline.points = [RosPoint(x=p.x, y=p.y, z=0.24) for p in corners]
            if fill:
                area = marker(Marker.TRIANGLE_LIST, color)
                area.scale.x = area.scale.y = area.scale.z = 1.0
                area.color.a = 0.26
                area.points = [RosPoint(x=corners[i].x, y=corners[i].y, z=0.23)
                               for i in (0, 1, 2, 0, 2, 3)]
        if returns:
            points = marker(Marker.SPHERE_LIST, (1.0, 0.74, 0.14))
            points.scale.x = points.scale.y = points.scale.z = 0.42
            points.points = [RosPoint(x=float(x), y=float(y), z=0.30) for x, y in returns]
        count = len(markers)
        for _ in range(count, self.inspection_marker_counts.get(scenario, 0)):
            marker(Marker.LINE_STRIP, (1.0, 1.0, 1.0)).action = Marker.DELETE
        self.inspection_marker_counts[scenario] = count
        self.inspection_publisher.publish(MarkerArray(markers=markers))
        return len(outlines), len(returns)
