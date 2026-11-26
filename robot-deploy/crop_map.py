#!/usr/bin/env python3
import copy
import math

import numpy as np
import rospy
from nav_msgs.msg import OccupancyGrid


def publish_cropped(msg):
    width, height = msg.info.width, msg.info.height
    cells = np.asarray(msg.data, dtype=np.int8).reshape(height, width)
    ys, xs = np.where(cells > 50)
    if not len(xs):
        rospy.logwarn_throttle(30, 'Map contains no occupied cells')
        return

    margin = int(math.ceil(3.0 / msg.info.resolution))
    x0, x1 = max(0, int(xs.min()) - margin), min(width, int(xs.max()) + margin + 1)
    y0, y1 = max(0, int(ys.min()) - margin), min(height, int(ys.max()) + margin + 1)
    cropped = OccupancyGrid()
    cropped.header = msg.header
    cropped.info = copy.deepcopy(msg.info)
    cropped.info.width, cropped.info.height = x1 - x0, y1 - y0
    q = msg.info.origin.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    dx, dy = x0 * msg.info.resolution, y0 * msg.info.resolution
    cropped.info.origin.position.x += math.cos(yaw) * dx - math.sin(yaw) * dy
    cropped.info.origin.position.y += math.sin(yaw) * dx + math.cos(yaw) * dy
    cropped.data = cells[y0:y1, x0:x1].ravel().tolist()
    publisher.publish(cropped)
    rospy.loginfo('Published cropped map %sx%s', x1 - x0, y1 - y0)


if __name__ == '__main__':
    rospy.init_node('iqr_web_cropped_map')
    publisher = rospy.Publisher('/iqr/web_map', OccupancyGrid, queue_size=1, latch=True)
    rospy.Subscriber('/map', OccupancyGrid, publish_cropped, queue_size=1)
    rospy.spin()
