#!/usr/bin/env python3
# 探测推理所需的 5 路话题：帧率 / 时间戳滞后 / 帧间隔抖动
import rospy, time
from sensor_msgs.msg import Image
from sensor_msgs.msg import JointState

TOPICS = [
    ('/camera_f/color/image_raw', Image),
    ('/camera_l/color/image_raw', Image),
    ('/camera_r/color/image_raw', Image),
    ('/puppet/joint_left', JointState),
    ('/puppet/joint_right', JointState),
]

DUR = 6.0
stat = {t[0]: {'n': 0, 'first': None, 'last': None, 'last_stamp': None, 'gaps': []} for t in TOPICS}

def mk(name):
    def cb(msg):
        s = stat[name]
        st = msg.header.stamp.to_sec()
        if s['first'] is None:
            s['first'] = st
        else:
            s['gaps'].append(st - s['last_stamp'])
        s['last'] = st
        s['last_stamp'] = st
        s['n'] += 1
    return cb

for name, typ in TOPICS:
    rospy.Subscriber(name, typ, mk(name), queue_size=200, tcp_nodelay=True)

rospy.init_node('probe_frames', anonymous=True, disable_signals=True)
t0 = time.time()
while time.time() - t0 < DUR and not rospy.is_shutdown():
    rospy.sleep(0.1)

now = rospy.Time.now().to_sec()
print('%-32s %6s %8s %10s %10s' % ('topic', 'n', 'fps', 'lag(ms)', 'maxgap(ms)'))
for name, _ in TOPICS:
    s = stat[name]
    n = s['n']
    span = (s['last'] - s['first']) if n > 1 else 0
    fps = (n - 1) / span if span > 0 else 0
    lag = (now - s['last_stamp']) * 1000 if s['last_stamp'] else float('nan')
    mg = max(s['gaps']) * 1000 if s['gaps'] else 0
    print('%-32s %6d %8.2f %10.1f %10.1f' % (name, n, fps, lag, mg))

# 交叉比较三路图像最新帧的相互差
imgs = [('/camera_f', stat['/camera_f/color/image_raw']['last_stamp']),
        ('/camera_l', stat['/camera_l/color/image_raw']['last_stamp']),
        ('/camera_r', stat['/camera_r/color/image_raw']['last_stamp'])]
valid = [(k, v) for k, v in imgs if v]
if valid:
    mx = max(v for _, v in valid)
    print('\n=== 三路图像最新帧相对最大者的偏差 ===')
    for k, v in valid:
        print('%-12s %.1f ms' % (k, (mx - v) * 1000))
jl = stat['/puppet/joint_left']['last_stamp']
jr = stat['/puppet/joint_right']['last_stamp']
print('\n=== 关节最新帧相对图像最大者 ===')
if valid and jl and jr:
    mx = max(v for _, v in valid)
    print('/puppet/joint_left   %.1f ms' % ((mx - jl) * 1000))
    print('/puppet/joint_right  %.1f ms' % ((mx - jr) * 1000))
