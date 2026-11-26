#!/usr/bin/env python3
"""把 inference.py 的 get_frame() 从「严格时间戳对齐」改为「弱同步取最新帧」"""
import os, re, shutil, time

P = os.path.expanduser('~/cobot_magic/aloha-devel/act/inference.py')
src = open(P, encoding='utf-8').read()

start = src.index('    def get_frame(self):')
end = src.index('    def img_left_callback(self, msg):')
old = src[start:end]

NEW = '''    def get_frame(self):
        """取最新一帧（弱同步）。

        原实现以「三路图像最新帧中时间戳最小者」为基准 frame_time，要求每一路
        都有 >= 它的帧，随后又把该基准帧 pop 掉。三路相机各自 30Hz 独立触发、
        控制循环 40Hz，基准帧被消费后对应队列立刻为空，下一轮必然 return False，
        于是 "syn fail" 与推理交替出现，实际控制频率被压到 20Hz 出头且抖动。
        改为：各路只要有数据就各取最新一帧，旧帧丢弃；只用「陈旧超时」兜底，
        某一路真的断了（>0.5s 没有新帧）仍然返回 False。
        """
        if len(self.img_left_deque) == 0 or len(self.img_right_deque) == 0 \\
                or len(self.img_front_deque) == 0:
            return False
        if len(self.puppet_arm_left_deque) == 0 or len(self.puppet_arm_right_deque) == 0:
            return False
        if self.args.use_depth_image and (len(self.img_left_depth_deque) == 0
                                          or len(self.img_right_depth_deque) == 0
                                          or len(self.img_front_depth_deque) == 0):
            return False
        if self.args.use_robot_base and len(self.robot_base_deque) == 0:
            return False

        def latest(dq):
            msg = dq[-1]
            while len(dq) > 1:
                dq.popleft()
            return msg

        img_left_msg = latest(self.img_left_deque)
        img_right_msg = latest(self.img_right_deque)
        img_front_msg = latest(self.img_front_deque)
        puppet_arm_left = latest(self.puppet_arm_left_deque)
        puppet_arm_right = latest(self.puppet_arm_right_deque)

        # 陈旧兜底：任何一路超过 0.5s 没有新帧，按取帧失败处理，避免拿旧图推理
        now = rospy.Time.now().to_sec()
        stamps = [img_left_msg.header.stamp.to_sec(), img_right_msg.header.stamp.to_sec(),
                  img_front_msg.header.stamp.to_sec(), puppet_arm_left.header.stamp.to_sec(),
                  puppet_arm_right.header.stamp.to_sec()]
        if now - min(stamps) > 0.5:
            return False

        img_left = self.bridge.imgmsg_to_cv2(img_left_msg, 'passthrough')
        img_right = self.bridge.imgmsg_to_cv2(img_right_msg, 'passthrough')
        img_front = self.bridge.imgmsg_to_cv2(img_front_msg, 'passthrough')

        img_left_depth = None
        img_right_depth = None
        img_front_depth = None
        if self.args.use_depth_image:
            img_left_depth = self.bridge.imgmsg_to_cv2(latest(self.img_left_depth_deque), 'passthrough')
            img_right_depth = self.bridge.imgmsg_to_cv2(latest(self.img_right_depth_deque), 'passthrough')
            img_front_depth = self.bridge.imgmsg_to_cv2(latest(self.img_front_depth_deque), 'passthrough')

        robot_base = None
        if self.args.use_robot_base:
            robot_base = latest(self.robot_base_deque)

        return (img_front, img_left, img_right, img_front_depth, img_left_depth, img_right_depth,
                puppet_arm_left, puppet_arm_right, robot_base)

'''

bak = P + '.bak.' + time.strftime('%m%d%H%M%S')
shutil.copy2(P, bak)
open(P, 'w', encoding='utf-8').write(src[:start] + NEW + src[end:])
print('backup:', bak)
print('replaced %d bytes -> %d bytes' % (len(old), len(NEW)))
