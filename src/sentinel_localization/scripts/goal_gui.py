#!/usr/bin/env python3
"""轻量导航控制台（替代 RViz 的 2D Goal Pose）。

功能:
  · 点地图设航点，可排成航线，按顺序连续走，可循环
  · 叠加显示局部代价地图的实时障碍（橙色）
  · 显示 Nav2 算出的全局路径（绿线）
  · 右键设置车的位置（等同 RViz 的 2D Pose Estimate）

为什么不用 RViz:
  板子没有独立显卡，RViz 走 llvmpipe 软件 OpenGL，30Hz 重绘点云把 CPU 吃满。

用法:
  ros2 run sentinel_localization goal_gui
  ros2 run sentinel_localization goal_gui --ros-args -p map:=/home/cat/maps/field_v3.yaml

操作:
  左键点地图      追加一个航点（红圈带编号）
  右键点地图      把车放到该位置
  Enter / 开始    下发航线，从第 1 个开始连续走
  Esc / 暂停      取消当前导航并停下
  「撤销」        删掉最后一个航点
  「清除」        清空所有航点
  「循环」        走完最后一个后回到第一个；只放 1 个航点时自动忽略
  +/-             缩放
"""

import math
import os
import tempfile
import threading
import time
import tkinter as tk

import rclpy
import yaml
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.action import ActionClient
from rclpy.node import Node
from sentinel_interfaces.msg import LocalizationStatus

STATE_TEXT = {0: "正常", 1: "降级", 2: "丢失", 3: "未知"}


# ---------------------------------------------------------------- 地图
def read_pgm(path):
    data = open(path, 'rb').read()
    i, toks = 0, []
    while len(toks) < 4:
        while data[i:i + 1].isspace():
            i += 1
        if data[i:i + 1] == b'#':
            while data[i:i + 1] not in (b'\n', b''):
                i += 1
            continue
        j = i
        while not data[j:j + 1].isspace():
            j += 1
        toks.append(data[i:j])
        i = j
    i += 1
    w, h = int(toks[1]), int(toks[2])
    return w, h, data[i:i + w * h]


def write_ppm(path, w, h, px):
    with open(path, 'wb') as f:
        f.write(b'P6\n%d %d\n255\n' % (w, h))
        buf = bytearray(w * h * 3)
        for k in range(w * h):
            v = px[k]
            buf[3 * k] = v
            buf[3 * k + 1] = v
            buf[3 * k + 2] = v
        f.write(bytes(buf))


class MapModel:
    def __init__(self, yaml_path):
        with open(yaml_path, 'r', encoding='utf-8') as f:
            meta = yaml.safe_load(f)
        self.res = float(meta['resolution'])
        self.ox = float(meta['origin'][0])
        self.oy = float(meta['origin'][1])
        img = meta['image']
        if not os.path.isabs(img):
            img = os.path.join(os.path.dirname(os.path.abspath(yaml_path)), img)
        self.w, self.h, self.px = read_pgm(img)

    def to_pixel(self, x, y):
        return ((x - self.ox) / self.res,
                (self.h - 1) - (y - self.oy) / self.res)

    def to_world(self, i, j):
        return (self.ox + i * self.res,
                self.oy + ((self.h - 1) - j) * self.res)


# ---------------------------------------------------------------- ROS
class RosBridge(Node):
    def __init__(self):
        super().__init__('goal_gui')
        self.map_yaml = self.declare_parameter(
            'map', '/home/cat/maps/field_v3.yaml').value

        self.pose = None            # map 系 (x,y,yaw)
        self.odom = None            # odom 系
        self.map_to_odom = None     # 最近一次 AMCL 更新时的 map->odom (x,y,yaw)
        self.costmap = None
        self.path = []
        self.status = None
        self.action_state = '空闲'
        self.remaining = 0.0
        self.dirty = True

        # 航点队列
        self.wps = []               # [(x, y, yaw), ...]
        self.wp_idx = 0
        self.running = False
        self.loop = False
        self._goal_handle = None
        self._last_send = 0.0
        self._cancel_req = False

        self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', self._on_pose, 10)
        self.create_subscription(Odometry, '/Odometry', self._on_odom, 10)
        self.create_subscription(OccupancyGrid, '/local_costmap/costmap',
                                 self._on_costmap, 1)
        self.create_subscription(Path, '/plan', self._on_plan, 10)
        self.create_subscription(
            LocalizationStatus, '/localization/status', self._on_status, 10)

        self.init_pub = self.create_publisher(
            PoseWithCovarianceStamped, '/initialpose', 10)
        self.ac = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.create_timer(0.05, self._drain)

    # ---- 订阅 ----
    def _on_pose(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.pose = (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw)
        # 冻结这一帧的 map->odom：AMCL 只在移动 0.25 m / 转 0.2 rad 时才发
        # amcl_pose，冻结后用 10 Hz 的 /Odometry 外推，车身箭头才平滑。
        o = self.odom
        if o is not None:
            dx, dy, dyaw = o
            c, s = math.cos(yaw - dyaw), math.sin(yaw - dyaw)
            self.map_to_odom = (
                msg.pose.pose.position.x - (c * dx - s * dy),
                msg.pose.pose.position.y - (s * dx + c * dy),
                yaw - dyaw)
        self.dirty = True

    def _on_odom(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.odom = (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw)
        self.dirty = True

    def _on_costmap(self, msg):
        self.costmap = msg
        self.dirty = True

    def _on_plan(self, msg):
        self.path = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        self.dirty = True

    def _on_status(self, msg):
        self.status = msg
        self.dirty = True

    # ---- 航点队列 ----
    def add_waypoint(self, x, y, yaw):
        self.wps.append((x, y, yaw))
        self.dirty = True

    def undo_waypoint(self):
        if self.wps:
            self.wps.pop()
            self.dirty = True
        if self.wp_idx >= len(self.wps):
            self.wp_idx = max(0, len(self.wps) - 1)

    def clear_waypoints(self):
        self.stop()
        self.wps = []
        self.wp_idx = 0
        self.dirty = True

    def start(self):
        if not self.wps:
            self.action_state = '没有航点'
            return
        self.running = True
        self.wp_idx = 0
        self._last_send = 0.0
        self.dirty = True

    def stop(self):
        self.running = False
        self._cancel_req = True

    # ---- 动作 ----
    def publish_initial(self, x, y, yaw):
        m = PoseWithCovarianceStamped()
        m.header.frame_id = 'map'
        m.header.stamp = self.get_clock().now().to_msg()
        m.pose.pose.position.x = x
        m.pose.pose.position.y = y
        m.pose.pose.orientation.z = math.sin(yaw / 2.0)
        m.pose.pose.orientation.w = math.cos(yaw / 2.0)
        m.pose.covariance[0] = 0.09
        m.pose.covariance[7] = 0.09
        m.pose.covariance[35] = 0.03
        for _ in range(5):
            self.init_pub.publish(m)
        self.get_logger().info('已发送初始位姿 (%.2f, %.2f, %.1f°)' % (
            x, y, math.degrees(yaw)))

    def _drain(self):
        if self._cancel_req:
            self._cancel_req = False
            if self._goal_handle is not None:
                self._goal_handle.cancel_goal_async()
                self.action_state = '取消中'
                self._goal_handle = None
            if not self.running:
                self.action_state = '已停止'

        if not self.running:
            return
        if self._goal_handle is not None:
            return
        if time.time() - self._last_send < 0.5:      # 防止反复重发
            return

        if not self.ac.server_is_ready():
            self.action_state = '等待 Nav2...'
            return

        x, y, yaw = self.wps[self.wp_idx]
        self.action_state = '导航中 %d/%d' % (self.wp_idx + 1, len(self.wps))
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
        self._last_send = time.time()
        self.ac.send_goal_async(
            goal, feedback_callback=self._on_feedback
        ).add_done_callback(self._on_goal_response)

    def _on_goal_response(self, future):
        gh = future.result()
        if not gh.accepted:
            self.action_state = '被拒绝'
            self.running = False
            return
        self._goal_handle = gh
        gh.get_result_async().add_done_callback(self._on_result)

    def _on_feedback(self, fb):
        self.remaining = fb.feedback.distance_remaining
        self.dirty = True

    def _on_result(self, future):
        status = future.result().status
        self._goal_handle = None
        self.remaining = 0.0
        self._last_send = 0.0

        if not self.running:
            return
        if status != 4:                       # 4 = STATUS_SUCCEEDED
            self.running = False
            self.action_state = {5: '已取消', 6: '失败'}.get(
                status, '结束(%d)' % status)
            return

        # 到达一个点，前往下一个
        self.wp_idx += 1
        if self.wp_idx >= len(self.wps):
            if self.loop and len(self.wps) > 1:
                self.wp_idx = 0
                self.action_state = '循环'
            else:
                self.running = False
                self.wp_idx = 0
                self.action_state = '完成'
        else:
            self.action_state = '导航中 %d/%d' % (
                self.wp_idx + 1, len(self.wps))
        self.dirty = True


# ---------------------------------------------------------------- 界面
class App:
    def __init__(self, root, ros, model):
        self.root = root
        self.ros = ros
        self.model = model
        self.zoom = 2
        self.off_x = 0            # 地图在画布里的居中偏移
        self.off_y = 0
        self._last_draw = 0.0

        root.title('哨兵 - 导航控制台')
        root.configure(bg='#222')

        bar = tk.Frame(root, bg='#2b2b2b')
        bar.pack(side=tk.TOP, fill=tk.X, padx=4, pady=4)

        tk.Button(bar, text='开始', width=6,
                  command=self.start).pack(side=tk.LEFT, padx=2)
        tk.Button(bar, text='暂停', width=6,
                  command=ros.stop).pack(side=tk.LEFT, padx=2)
        tk.Button(bar, text='撤销', width=6,
                  command=self.undo).pack(side=tk.LEFT, padx=2)
        tk.Button(bar, text='清除', width=6,
                  command=self.clear).pack(side=tk.LEFT, padx=2)

        self.loop = tk.BooleanVar(value=False)
        tk.Checkbutton(bar, text='循环', variable=self.loop,
                       bg='#2b2b2b', fg='#ddd', selectcolor='#444',
                       activebackground='#2b2b2b', activeforeground='#fff',
                       command=self.sync_loop).pack(side=tk.LEFT, padx=(8, 2))

        tk.Label(bar, text='朝向(°)', bg='#2b2b2b', fg='#ddd').pack(
            side=tk.LEFT, padx=(10, 2))
        self.yaw_var = tk.StringVar(value='0')
        tk.Spinbox(bar, from_=-180, to=180, increment=15, width=5,
                   textvariable=self.yaw_var).pack(side=tk.LEFT)

        self.show_obst = tk.BooleanVar(value=True)
        tk.Checkbutton(bar, text='障碍', variable=self.show_obst,
                       bg='#2b2b2b', fg='#ddd', selectcolor='#444',
                       activebackground='#2b2b2b', activeforeground='#fff',
                       command=self.refresh).pack(side=tk.LEFT, padx=(10, 2))

        tk.Button(bar, text='+', width=2,
                  command=lambda: self.set_zoom(1)).pack(side=tk.RIGHT, padx=1)
        tk.Button(bar, text='-', width=2,
                  command=lambda: self.set_zoom(-1)).pack(side=tk.RIGHT, padx=1)

        self.canvas = tk.Canvas(root, bg='#303030', highlightthickness=0)
        self.canvas.pack(side=tk.TOP, fill=tk.BOTH, expand=True)
        self.canvas.bind('<Button-1>', self.on_left)
        self.canvas.bind('<Button-3>', self.on_right)
        self.canvas.bind('<Configure>', self.on_resize)
        self.canvas.bind('<Button-4>', lambda e: self.set_zoom(1))    # 滚轮放大
        self.canvas.bind('<Button-5>', lambda e: self.set_zoom(-1))   # 滚轮缩小

        self.status = tk.Label(root, text='', anchor='w', bg='#1c1c1c',
                               fg='#ccc', font=('Courier', 9))
        self.status.pack(side=tk.BOTTOM, fill=tk.X)

        root.bind('<Return>', lambda e: self.start())
        root.bind('<Escape>', lambda e: ros.stop())

        self.img_item = None
        self._ppm = os.path.join(tempfile.gettempdir(), 'goal_gui_map.ppm')
        write_ppm(self._ppm, model.w, model.h, model.px)
        self.base_img = tk.PhotoImage(file=self._ppm)
        self.rebuild()
        self.tick()

    # ---- 视图 ----
    def center(self):
        """算出地图在画布里的居中偏移。窗口被拉大时地图不会缩在左上角。"""
        cw = self.canvas.winfo_width()
        ch = self.canvas.winfo_height()
        iw = self.model.w * self.zoom
        ih = self.model.h * self.zoom
        self.off_x = max(0, (cw - iw) // 2)
        self.off_y = max(0, (ch - ih) // 2)
        return iw, ih

    def on_resize(self, _event):
        self.center()
        if self.img_item is not None:
            self.canvas.coords(self.img_item, self.off_x, self.off_y)
        self.ros.dirty = True

    def rebuild(self):
        z = self.zoom
        img = self.base_img.zoom(z) if z > 1 else self.base_img
        self.zoom_img = img
        self.center()
        self.canvas.delete('all')
        self.img_item = self.canvas.create_image(
            self.off_x, self.off_y, anchor='nw', image=img)
        self.ros.dirty = True

    def set_zoom(self, d):
        self.zoom = max(1, min(6, self.zoom + d))
        self.rebuild()

    def c2w(self, event):
        z = self.zoom
        return self.model.to_world((event.x - self.off_x) / z,
                                   (event.y - self.off_y) / z)

    def w2c(self, x, y):
        i, j = self.model.to_pixel(x, y)
        return i * self.zoom + self.off_x, j * self.zoom + self.off_y

    # ---- 交互 ----
    def on_left(self, event):
        x, y = self.c2w(event)
        yaw = math.radians(float(self.yaw_var.get() or 0))
        self.ros.add_waypoint(x, y, yaw)

    def on_right(self, event):
        x, y = self.c2w(event)
        yaw = math.radians(float(self.yaw_var.get() or 0))
        self.ros.publish_initial(x, y, yaw)

    def start(self):
        self.sync_loop()
        self.ros.start()

    def undo(self):
        self.ros.undo_waypoint()

    def clear(self):
        self.ros.clear_waypoints()

    def sync_loop(self):
        self.ros.loop = self.loop.get()

    def refresh(self):
        self.ros.dirty = True

    # ---- 定时刷新 ----
    def tick(self):
        ros = self.ros
        # 重画节流：原来 0.3 s（≈3 Hz）+ tick 100 ms 检查，车身和动态障碍看着很卡。
        # 现在 0.1 s（10 Hz）+ tick 50 ms，与 /Odometry、/local_costmap 的节奏对齐。
        if ros.dirty and time.time() - self._last_draw > 0.1:
            ros.dirty = False
            self._last_draw = time.time()
            self.redraw()

        bits = []
        if ros.pose:
            bits.append('车(%.2f, %.2f, %.0f°)' % (
                ros.pose[0], ros.pose[1], math.degrees(ros.pose[2])))
        if ros.wps:
            bits.append('航点 %d/%d' % (
                min(ros.wp_idx + 1, len(ros.wps)), len(ros.wps)) +
                (' 循环' if ros.loop and len(ros.wps) > 1 else ''))
        bits.append(ros.action_state)
        if ros.remaining > 0.01:
            bits.append('剩 %.2fm' % ros.remaining)
        if ros.status:
            bits.append('定位:%s %.2f' % (
                STATE_TEXT.get(ros.status.state, '?'), ros.status.score))
        self.status.config(text='   '.join(bits))

        self.root.after(50, self.tick)

    # ---- 绘制 ----
    def odom_to_map(self, x, y):
        ros = self.ros
        if ros.pose is None or ros.odom is None:
            return None
        # 有冻结的 map->odom 就用它：动态障碍和车身用同一个变换，跟着车身平滑移动。
        if getattr(ros, 'map_to_odom', None) is not None:
            tx, ty, tyaw = ros.map_to_odom
            c, s = math.cos(tyaw), math.sin(tyaw)
            return tx + c * x - s * y, ty + s * x + c * y
        mx, my, myaw = ros.pose
        ox, oy, oyaw = ros.odom
        dx, dy = x - ox, y - oy
        co, so = math.cos(oyaw), math.sin(oyaw)
        lx = co * dx + so * dy
        ly = -so * dx + co * dy
        cm, sm = math.cos(myaw), math.sin(myaw)
        return mx + cm * lx - sm * ly, my + sm * lx + cm * ly

    def display_pose(self):
        """车身的显示位姿：用 10 Hz 的 odom 在冻结的 map->odom 上外推。

        直接画 /amcl_pose 的话，AMCL 要移动 0.25 m / 转 0.2 rad 才更新一次，
        慢速行驶时箭头会一格一格跳。位置和朝向仍然由 AMCL 决定。
        """
        ros = self.ros
        if ros.pose is None:
            return None
        if ros.odom is None or getattr(ros, 'map_to_odom', None) is None:
            return ros.pose
        tx, ty, tyaw = ros.map_to_odom
        ox, oy, oyaw = ros.odom
        c, s = math.cos(tyaw), math.sin(tyaw)
        return (tx + c * ox - s * oy, ty + s * ox + c * oy, tyaw + oyaw)

    def draw_obstacles(self):
        ros = self.ros
        cm = ros.costmap
        if cm is None or ros.pose is None or ros.odom is None:
            return
        info = cm.info
        res = info.resolution
        ox, oy = info.origin.position.x, info.origin.position.y
        w, h = info.width, info.height
        d = cm.data
        cw = max(2, int(round(res * self.zoom)))

        for j in range(h):
            base = j * w
            i = 0
            while i < w:
                if d[base + i] < 99:          # 只看致命格，膨胀格不画
                    i += 1
                    continue
                start = i
                hit_hard = False
                while i < w and d[base + i] >= 99:
                    if d[base + i] >= 100:
                        hit_hard = True
                    i += 1
                p0 = self.odom_to_map(ox + start * res, oy + (j + 0.5) * res)
                p1 = self.odom_to_map(ox + (i - 1) * res, oy + (j + 0.5) * res)
                if p0 is None:
                    return
                a = self.w2c(*p0)
                b = self.w2c(*p1)
                self.canvas.create_line(a[0], a[1], b[0], b[1],
                                        fill='#ff3300' if hit_hard else '#ffb877', width=cw, tags='dyn')

    def draw_waypoints(self):
        ros = self.ros
        if not ros.wps:
            return
        pts = [self.w2c(x, y) for x, y, _ in ros.wps]

        # 航线连线：未循环时最后一段不闭合
        seq = pts + ([pts[0]] if (ros.loop and len(pts) > 1) else [])
        for k in range(len(seq) - 1):
            self.canvas.create_line(
                seq[k][0], seq[k][1], seq[k + 1][0], seq[k + 1][1],
                fill='#556677', width=1, dash=(4, 4), tags='dyn')

        for k, (cx, cy) in enumerate(pts):
            cur = (ros.running and k == ros.wp_idx)
            r = 6 if cur else 4
            col = '#ff3333' if cur else '#dddddd'
            self.canvas.create_oval(cx - r, cy - r, cx + r, cy + r,
                                    outline=col, width=2, tags='dyn')
            self.canvas.create_text(cx + r + 4, cy - r - 2,
                                    text=str(k + 1), fill=col,
                                    font=('Courier', 8), anchor='w', tags='dyn')

    def redraw(self):
        ros = self.ros
        self.canvas.delete('dyn')

        if self.show_obst.get():
            self.draw_obstacles()

        if ros.path:
            flat = []
            for x, y in ros.path:
                flat.extend(self.w2c(x, y))
            self.canvas.create_line(*flat, fill='#33dd55', width=2, tags='dyn')

        self.draw_waypoints()

        pose = self.display_pose()
        if pose:
            x, y, yaw = pose
            cx, cy = self.w2c(x, y)
            L = 14
            a1, a2 = yaw + 2.6, yaw - 2.6
            self.canvas.create_polygon(
                cx + L * math.cos(yaw), cy - L * math.sin(yaw),
                cx + L * 0.6 * math.cos(a1), cy - L * 0.6 * math.sin(a1),
                cx + L * 0.6 * math.cos(a2), cy - L * 0.6 * math.sin(a2),
                fill='#3399ff', outline='#ffffff', tags='dyn')


def main():
    rclpy.init()
    ros = RosBridge()
    threading.Thread(target=rclpy.spin, args=(ros,), daemon=True).start()

    try:
        model = MapModel(ros.map_yaml)
    except Exception as e:                                  # noqa: BLE001
        ros.get_logger().error('读地图失败 %s: %s' % (ros.map_yaml, e))
        rclpy.shutdown()
        return

    root = tk.Tk()
    app = App(root, ros, model)
    # 窗口按地图大小定，别默认拉满全屏（否则地图缩在左上角、状态栏被挤出屏幕）
    root.update_idletasks()
    w = model.w * app.zoom + 16
    h = model.h * app.zoom + 96
    sw, sh = root.winfo_screenwidth(), root.winfo_screenheight()
    root.geometry('%dx%d+%d+%d' % (min(w, sw - 40), min(h, sh - 80),
                                   max(0, (sw - w) // 2), 40))
    try:
        root.mainloop()
    finally:
        ros.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
