#!/usr/bin/env python3
"""暴力匹配定位：用当前激光扫描在地图上搜一遍，独立估计车在哪。

不依赖 AMCL，也不依赖初始位姿。原理很朴素：
  假设车在 (x, y, θ)，把每条激光的端点投到地图上；
  位姿对的话，端点应该大量落在墙上。
  遍历所有位姿，取命中率最高的。

它比 AMCL 靠得住的地方在于 —— 它会把**前几名候选**都列出来。
如果第一名 0.97、第二名 0.95，说明这个位置本来就有歧义，谁都定不住；
如果第一名 0.97、第二名 0.62，那就是唯一解，可以放心用。

用法:
  ros2 run sentinel_localization locate                  # 只算，不动 AMCL
  ros2 run sentinel_localization locate --apply          # 算完直接灌给 AMCL
  ros2 run sentinel_localization locate --top 6          # 多看几个候选
  ros2 run sentinel_localization locate --map /home/cat/maps/field_v2.yaml
"""

import argparse
import math
import sys
import time

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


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
    return w, h, np.frombuffer(data[i:i + w * h], dtype=np.uint8).reshape(h, w)


class Map:
    def __init__(self, yaml_path):
        meta = yaml.safe_load(open(yaml_path))
        self.res = float(meta['resolution'])
        self.ox, self.oy = float(meta['origin'][0]), float(meta['origin'][1])
        img = meta['image']
        if not img.startswith('/'):
            img = yaml_path.rsplit('/', 1)[0] + '/' + img
        self.W, self.H, self.px = read_pgm(img)

        # 占据格膨胀 3 格（±15cm），容忍栅格化和标定误差
        hit = self.px < 100
        for _ in range(3):
            d = hit.copy()
            d[1:, :] |= hit[:-1, :]
            d[:-1, :] |= hit[1:, :]
            d[:, 1:] |= hit[:, :-1]
            d[:, :-1] |= hit[:, 1:]
            hit = d
        self.hit = hit

    def cell_kind(self, x, y):
        i = int((x - self.ox) / self.res)
        j = int((self.H - 1) - (y - self.oy) / self.res)
        if not (0 <= i < self.W and 0 <= j < self.H):
            return '界外'
        v = self.px[j, i]
        if v < 100:
            return '墙'
        if v > 240:
            return '空闲'
        return '未知'


# ---------------------------------------------------------------- 激光
def get_scan(timeout=8.0):
    rclpy.init()
    n = rclpy.create_node('locate_probe')
    got = []
    n.create_subscription(LaserScan, '/scan', lambda m: got.append(m),
                          qos_profile_sensor_data)
    t0 = time.time()
    while not got and time.time() - t0 < timeout:
        rclpy.spin_once(n, timeout_sec=0.1)
    n.destroy_node()
    rclpy.shutdown()
    return got[-1] if got else None


# ---------------------------------------------------------------- 匹配


def _hit_or_zero(m, X, Y):
    """把一批世界坐标点查障碍图，返回 float32 的 0/1 数组。

    **地图外的点算未命中**（返回 0），不能 np.clip 到边界格——
    否则当地图边界恰好是障碍时，任何把光束甩出地图的位姿都会被
    全部判为"命中"，刷出 1.000 的假满分（2026-12-13 排查到）。
    """
    fi = ((X - m.ox) / m.res).astype(np.int32)
    fj = ((m.H - 1) - (Y - m.oy) / m.res).astype(np.int32)
    inside = (fi >= 0) & (fi < m.W) & (fj >= 0) & (fj < m.H)
    ii = np.clip(fi, 0, m.W - 1)
    jj = np.clip(fj, 0, m.H - 1)
    return np.where(inside, m.hit[jj, ii], False).astype(np.float32)


def nms_candidates(m, r, ang, top_k, sep):
    """粗搜 -> 非极大值抑制 -> 取前 top_k 个互相隔开的候选。"""
    xc = np.arange(m.ox + 0.3, m.ox + m.W * m.res - 0.3, 0.25)
    yc = np.arange(m.oy + 0.3, m.oy + m.H * m.res - 0.3, 0.25)
    XC, YC = np.meshgrid(xc, yc)
    yaws = np.deg2rad(np.arange(-180, 180, 15))

    flat = []          # (score, x, y, yaw)
    for yaw in yaws:
        a = ang + yaw
        ca, sa = np.cos(a), np.sin(a)
        acc = np.zeros(XC.shape, dtype=np.float32)
        for k in range(len(r)):
            acc += _hit_or_zero(m, XC + r[k] * ca[k], YC + r[k] * sa[k])
        acc /= len(r)
        idx = np.argsort(acc, axis=None)[::-1][:200]
        for f in idx:
            yy, xx = np.unravel_index(f, acc.shape)
            flat.append((float(acc[yy, xx]), float(XC[yy, xx]), float(YC[yy, xx]), float(yaw)))

    flat.sort(key=lambda t: -t[0])
    picked = []
    for c in flat:
        if all((c[1] - p[1]) ** 2 + (c[2] - p[2]) ** 2 > sep * sep for p in picked):
            picked.append(c)
        if len(picked) >= top_k:
            break
    return picked


def refine(m, r, ang, cand, span_xy=0.6, step=0.05, span_yaw=0.2, step_yaw=0.025):
    """在候选周围精搜。"""
    xs = np.arange(cand[1] - span_xy, cand[1] + span_xy + 1e-9, step)
    ys = np.arange(cand[2] - span_xy, cand[2] + span_xy + 1e-9, step)
    XS, YS = np.meshgrid(xs, ys)
    yaws = np.arange(cand[3] - span_yaw, cand[3] + span_yaw + 1e-9, step_yaw)
    best = None
    for yaw in yaws:
        a = ang + yaw
        ca, sa = np.cos(a), np.sin(a)
        acc = np.zeros(XS.shape, dtype=np.float32)
        for k in range(len(r)):
            acc += _hit_or_zero(m, XS + r[k] * ca[k], YS + r[k] * sa[k])
        acc /= len(r)
        f = int(np.argmax(acc))
        score = float(acc.flat[f])
        if best is None or score > best[0]:
            yy, xx = np.unravel_index(f, acc.shape)
            best = (score, float(XS[yy, xx]), float(YS[yy, xx]), float(yaw))
    return best


def publish_pose(x, y, yaw):
    rclpy.init()
    n = rclpy.create_node('locate_apply')
    pub = n.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
    t0 = time.time()
    while pub.get_subscription_count() < 1 and time.time() - t0 < 10.0:
        rclpy.spin_once(n, timeout_sec=0.1)

    m = PoseWithCovarianceStamped()
    m.header.frame_id = 'map'
    m.pose.pose.position.x = x
    m.pose.pose.position.y = y
    m.pose.pose.orientation.z = math.sin(yaw / 2.0)
    m.pose.pose.orientation.w = math.cos(yaw / 2.0)
    m.pose.covariance[0] = 0.09
    m.pose.covariance[7] = 0.09
    m.pose.covariance[35] = 0.03

    t0 = time.time()
    while time.time() - t0 < 2.0:
        m.header.stamp = n.get_clock().now().to_msg()
        pub.publish(m)
        rclpy.spin_once(n, timeout_sec=0.1)
    n.destroy_node()
    rclpy.shutdown()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--map', default='/home/cat/maps/field.yaml')
    ap.add_argument('--apply', action='store_true', help='把结果灌给 AMCL')
    ap.add_argument('--top', type=int, default=4)
    ap.add_argument('--beams', type=int, default=90)
    ap.add_argument('--min-score', type=float, default=0.80,
                    help='--apply 时低于这个分不动 AMCL')
    ap.add_argument('--min-gap', type=float, default=0.05,
                    help='第一名要比第二名高这么多才认为无歧义')
    args = ap.parse_args()

    m = Map(args.map)
    scan = get_scan()
    if scan is None:
        print('没拿到 /scan —— 检查 FAST-LIO 和 pointcloud_to_laserscan 起来没')
        return 1

    r = np.array(scan.ranges, dtype=np.float32)
    ang = scan.angle_min + scan.angle_increment * np.arange(len(r), dtype=np.float32)
    ok = np.isfinite(r) & (r > scan.range_min) & (r < min(12.0, scan.range_max))
    r, ang = r[ok], ang[ok]
    if len(r) < 10:
        print('有效激光太少（%d 条），周围太空旷或者雷达有问题' % len(r))
        return 1
    if len(r) < 50:
        print('⚠ 有效激光只有 %d 条（正常 500+）。这种"贴脸短扫描"会让多个位姿'
              '并列满分，定位结果不可信。' % len(r))
    keep = np.linspace(0, len(r) - 1, min(args.beams, len(r))).astype(int)
    r, ang = r[keep], ang[keep]

    print('地图 %dx%d @ %.3f m,  用 %d 条光束，中位距离 %.2f m'
          % (m.W, m.H, m.res, len(r), float(np.median(r))))
    print()

    t0 = time.time()
    cands = nms_candidates(m, r, ang, args.top, sep=1.2)
    print('粗搜 %d 个候选，用时 %.1fs，逐个精搜...' % (len(cands), time.time() - t0))

    results = []
    for c in cands:
        results.append(refine(m, r, ang, c))
    results.sort(key=lambda t: -t[0])

    print()
    print('  排名    X       Y      朝向     得分    地图上')
    print('  ' + '-' * 52)
    for k, (s, x, y, yaw) in enumerate(results, 1):
        print('  %2d   %7.3f %7.3f  %6.1f°  %6.3f   %s' % (
            k, x, y, math.degrees(yaw), s, m.cell_kind(x, y)))

    b = results[0]
    ambiguity = (len(results) > 1 and results[0][0] - results[1][0] < args.min_gap)
    print()
    if ambiguity:
        print('⚠ 歧义: 第一名只比第二名高 %.3f，这个位置在地图上不唯一。'
              % (results[0][0] - results[1][0]))
        print('  地图特征不足，AMCL 定不住是正常的 —— 需要补建图。')
    else:
        gap = results[0][0] - results[1][0] if len(results) > 1 else 1.0
        print('✓ 唯一解: 领先第二名 %.3f' % gap)

    if args.apply:
        if len(r) < 50:
            print('✗ 有效激光只有 %d 条，拒绝写入 AMCL（这种扫描会给出假解）' % len(r))
        elif b[0] < args.min_score:
            print('✗ 最高分 %.3f 低于阈值 %.2f，不写入 AMCL' % (b[0], args.min_score))
        elif ambiguity:
            print('✗ 有歧义，拒绝写入 AMCL（写进去也会漂）')
        else:
            publish_pose(b[1], b[2], b[3])
            print('✓ 已写入 AMCL: (%.3f, %.3f, %.1f°)' % (b[1], b[2], math.degrees(b[3])))
    return 0


if __name__ == '__main__':
    sys.exit(main())
