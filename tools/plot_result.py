#!/usr/bin/env python3
"""offline_slam の出力（docker/data/output/<出力名>/）から確かめの図を描く（ホストで実行。numpy・matplotlib）.

  python3 tools/plot_result.py <出力フォルダ> [--every N] [--slice ZMIN ZMAX]

出力の bag だけを読む（点群と 2 つの姿勢。ROS は使わない）。図は <出力フォルダ>/fig/ に置く：
  trajectory.png   ループ閉じ込みなし・ありの軌跡（上から見た図）
  correction.png   進んだ距離ごとの高さ z（なし・あり）と、ループ閉じ込みによる位置の補正（水平・上下）
  map_overlap.png  ループを見つけた場所の地図（なし・あり）。点群を姿勢で map に置き、1 回目に通ったときと
                   戻ってきたとき（最初に採用したループの点群から後）で色を分ける。壁が重なるかを見る
地図は N 個ごと（既定 10）の点群の、LiDAR の高さ ZMIN〜ZMAX [m]（既定 -0.3〜0.5、壁が線に見える）の点を使う。
"""
import argparse
import os
import re
import sqlite3
import struct

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

# 色は dataviz の参照パレットの categorical slot 1・2（validate_palette.js で確かめた）と面・文字色
BLUE, ORANGE = '#2a78d6', '#eb6834'
SURFACE, INK, INK2, GRID = '#fcfcfb', '#0b0b0b', '#52514e', '#e4e3df'


def setup():
    plt.rcParams.update({
        'font.size': 10, 'axes.edgecolor': 'black', 'axes.labelcolor': INK2, 'xtick.color': INK2,
        'ytick.color': INK2, 'text.color': INK, 'axes.titlecolor': INK, 'axes.titlesize': 10,
        'axes.titleweight': 'bold', 'axes.titlelocation': 'left'})


def style(ax):
    """面の色・目盛り線・枠（4 辺とも黒）."""
    ax.set_facecolor(SURFACE)
    ax.grid(color=GRID, lw=0.8)
    ax.set_axisbelow(True)
    for spine in ax.spines.values():
        spine.set_visible(True)
        spine.set_color('black')
        spine.set_linewidth(0.8)


def open_bag(out_dir):
    bag_dir = os.path.join(out_dir, 'bag')
    db3 = [f for f in os.listdir(bag_dir) if f.endswith('.db3')]
    if len(db3) != 1:
        raise SystemExit(f'bag の db3 が 1 つでない: {bag_dir}')
    return sqlite3.connect(f'file:{os.path.join(bag_dir, db3[0])}?mode=ro', uri=True)


def topic_rows(db, topic):
    row = db.execute('select id from topics where name=?', (topic,)).fetchone()
    if row is None:
        raise SystemExit(f'bag にトピック {topic} がない')
    return db.execute('select timestamp, data from messages where topic_id=? order by timestamp', (row[0],))


def read_topics(out_dir):
    """使った設定の写しから出力のトピック名を読む（yaml の 1 行ずつ。PyYAML に頼らない）."""
    names = {}
    for line in open(os.path.join(out_dir, 'offline_slam.yaml')):
        m = re.match(r'\s+(point_cloud|pose_raw|pose_loop):\s*(\S+)', line)
        if m:
            names[m.group(1)] = m.group(2)   # output は input の後に書いてあるので上書きされる
    return names


def read_poses(db, topic):
    """geometry_msgs/PoseStamped（CDR）→ [t, x, y, z, qx, qy, qz, qw]."""
    out = []
    for _, data in topic_rows(db, topic):
        o = 4
        sec, nsec = struct.unpack_from('<iI', data, o)
        o += 8
        n = struct.unpack_from('<I', data, o)[0]
        o += 4 + n
        o = 4 + ((o - 4 + 7) & ~7)   # double は 8 バイト境界（CDR の先頭 4 バイトの後から数える）
        out.append((sec + nsec * 1e-9, *struct.unpack_from('<7d', data, o)))
    return np.array(out)


def parse_cloud_xyz(data):
    """sensor_msgs/PointCloud2（CDR）→ (N, 3) の x, y, z（float32 の x・y・z を前提）."""
    def align4(o):
        return 4 + ((o - 4 + 3) & ~3)
    o = 4 + 8
    n = struct.unpack_from('<I', data, o)[0]
    o = align4(o + 4 + n)
    o += 8   # height, width
    nf = struct.unpack_from('<I', data, o)[0]
    o += 4
    offsets = {}
    for _ in range(nf):
        o = align4(o)
        n = struct.unpack_from('<I', data, o)[0]
        name = data[o + 4:o + 4 + n - 1].decode()
        o = align4(o + 4 + n)
        offsets[name] = struct.unpack_from('<I', data, o)[0]
        o += 5
        o = align4(o)
        o += 4
    o += 1   # is_bigendian
    o = align4(o)
    point_step, _ = struct.unpack_from('<II', data, o)
    o += 8
    n = struct.unpack_from('<I', data, o)[0]
    o += 4
    dtype = np.dtype({'names': ['x', 'y', 'z'], 'formats': ['<f4'] * 3,
                      'offsets': [offsets['x'], offsets['y'], offsets['z']], 'itemsize': point_step})
    pts = np.frombuffer(data, dtype=dtype, count=n // point_step, offset=o)
    xyz = np.stack([pts['x'], pts['y'], pts['z']], axis=1).astype(np.float64)
    return xyz[np.isfinite(xyz).all(axis=1)]


def rotation(q):
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def accepted_loops(out_dir):
    """log.txt の採用したループ → [(新しい部分地図, 候補, 点群の番号)]."""
    loops = []
    pat = re.compile(r'ループの候補: 部分地図 (\d+) → (\d+)（点群 (\d+)、.* 採用$')
    for line in open(os.path.join(out_dir, 'log.txt')):
        m = pat.match(line.rstrip('\n'))
        if m:
            loops.append(tuple(int(g) for g in m.groups()))
    return loops


def plot_trajectory(raw, loop, out_png):
    span = np.ptp(raw[:, 1:3], axis=0) + 10.0
    width = 8.0
    fig, ax = plt.subplots(figsize=(width, min(8.0, max(3.0, width * span[1] / span[0] + 1.2))))
    style(ax)
    ax.plot(raw[:, 1], raw[:, 2], color=BLUE, lw=2.6, label='Without loop closure')
    ax.plot(loop[:, 1], loop[:, 2], color=ORANGE, lw=1.1, label='With loop closure')
    ax.plot(raw[0, 1], raw[0, 2], 'o', ms=8, color=INK, mfc='none', mew=1.5, label='Start')
    ax.set_aspect('equal', adjustable='box')
    ax.set_xlim(raw[:, 1].min() - 5, raw[:, 1].max() + 5)
    ax.set_ylim(raw[:, 2].min() - 5, raw[:, 2].max() + 5)
    ax.set_xlabel('x [m]')
    ax.set_ylabel('y [m]')
    ax.set_title('Trajectory of the LiDAR (map frame)')
    ax.legend(loc='best', fontsize=8, frameon=True)
    fig.tight_layout()
    fig.savefig(out_png, dpi=150, bbox_inches='tight')
    plt.close(fig)


def plot_correction(raw, loop, out_png):
    """上：高さ z（なし・あり）、下：ループ閉じ込みによる位置の補正（水平・上下）。横軸は進んだ距離."""
    d = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(raw[:, 1:4], axis=0), axis=1))])
    corr = loop[:, 1:4] - raw[:, 1:4]
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(6.4, 5.6), sharex=True)
    style(ax1)
    ax1.plot(d, raw[:, 3], color=BLUE, lw=2.6, label='Without loop closure')
    ax1.plot(d, loop[:, 3], color=ORANGE, lw=1.1, label='With loop closure')
    ax1.set_ylabel('Height z [m]')
    ax1.set_title('Height of the LiDAR')
    ax1.legend(loc='best', fontsize=8, frameon=True)
    style(ax2)
    ax2.plot(d, np.linalg.norm(corr[:, :2], axis=1), color=BLUE, lw=2.6, label='Horizontal (x, y)')
    ax2.plot(d, np.abs(corr[:, 2]), color=ORANGE, lw=1.1, label='Vertical (z)')
    ax2.set_xlabel('Travelled distance (without loop closure) [m]')
    ax2.set_ylabel('Position correction [m]')
    ax2.set_title('Correction by loop closure (p_loop - p_raw)')
    ax2.set_xlim(0, d[-1])
    ax2.set_ylim(bottom=0)
    ax2.legend(loc='best', fontsize=8, frameon=True)
    fig.tight_layout()
    fig.savefig(out_png, dpi=150, bbox_inches='tight')
    plt.close(fig)


def voxel_unique(xy, leaf=0.1):
    """上から見た点を leaf [m] の格子で間引く（描く点を減らす）."""
    if len(xy) == 0:
        return xy
    keys = np.floor(xy / leaf).astype(np.int64)
    _, idx = np.unique(keys, axis=0, return_index=True)
    return xy[np.sort(idx)]


def plot_map_overlap(db, topics, raw, loop, loops, every, zslice, out_png):
    if not loops:
        print('採用したループが無いので map_overlap.png は描かない')
        return
    split = min(k for _, _, k in loops)   # 最初に採用したループの点群から後を「戻ってきたとき」とする
    # ループを見つけた場所（新しい部分地図の点群の位置）を 15 m 以内でまとめ、多くて 3 か所を拡大する
    centers = []
    for _, _, k in sorted(loops, key=lambda t: t[2]):
        p = raw[k, 1:3]
        for c in centers:
            if np.linalg.norm(c['sum'] / c['n'] - p) < 15.0:
                c['sum'] += p
                c['n'] += 1
                break
        else:
            centers.append({'sum': p.copy(), 'n': 1})
    centers = [c['sum'] / c['n'] for c in sorted(centers, key=lambda c: -c['n'])[:3]]

    first = {'raw': [], 'loop': []}
    second = {'raw': [], 'loop': []}
    for k, (_, data) in enumerate(topic_rows(db, topics['point_cloud'])):
        if k % every:
            continue
        xyz = parse_cloud_xyz(data)
        xyz = xyz[(xyz[:, 2] > zslice[0]) & (xyz[:, 2] < zslice[1])]
        target = second if k >= split else first
        for key, poses in (('raw', raw), ('loop', loop)):
            pw = xyz @ rotation(poses[k, 4:8]).T + poses[k, 1:4]
            target[key].append(pw[:, :2])
    pts = {name: {key: voxel_unique(np.concatenate(v[key])) for key in v} for name, v in
           (('first', first), ('second', second))}

    half = 10.0
    fig, axes = plt.subplots(len(centers), 2, figsize=(9.0, 4.4 * len(centers)), squeeze=False)
    for r, c in enumerate(centers):
        for col, (key, title) in enumerate((('raw', 'Without loop closure'), ('loop', 'With loop closure'))):
            ax = axes[r][col]
            style(ax)
            for name, color, label in (('first', BLUE, 'First pass'), ('second', ORANGE, 'Revisit (after the first loop)')):
                p = pts[name][key]
                m = (np.abs(p[:, 0] - c[0]) < half) & (np.abs(p[:, 1] - c[1]) < half)
                ax.scatter(p[m, 0], p[m, 1], s=0.6, color=color, lw=0, label=label, rasterized=True)
            ax.set_xlim(c[0] - half, c[0] + half)
            ax.set_ylim(c[1] - half, c[1] + half)
            ax.set_aspect('equal')
            ax.set_xlabel('x [m]')
            ax.set_ylabel('y [m]')
            ax.set_title(f'{title} (around x={c[0]:.0f}, y={c[1]:.0f})')
            if r == 0 and col == 0:
                ax.legend(loc='upper right', fontsize=8, markerscale=12, frameon=True)
    fig.tight_layout()
    fig.savefig(out_png, dpi=150, bbox_inches='tight')
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('out_dir')
    ap.add_argument('--every', type=int, default=10)
    ap.add_argument('--slice', type=float, nargs=2, default=(-0.3, 0.5), metavar=('ZMIN', 'ZMAX'))
    args = ap.parse_args()

    setup()
    topics = read_topics(args.out_dir)
    db = open_bag(args.out_dir)
    raw = read_poses(db, topics['pose_raw'])
    loop = read_poses(db, topics['pose_loop'])
    if len(raw) != len(loop) or not np.array_equal(raw[:, 0], loop[:, 0]):
        raise SystemExit('2 つの姿勢の数か時刻が合わない')
    fig_dir = os.path.join(args.out_dir, 'fig')
    os.makedirs(fig_dir, exist_ok=True)
    plot_trajectory(raw, loop, os.path.join(fig_dir, 'trajectory.png'))
    plot_correction(raw, loop, os.path.join(fig_dir, 'correction.png'))
    plot_map_overlap(db, topics, raw, loop, accepted_loops(args.out_dir), args.every, args.slice,
                     os.path.join(fig_dir, 'map_overlap.png'))
    print(f'図: {fig_dir}')


if __name__ == '__main__':
    main()
