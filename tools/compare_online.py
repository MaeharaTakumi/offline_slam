#!/usr/bin/env python3
"""走行中の lidarslam（scan_matcher）とオフラインの姿勢を比べる（ホストで実行。numpy・matplotlib）.

  python3 tools/compare_online.py <オフラインの出力フォルダ> <走行中の再生の bag> [--topic /slam_pose]

走行中の再生は localization_tools の replay_outputs.py を LAUNCH_ARGS='matcher:=lidarslam use_ekf:=false' で流したもの
（出力は bags/real/tune/<試行名>）。走行中の /slam_pose（stamp は点群の時刻）と、オフラインのループ閉じ込みなしの姿勢を
同じ stamp どうしで比べる。走行中で解けなかった（点群が落ちた）時刻は比べない。
図は <オフラインの出力フォルダ>/fig/compare_online.png（上から、3 つの高さ z、位置の差、yaw の差）。
オフラインの初期姿勢は走行中の環境（param/<env>/lidarslam.yaml）と同じにしておく。
"""
import argparse
import os
import sqlite3
import sys

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from plot_result import BLUE, ORANGE, open_bag, read_poses, read_topics, setup, style  # noqa: E402

AQUA = '#1baf7a'   # dataviz の参照パレットの slot 3（3 色は全部の組で検証済み。面に対して 3:1 未満なので凡例を必ず付ける）


def open_bag_dir(bag_dir):
    db3 = sorted(f for f in os.listdir(bag_dir) if f.endswith('.db3'))
    if len(db3) != 1:
        raise SystemExit(f'bag の db3 が 1 つでない: {bag_dir}')
    return sqlite3.connect(f'file:{os.path.join(bag_dir, db3[0])}?mode=ro', uri=True)


def yaw_of(q):
    x, y, z, w = q.T
    return np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('offline_dir')
    ap.add_argument('online_bag')
    ap.add_argument('--topic', default='/slam_pose')
    args = ap.parse_args()

    setup()
    topics = read_topics(args.offline_dir)
    off = read_poses(open_bag(args.offline_dir), topics['pose_raw'])
    loop = read_poses(open_bag(args.offline_dir), topics['pose_loop'])
    # PoseWithCovarianceStamped も先頭は PoseStamped と同じ並び（header・pose）なので同じ読み方でよい
    on = read_poses(open_bag_dir(args.online_bag), args.topic)

    t_off = np.round(off[:, 0] * 1e6).astype(np.int64)   # µs で突き合わせる（stamp は同じ点群の時刻）
    t_on = np.round(on[:, 0] * 1e6).astype(np.int64)
    _, i_off, i_on = np.intersect1d(t_off, t_on, return_indices=True)
    if len(i_off) == 0:
        raise SystemExit('同じ stamp の姿勢が無い')
    a, b = off[i_off], on[i_on]
    dp = b[:, 1:4] - a[:, 1:4]
    dh = np.linalg.norm(dp[:, :2], axis=1)
    dz = dp[:, 2]
    dyaw = np.degrees(wrap(yaw_of(b[:, 4:8]) - yaw_of(a[:, 4:8])))
    t = a[:, 0] - off[0, 0]

    print(f'点群（オフライン）: {len(off)}、走行中の {args.topic}: {len(on)}（{100 * len(on) / len(off):.1f} %）、同じ stamp: {len(i_off)}')
    print(f'走行中の最初の解: 録画の {on[0, 0] - off[0, 0]:.2f} s')
    for name, v in (('水平 [m]', dh), ('上下 [m]', np.abs(dz)), ('yaw [deg]', np.abs(dyaw))):
        print(f'差 {name}: 平均 {v.mean():.3f}・中央 {np.median(v):.3f}・最大 {v.max():.3f}（録画の {t[v.argmax()]:.1f} s）・終点 {v[-1]:.3f}')
    d_off = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(off[:, 1:4], axis=0), axis=1))])
    print(f'進んだ距離（オフライン）: {d_off[-1]:.1f} m')

    fig, (ax0, ax1, ax2) = plt.subplots(3, 1, figsize=(6.4, 8.0), sharex=True)
    style(ax0)
    ax0.plot(t, b[:, 3], color=BLUE, lw=2.6, label=f'Online scan_matcher ({args.topic})')
    ax0.plot(t, a[:, 3], color=ORANGE, lw=1.8, label='Offline, without loop closure')
    ax0.plot(t, loop[i_off, 3], color=AQUA, lw=1.1, label='Offline, with loop closure')
    ax0.set_ylabel('Height z [m]')
    ax0.set_title('Height of the LiDAR')
    ax0.legend(loc='best', fontsize=8, frameon=True)
    style(ax1)
    ax1.plot(t, dh, color=BLUE, lw=2.6, label='Horizontal')
    ax1.plot(t, dz, color=ORANGE, lw=1.1, label='Vertical (online - offline)')
    ax1.set_ylabel('Position difference [m]')
    ax1.set_title('Online - offline (without loop closure)')
    ax1.legend(loc='best', fontsize=8, frameon=True)
    style(ax2)
    ax2.plot(t, dyaw, color=BLUE, lw=1.6)
    ax2.set_xlabel('Time from the first cloud [s]')
    ax2.set_ylabel('Yaw difference [deg]')
    ax2.set_title('Yaw difference (online - offline)')
    ax2.set_xlim(0, t[-1])
    fig.tight_layout()
    fig_dir = os.path.join(args.offline_dir, 'fig')
    os.makedirs(fig_dir, exist_ok=True)
    out = os.path.join(fig_dir, 'compare_online.png')
    fig.savefig(out, dpi=150, bbox_inches='tight')
    print(f'図: {out}')


if __name__ == '__main__':
    main()
