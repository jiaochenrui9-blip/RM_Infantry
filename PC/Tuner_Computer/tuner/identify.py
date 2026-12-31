# -*- coding: utf-8 -*-
"""
从激励录波里辨识一个轴的转动惯量、重力和摩擦。

模型（输出电流 A 对云台的转动做回归）：
    yaw    i = 库仑 × sign(ω) + 粘滞 × ω + (J / Kt) × α
    pitch  i = 重力 × cos(编码器角) + 库仑 × sign(ω) + (J / Kt) × α
ω、α、θ 是局部二次拟合的一次、二次（×2）、常数项，电流按同一个时间窗取平均；α 用 rad/s²。

用工具变量：实际角加速度里混着传动弹性的晃动（yaw 约 33 Hz），它和电流里的噪声相关，普通最小二乘的 J 偏小、
随窗口变。回归量 X 用实际转动，工具变量 Z 用斜坡目标的同名量（只由指令决定），b = (ZᵀX)⁻¹ Zᵀy。

只用云台真在转的点：斜坡转速、实际转速都过门槛且同向，斜坡角加速度不超上限。起步时斜坡已经在走、云台还没
挣开静摩擦的点要去掉，留着的话 J 偏小 10%～15%（±2° 方波的录波）。

直接分析录波 csv（上位机「CSV」按钮导出的格式，.gz 也行）：
    python <本文件> 录波.csv [更多…]
轴按文件名里的 Yaw / Pitch 认。
"""

import csv
import gzip
import math
import sys
from pathlib import Path

KT = 0.81                   # 输出轴力矩常数 N·m/A（gimbal.c 的 GIMBAL_KT_NM_PER_A）
WINDOW_MS = 24.0            # 局部拟合的时间窗
MIN_DPS = {"yaw": 40.0, "pitch": 15.0}     # 斜坡和实际转速的门槛
MAX_RAMP_ACCEL = 2200.0     # 斜坡角加速度超过它的点不用（°/s²）
MIN_POINTS = 100            # 能用的点太少，结果不可信
MIN_ONE_WAY = 30            # 两个方向各要这么多点，不然摩擦和重力（粘滞）分不开
D2R = math.pi / 180.0


def closed_loop(row) -> bool:
    """row = (车端时间 ms, 8 个通道)。无力时通道 0、1、2 都是编码器角，目标转速、电流、前馈、I 项全是 0"""
    _, cmd, _, ramp, rate_target, _, current, ff, iterm = row
    return not (ramp == cmd and rate_target == 0.0 and current == 0.0 and ff == 0.0 and iterm == 0.0)


def unwrap(angles):
    """跨 ±180° 接着走"""
    out = [angles[0]]
    for a in angles[1:]:
        out.append(out[-1] + (a - out[-1] + 180.0) % 360.0 - 180.0)
    return out


def _solve(a, b):
    """解 n 元线性方程组 a x = b（列主元消去）"""
    n = len(b)
    m = [row[:] + [v] for row, v in zip(a, b)]
    for c in range(n):
        p = max(range(c, n), key=lambda r: abs(m[r][c]))
        if abs(m[p][c]) < 1e-12:
            raise ValueError("数据不够分出这几项：两个方向的转动都要有")
        m[c], m[p] = m[p], m[c]
        for r in range(c + 1, n):
            f = m[r][c] / m[c][c]
            m[r] = [x - f * y for x, y in zip(m[r], m[c])]
    x = [0.0] * n
    for r in range(n - 1, -1, -1):
        x[r] = (m[r][n] - sum(m[r][k] * x[k] for k in range(r + 1, n))) / m[r][r]
    return x


def _quad(tau, y):
    """y = c0 + c1 τ + c2 τ² 的最小二乘"""
    s = [0.0] * 5
    v = [0.0] * 3
    for t, value in zip(tau, y):
        p = 1.0
        for k in range(5):
            s[k] += p
            if k < 3:
                v[k] += value * p
            p *= t
    return _solve([s[0:3], s[1:4], s[2:5]], v)


def _points(rows, axis):
    """挑出能用的点 -> [(时刻, 转向, z, x, y)]"""
    t = [r[0] for r in rows]
    act = unwrap([r[2] for r in rows])
    ramp = unwrap([r[3] for r in rows])
    cur = [r[6] for r in rows]
    closed = [closed_loop(r) for r in rows]
    vmin, half = MIN_DPS[axis], 0.5 * WINDOW_MS
    out = []
    lo = hi = 0
    for i in range(1, len(rows) - 1):
        if ramp[i + 1] == ramp[i - 1]:          # 斜坡没在走，不用拟合
            continue
        while t[lo] < t[i] - half:
            lo += 1
        while hi < len(rows) and t[hi] <= t[i] + half:
            hi += 1
        if hi - lo < 4 or t[hi - 1] - t[lo] < 0.75 * WINDOW_MS or not all(closed[lo:hi]):
            continue
        tau = [(t[k] - t[i]) * 1e-3 for k in range(lo, hi)]
        r0, rv, ra = _quad(tau, ramp[lo:hi])
        a0, av, aa = _quad(tau, act[lo:hi])
        ra, aa = 2.0 * ra, 2.0 * aa
        if abs(rv) <= vmin or abs(av) <= vmin or av * rv <= 0.0 or abs(ra) >= MAX_RAMP_ACCEL:
            continue
        sign_r, sign_a = math.copysign(1.0, rv), math.copysign(1.0, av)
        if axis == "yaw":
            z = (sign_r, rv, ra * D2R)
            x = (sign_a, av, aa * D2R)
        else:
            z = (math.cos(r0 * D2R), sign_r, ra * D2R)
            x = (math.cos(a0 * D2R), sign_a, aa * D2R)
        out.append((t[i], sign_r, z, x, sum(cur[lo:hi]) / (hi - lo)))
    return out


def _fit(points, axis):
    """-> 这些点回归出来的几项；两个方向的点数不够时抛 ValueError"""
    up = sum(p[1] > 0.0 for p in points)
    if min(up, len(points) - up) < MIN_ONE_WAY:
        raise ValueError(f"两个方向的转动要各有 {MIN_ONE_WAY} 个点以上，现在是 {up} / {len(points) - up}")
    zx = [[0.0] * 3 for _ in range(3)]
    zy = [0.0] * 3
    for _, _, z, x, y in points:
        for a in range(3):
            for b in range(3):
                zx[a][b] += z[a] * x[b]
            zy[a] += z[a] * y
    b0, b1, b2 = _solve(zx, zy)
    out = {"J": b2 * KT, "n": len(points)}
    if axis == "yaw":
        return dict(out, friction=b0, viscous=b1)
    return dict(out, gravity=b0, friction=b1)


def identify(rows, axis):
    """rows = [(车端时间 ms, 8 个通道)]，云台波形组的通道顺序，按时间排；axis = "yaw" / "pitch"。
    -> {"J": kg·m², "friction": A, "viscous": A/(°/s)（yaw）或 "gravity": A（pitch）, "n": 用上的点数,
        "halves": 按时间分成前后两半各算一遍的同样几项；算不出来是 None。差得多说明数据不干净}
    能用的点不够时抛 ValueError"""
    points = _points(rows, axis) if len(rows) >= 3 else []
    if len(points) < MIN_POINTS:
        raise ValueError(f"能用的点只有 {len(points)} 个（要 {MIN_POINTS} 个以上）：云台没怎么动，或者丢帧太多")
    result = _fit(points, axis)
    middle = 0.5 * (points[0][0] + points[-1][0])
    try:
        halves = [_fit([p for p in points if (p[0] < middle) == first], axis) for first in (True, False)]
    except ValueError:
        halves = None
    return dict(result, halves=halves)


def load_csv(path):
    """上位机导出的波形 csv -> [(车端时间 ms, 8 个通道)]"""
    path = Path(path)
    opener = gzip.open if path.suffix == ".gz" else open
    with opener(path, "rt", encoding="utf-8-sig", newline="") as f:
        reader = csv.reader(f)
        next(reader)
        return [tuple(float(v) for v in line) for line in reader if line]


def describe(result, axis) -> str:
    if axis == "yaw":
        return (f"J {result['J']:.4f} kg·m²  库仑 {result['friction']:.3f} A  "
                f"粘滞 {result['viscous']:.4f} A/(°/s)  （{result['n']} 点）")
    return (f"重力 {result['gravity']:.3f} A  J {result['J']:.4f} kg·m²  库仑 {result['friction']:.3f} A  "
            f"（{result['n']} 点）")


def main(argv) -> int:
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    if not argv:
        print(__doc__.strip())
        return 2
    for name in argv:
        axis = "pitch" if "pitch" in Path(name).name.lower() else "yaw" if "yaw" in Path(name).name.lower() else None
        if axis is None:
            print(f"{name}：文件名里没有 Yaw / Pitch，认不出是哪个轴")
            continue
        try:
            result = identify(load_csv(name), axis)
        except (OSError, ValueError) as exc:
            print(f"{name}：{exc}")
            continue
        print(f"{Path(name).name}\n    {describe(result, axis)}")
        for half, label in zip(result["halves"] or (), ("前一半", "后一半")):
            print(f"    {label}：{describe(half, axis)}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
