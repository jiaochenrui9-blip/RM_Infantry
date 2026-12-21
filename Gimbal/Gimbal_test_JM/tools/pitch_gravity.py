#!/usr/bin/env python3
"""测 pitch 的重力（定 GIMBAL_PITCH_GRAVITY_FF 用）：模式 1 下让 pitch 慢慢匀速往上扫一趟、再往下扫一趟，按角度分格。
匀速时 J·dω/dt = 0，电流 = 重力 ± 摩擦（摩擦跟着运动方向反号）：上、下两趟取平均就是重力，差的一半是摩擦。
再拟合 重力 = A·cos(pitch)：gimbal.c 里前馈是 GIMBAL_PITCH_GRAVITY_FF × cos(编码器 pitch)，A 就是该填的值。

用法（程序在跑、云台在模式 1，pitch 的增益要能稳住、带积分；gimbal_watch.py 开着也行）。路径写全：
    python C:/Project/RM_Infantry/Gimbal/Gimbal_test_JM/tools/pitch_gravity.py
    pitch_gravity.py --low -9.5 --high 4.5 --speed 5 --bin 2
    pitch_gravity.py --speed 10 --speed-kp 0.015 --speed-ki 0.15 --angle-kp 8
                                        这次测量临时用这组 pitch 增益，测完（包括出事、Ctrl+C）改回去
    pitch_gravity.py --plot             测完画电流对角度的图（存 png、弹窗口，关掉窗口脚本才结束）
- 电流用发给电机的总电流（速度环 + 现在的重力前馈），所以现在前馈给多少都不影响结果。
- 只统计确实在动的采样：最近 50 ms 里朝扫描方向走了扫描速度一半以上的距离。静摩擦大、增益小时 pitch 卡住，
  等积分攒够电流再窜一下（一卡一窜），卡住时电流可以是静摩擦范围里的任何值，不能算。每一趟另打在动的比例、
  最多落后指令多少度、最长卡住多久；在动的不到 70% 时结果不可信，加大增益再测。
- 匀速是电脑一点点改 pitch_deg（约每 10 ms 一步）：板子上的斜坡有加速度限制，每一小步 10 ms 内走不完，
  斜坡速度在扫描速度上下起伏（5°/s 时约 2.5~7.5°/s），速度前馈跟着起伏，电流会带纹波，所以每格取中位数。
- 加速度前馈的 J 不是 0 时，斜坡每一小步都是先加速、再减速，加速度前馈跟着在 ±J·最大加速度/Kt 之间跳（J 0.012 时约
  ±0.26 A），电流分成几层，中位数也压不住：测的时候先把 pitch 的 J 改成 0，测完（包括出事、Ctrl+C）改回去。
- 模式 1 的速度环用电机转速，JM 一格 0.1 rad/s（5.7°/s），扫描速度低于一格时转速读数在 0 和一格之间跳，
  电流带纹波，同样靠中位数压。
- 动之前倒计时 3 s（同 pid_step.py）；扫完回到开始时的目标，等 pitch 停在目标上才打“可以动手”。保护和 pid_step.py 一样（振荡、顶限幅 → 切模式 0）。
- csv 存在工程的 logs/pitch_gravity/（一行一个采样，moving 列是算没算进统计），--plot 的 png 和 csv 同名。
"""

import argparse
import csv
import math
import os
import struct
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import gimbal_watch as gw  # noqa: E402
import pid_step as ps  # noqa: E402

SKIP_DEG = 1.5      # 每一趟开头这么多度不算（起步加速、静摩擦脱开）
MOVING_MS = 50      # 在动：最近这么多毫秒里
MOVING_RATIO = 0.5  # 朝扫描方向走了扫描速度这么多倍以上的距离
STUCK_DEG = 0.05    # 角度变化不到这么多算卡住（统计最长卡住多久）
TRUST_RATIO = 0.7   # 一趟里在动的采样少于这个比例，结果不可信


def sweep(bench, guard, offset, start, end, speed, label, rows):
    """电脑把 pitch_deg 从 start 匀速改到 end，边改边采。"""
    direction = 1.0 if end > start else -1.0
    t0 = time.perf_counter()
    while True:
        cmd = start + direction * speed * (time.perf_counter() - t0)
        done = (cmd - end) * direction >= 0
        if done:
            cmd = end
        bench.write_test_f32(offset, cmd)
        s = bench.sampler.read()
        if s["mode"] != 1:
            raise ps.Trip(("不在模式 1 了（被切走，或者电机掉线、锁住）", []))
        problem = guard.check(s, True)
        if problem:
            bench.relax()
            raise ps.Trip((f"{problem}，已切模式 0", []))
        a = s["pitch"]
        rows.append({"dir": label, "tick": s["tick"], "cmd": cmd, "angle": a["angle"], "rate": a["rate"],
                     "target": a["target"], "current": a["current"],
                     "I_int": a["speed_pid"]["Ki"] * a["speed_pid"]["integral"]})
        if done:
            return


def hold(bench, guard, seconds):
    end = time.perf_counter() + seconds
    while time.perf_counter() < end:
        s = bench.sampler.read()
        problem = guard.check(s, True)
        if problem:
            bench.relax()
            raise ps.Trip((f"{problem}，已切模式 0", []))


def mark_moving(rows, speed):
    """每个采样加 moving：最近 MOVING_MS 里朝扫描方向走了扫描速度 MOVING_RATIO 倍以上的距离为 1。"""
    for label, direction in (("up", 1.0), ("down", -1.0)):
        pts = [r for r in rows if r["dir"] == label]
        j = 0
        for r in pts:
            while r["tick"] - pts[j]["tick"] > MOVING_MS:
                j += 1
            dt = r["tick"] - pts[j]["tick"]
            r["moving"] = int(dt >= 0.6 * MOVING_MS and
                              (r["angle"] - pts[j]["angle"]) * direction >= MOVING_RATIO * speed * dt / 1000.0)


def tracking(rows, label, start, end):
    """这一趟（指令走过开头 SKIP_DEG 以后）：在动的比例、最多落后指令多少度、最长卡住多少毫秒。"""
    direction = 1.0 if end > start else -1.0
    pts = [r for r in rows if r["dir"] == label and (r["cmd"] - start) * direction >= SKIP_DEG]
    if not pts:
        return None
    moving = sum(r["moving"] for r in pts) / len(pts)
    lag = max((r["cmd"] - r["angle"]) * direction for r in pts)
    longest, anchor = 0, pts[0]
    for r in pts:
        if abs(r["angle"] - anchor["angle"]) >= STUCK_DEG:
            anchor = r
        longest = max(longest, r["tick"] - anchor["tick"])
    return moving, lag, longest


def median(values):
    v = sorted(values)
    n = len(v)
    return None if n == 0 else (v[n // 2] if n % 2 else 0.5 * (v[n // 2 - 1] + v[n // 2]))


def fit(points):
    """最小二乘：G = A·cos θ。points 是 (θ°, G)，返回 (A, 残差 RMS)。
    不拟合常数偏置：±30° 里 cos 只在 0.87~1 之间变，A 和偏置分不开（用合成数据试过）。"""
    cs = [math.cos(math.radians(t)) for t, _ in points]
    gs = [g for _, g in points]
    a = sum(c * g for c, g in zip(cs, gs)) / sum(c * c for c in cs)
    rms = (sum((a * c - g) ** 2 for c, g in zip(cs, gs)) / len(points)) ** 0.5
    return a, rms


def main():
    parser = argparse.ArgumentParser(description="测 pitch 的重力（定重力前馈用）")
    parser.add_argument("--low", type=float, default=-9.5, help="往上扫的起点（编码器角，度）")
    parser.add_argument("--high", type=float, default=4.5, help="往上扫的终点")
    parser.add_argument("--speed", type=float, default=5.0, help="扫的速度，度/秒")
    parser.add_argument("--bin", type=float, default=2.0, help="分格宽度，度")
    parser.add_argument("--speed-kp", type=float, help="这次测量临时用的 pitch 速度环 Kp，测完改回去")
    parser.add_argument("--speed-ki", type=float, help="同上，速度环 Ki")
    parser.add_argument("--angle-kp", type=float, help="同上，角度环 Kp")
    parser.add_argument("--plot", action="store_true", help="测完画电流对角度的图")
    parser.add_argument("--elf", default=gw.DEFAULT_ELF)
    parser.add_argument("--openocd", default=gw.DEFAULT_OPENOCD)
    parser.add_argument("--cfg", default=gw.DEFAULT_CFG)
    parser.add_argument("--port", type=int, default=6666)
    args = parser.parse_args()
    args.axis = "pitch"
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    sys.stderr.reconfigure(encoding="utf-8", errors="replace")

    bench = ps.Bench(args)
    try:
        run(bench, args)
    finally:
        bench.close()


def run(bench, args):
    s = bench.state()
    problems = gw.layout_problems(s)
    if problems:
        sys.exit("ELF 和板子里的程序对不上：\n  " + "\n  ".join(problems))
    test = struct.unpack(gw.TEST_FORMAT, bench.ocd.read_bytes(*bench.symbols["gimbal_test"]))
    if s["mode"] != 1 or s["lock"] != 0 or test[0] != 1:
        sys.exit(f"云台要先在模式 1（编码器）、没锁住（现在指令 {test[0]}、实际 {s['mode']}、锁 {s['lock']}）")
    if test[7] != 0.0:
        sys.exit("pitch 的方波开着（pitch_square_deg 不是 0），先关掉")
    p = s["pitch"]
    if not (p["min_deg"] + 1.0 <= args.low < args.high <= p["max_deg"] - 1.0):
        sys.exit(f"扫的范围 {args.low:g} ~ {args.high:g} 要在软限位 {p['min_deg']:g} ~ {p['max_deg']:g} 里面、各留 1° 以上")
    wanted = {"speed_kp": args.speed_kp, "speed_ki": args.speed_ki, "angle_kp": args.angle_kp, "inertia": 0.0}
    gains = {"speed_kp": p["speed_pid"]["Kp"], "speed_ki": p["speed_pid"]["Ki"], "angle_kp": p["angle_pid"]["Kp"]}
    gains.update({k: v for k, v in wanted.items() if k in gains and v is not None})
    if gains["speed_ki"] == 0.0:
        sys.exit("pitch 速度环 Ki 是 0：匀速时稳态误差会让电流不等于负载，先给一点 Ki")
    print(f"pitch 增益：速度环 Kp {gains['speed_kp']:g} Ki {gains['speed_ki']:g}，角度环 Kp {gains['angle_kp']:g}；"
          f"从 {args.low:g}° 到 {args.high:g}°，{args.speed:g}°/s，来回约 {2 * (args.high - args.low) / args.speed + 5:.0f} s")

    offset = gw.TEST_PITCH_OFFSET
    start_cmd = test[2]
    limit = p["speed_pid"]["outMax"]
    guard = ps.Guard("pitch", limit)
    rows = []
    reason = None
    ps.countdown("pitch")
    bench.apply_gains("pitch", wanted)
    for key, name in ps.GAINS["pitch"].items():
        if name in bench.changed:
            print(f"  测的时候临时改 {name}：{bench.changed[name]:g} → {wanted[key]:g}（测完改回去）")
    try:
        bench.write_test_f32(offset, args.low)
        hold(bench, guard, 1.5)
        sweep(bench, guard, offset, args.low, args.high, args.speed, "up", rows)
        hold(bench, guard, 1.0)
        sweep(bench, guard, offset, args.high, args.low, args.speed, "down", rows)
    except ps.Trip as trip:
        reason = trip.args[0][0]
    except KeyboardInterrupt:
        reason = "Ctrl+C"
        bench.reconnect()
    finally:
        if reason is None or "模式 0" not in reason:
            bench.write_test_f32(offset, start_cmd)
        bench.revert_gains()

    mark_moving(rows, args.speed)
    path = os.path.join(gw.LOG_DIR, "pitch_gravity", time.strftime("%Y%m%d_%H%M%S") + "_pitch_gravity.csv")
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()) if rows else ["dir"])
        w.writeheader()
        w.writerows(rows)
    ps.motion_done(bench, "pitch")
    if reason:
        print(f"!! 没测完：{reason}")
        print(f"csv：{path}")
        return
    result = report(rows, args.low, args.high, args.bin, args.speed)
    print(f"csv：{path}")
    if args.plot:
        plot(rows, bin_table(rows, args.low, args.high, args.bin), None if result is None else result[0], path)


def bin_table(rows, low, high, width):
    """每格：(中心角, 往上的中位数, 往下的中位数, 往上样本数, 往下样本数)；每一趟开头 SKIP_DEG 度、卡住的采样不算。"""
    table = []
    lo = low
    while lo < high - 1e-6:
        hi = min(lo + width, high)
        up = [r["current"] for r in rows if r["dir"] == "up" and r["moving"] and lo <= r["angle"] < hi
              and r["cmd"] >= low + SKIP_DEG]
        down = [r["current"] for r in rows if r["dir"] == "down" and r["moving"] and lo <= r["angle"] < hi
                and r["cmd"] <= high - SKIP_DEG]
        if len(up) >= 5 and len(down) >= 5:
            table.append(((lo + hi) / 2, median(up), median(down), len(up), len(down)))
        lo += width
    return table


def report(rows, low, high, width, speed):
    print()
    trusted = True
    for label, text, start, end in (("up", "往上", low, high), ("down", "往下", high, low)):
        t = tracking(rows, label, start, end)
        if t is None:
            continue
        moving, lag, longest = t
        print(f"{text}：在动的采样 {moving:.0%}，最多落后指令 {lag:.1f}°，最长卡住 {longest} ms")
        trusted = trusted and moving >= TRUST_RATIO
    if not trusted:
        print("!! pitch 一卡一窜（静摩擦比增益推出来的电流大），下面的结果不可信：加大增益再测"
              "（--speed-kp / --speed-ki / --angle-kp，只在这次测量里用）")
    table = bin_table(rows, low, high, width)
    print()
    print(f"{'角度':>6} {'往上 A':>8} {'往下 A':>8} {'重力 A':>8} {'摩擦 A':>8} {'样本':>9}")
    for center, mu, md, nu, nd in table:
        print(f"{center:+6.1f} {mu:+8.3f} {md:+8.3f} {(mu + md) / 2:+8.3f} {(mu - md) / 2:+8.3f} {nu:4d}/{nd:<4d}")
    points = [(c, (mu + md) / 2) for c, mu, md, _, _ in table]
    if len(points) < 3:
        print("有效的格太少，没法拟合")
        return None
    a0, rms0 = fit(points)
    friction = [(mu - md) / 2 for _, mu, md, _, _ in table]
    print()
    print(f"拟合 重力 = A·cos(pitch)：A = {a0:.3f} A，残差 RMS {rms0:.3f} A")
    print(f"摩擦（匀速 {speed:g}°/s 时）：{min(friction):.3f} ~ {max(friction):.3f} A，平均 {sum(friction) / len(friction):.3f} A")
    print(f"→ GIMBAL_PITCH_GRAVITY_FF 按拟合填 {a0:.3f}（重力是确定的，按 100% 给，剩下的偏差交给速度环积分）")
    return a0, rms0, friction


def plot(rows, table, a0, path, show=True):
    """电流对编码器角：上、下两趟在动的采样，卡住的采样（灰），每格中位数，两者平均（重力），拟合的 A·cos。
    存成和 csv 同名的 png。"""
    plt = ps.load_pyplot(show)
    if plt is None or not rows:
        return None
    fig, ax = plt.subplots(figsize=(10, 6))
    for label, text, color in (("up", "往上扫", "tab:red"), ("down", "往下扫", "tab:blue")):
        pts = [(r["angle"], r["current"]) for r in rows if r["dir"] == label and r.get("moving", 1)]
        ax.scatter([x for x, _ in pts], [y for _, y in pts], s=4, alpha=0.25, color=color, label=f"{text}（在动的采样）")
    stuck = [(r["angle"], r["current"]) for r in rows if not r.get("moving", 1)]
    if stuck:
        ax.scatter([x for x, _ in stuck], [y for _, y in stuck], s=4, alpha=0.25, color="0.6", label="卡住的采样（不算）")
    if table:
        centers = [x[0] for x in table]
        ax.plot(centers, [x[1] for x in table], "o-", color="tab:red", label="往上，每格中位数")
        ax.plot(centers, [x[2] for x in table], "o-", color="tab:blue", label="往下，每格中位数")
        ax.plot(centers, [(x[1] + x[2]) / 2 for x in table], "s-", color="k", label="重力 =（往上 + 往下）/ 2")
    if a0 is not None:
        lo, hi = min(r["angle"] for r in rows), max(r["angle"] for r in rows)
        xs = [lo + (hi - lo) * k / 100 for k in range(101)]
        ax.plot(xs, [a0 * math.cos(math.radians(x)) for x in xs], "--", color="0.4", label=f"拟合 {a0:.3f}·cos(pitch)")
    ax.set_xlabel("编码器 pitch（°，抬头为正）")
    ax.set_ylabel("发给电机的电流（A，抬头为正）")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8)
    ax.set_title(os.path.basename(path), fontsize=10)
    fig.tight_layout()
    png = os.path.splitext(path)[0] + ".png"
    fig.savefig(png, dpi=110)
    print(f"图：{png}")
    if show:
        plt.show()
    plt.close(fig)
    return png


if __name__ == "__main__":
    main()
