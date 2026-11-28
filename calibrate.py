#!/usr/bin/env python3
"""
振镜网格标定脚本 —— PC 端离线运行一次，产出 calib.json。

设计原则：
  - 零第三方依赖：最小二乘用纯 Python 高斯消元实现
  - --demo 模式用模拟数据走完整流程，无硬件也能验证算法
  - --real 模式接真实相机/DAC（需按你的硬件填 adapter 部分）

用法：
  python calibrate.py --demo
  python calibrate.py --real --port COM3
"""

import argparse
import json
import math
import random

# ----------------------------------------------------------------------------
# 1. 多项式特征：(u,v) -> 10 维基函数
#    二元三次：1, u, v, u², uv, v², u³, u²v, uv², v³
# ----------------------------------------------------------------------------

def features(u, v):
    return [1.0, u, v, u * u, u * v, v * v,
            u * u * u, u * u * v, u * v * v, v * v * v]


# ----------------------------------------------------------------------------
# 2. 最小二乘：解 min ||A x - y||²，用正规方程 AᵀA x = Aᵀy + 高斯消元
#    纯 Python 实现，无需 numpy。81 个点、10 个未知数，毫秒级。
# ----------------------------------------------------------------------------

def solve_linear(A, b):
    """高斯-约当消元求 A x = b，A 为 n×n，b 为 n 向量。"""
    n = len(b)
    M = [row[:] + [b[i]] for i, row in enumerate(A)]
    for col in range(n):
        pivot = max(range(col, n), key=lambda r: abs(M[r][col]))
        if abs(M[pivot][col]) < 1e-12:
            raise ValueError("矩阵奇异：采样点可能共线或过少")
        M[col], M[pivot] = M[pivot], M[col]
        pv = M[col][col]
        M[col] = [x / pv for x in M[col]]
        for r in range(n):
            if r == col:
                continue
            f = M[r][col]
            if f != 0.0:
                M[r] = [M[r][k] - f * M[col][k] for k in range(n + 1)]
    return [M[i][n] for i in range(n)]


def least_squares(xs, ys):
    """xs: 每行一个特征向量；ys: 对应标量。返回系数向量。"""
    m = len(xs[0])
    ATA = [[0.0] * m for _ in range(m)]
    ATy = [0.0] * m
    for x, y in zip(xs, ys):
        for i in range(m):
            ATy[i] += x[i] * y
            for j in range(m):
                ATA[i][j] += x[i] * x[j]
    return solve_linear(ATA, ATy)


def eval_poly(coef, u, v):
    f = features(u, v)
    return sum(c * fi for c, fi in zip(coef, f))


# ----------------------------------------------------------------------------
# 3. 光斑质心：灰度重心法
#    真实硬件版从 OpenCV 拿灰度图；demo 版直接给一个带噪声的光斑。
# ----------------------------------------------------------------------------

def spot_centroid_demo(u_true, v_true, width=1440, height=1080, noise=0.6):
    """模拟一个高斯光斑 + 读出噪声，返回质心。"""
    total = 0.0
    su = sv = 0.0
    for du in range(-6, 7):
        for dv in range(-6, 7):
            intensity = 200.0 * math.exp(-(du * du + dv * dv) / 8.0)
            intensity += random.gauss(0, noise)
            intensity = max(0.0, intensity)
            total += intensity
            su += (u_true + du) * intensity
            sv += (v_true + dv) * intensity
    return su / total, sv / total


# ----------------------------------------------------------------------------
# 4. 模拟真实系统：理想机械角 -> 相机像素（含枕形畸变、旋转、平移）
#    注意：这里故意让"实测像素"偏离理想网格，标定表就是要吸收这个偏差。
# ----------------------------------------------------------------------------

def simulate_spot(tx, ty, cx=720.0, cy=540.0, scale=42.0,
                  k=0.10, rot_deg=2.0, shift=(8.0, -6.0)):
    """给定机械角，返回相机里看到的像素位置。
    scale: 每度机械角对应的像素数（示例值）
    k: 枕形畸变系数；rot_deg: 装调旋转；shift: 平移偏差
    """
    x = tx * scale
    y = ty * scale
    r2 = (x * x + y * y) / (scale * scale * 100.0)
    x *= (1.0 + k * r2)
    y *= (1.0 + k * r2)
    a = math.radians(rot_deg)
    xr = x * math.cos(a) - y * math.sin(a) + shift[0]
    yr = x * math.sin(a) + y * math.cos(a) + shift[1]
    return cx + xr, cy + yr


# ----------------------------------------------------------------------------
# 5. 标定主流程
# ----------------------------------------------------------------------------

def run_calibration(measure, grid_n=9, angle_range=8.0, verbose=True):
    """measure(tx, ty) -> (u, v)，采样网格并拟合 (u,v)->(θx,θy)。"""
    samples = []
    for j in range(grid_n):
        ty = -angle_range + 2 * angle_range * j / (grid_n - 1)
        for i in range(grid_n):
            tx = -angle_range + 2 * angle_range * i / (grid_n - 1)
            u, v = measure(tx, ty)
            samples.append((u, v, tx, ty))

    if verbose:
        print(f"采集 {len(samples)} 个点，示例：")
        for s in samples[:3]:
            print(f"  (θx={s[2]:6.2f}, θy={s[3]:6.2f}) -> (u={s[0]:7.2f}, v={s[1]:7.2f})")

    X = [features(u, v) for u, v, _, _ in samples]
    coef_a = least_squares(X, [s[2] for s in samples])  # θx = f(u,v)
    coef_b = least_squares(X, [s[3] for s in samples])  # θy = g(u,v)
    return coef_a, coef_b, samples


def validate(coef_a, coef_b, measure, test_n=5, angle_range=6.0):
    """用未参与拟合的错开网格验证残差。"""
    errs = []
    for j in range(test_n):
        ty = -angle_range + 2 * angle_range * j / (test_n - 1) + 0.37
        for i in range(test_n):
            tx = -angle_range + 2 * angle_range * i / (test_n - 1) + 0.41
            u, v = measure(tx, ty)
            px = eval_poly(coef_a, u, v)
            py = eval_poly(coef_b, u, v)
            errs.append(math.hypot(px - tx, py - ty))
    errs.sort()
    return {
        "samples": len(errs),
        "max_deg": errs[-1],
        "mean_deg": sum(errs) / len(errs),
        "p95_deg": errs[int(len(errs) * 0.95)],
    }


def main():
    parser = argparse.ArgumentParser(description="振镜网格标定（PC 端）")
    parser.add_argument("--demo", action="store_true", help="用模拟数据跑通全流程")
    parser.add_argument("--real", action="store_true", help="接真实硬件（需自行填 adapter）")
    parser.add_argument("--port", default="COM3", help="串口号（--real 用）")
    parser.add_argument("--grid", type=int, default=9, help="网格边长，默认 9×9")
    parser.add_argument("--out", default="calib.json", help="输出标定表路径")
    args = parser.parse_args()

    if args.real:
        raise SystemExit(
            "--real 模式需要按你的硬件实现 measure()：\n"
            "  1) 打开串口/DAC，set_angle(tx,ty) 输出 ±5V（2°/V）\n"
            "  2) OpenCV 采帧，灰度重心法求 (u,v)\n"
            "  3) 等 5ms 让振镜稳定后再采图\n"
            "  然后把 measure 函数传给 run_calibration 即可。"
        )

    print("=== DEMO 模式：模拟带枕形畸变的系统 ===\n")
    random.seed(42)

    def measure(tx, ty):
        u, v = simulate_spot(tx, ty)
        return spot_centroid_demo(u, v)

    coef_a, coef_b, _ = run_calibration(measure, grid_n=args.grid)
    print("\n拟合系数：")
    print("  a =", [round(c, 5) for c in coef_a])
    print("  b =", [round(c, 5) for c in coef_b])

    stats = validate(coef_a, coef_b, measure)
    print(f"\n验证（未参与拟合的 {stats['samples']} 个点）：")
    print(f"  平均误差 {stats['mean_deg']:.4f}°")
    print(f"  95% 分位 {stats['p95_deg']:.4f}°")
    print(f"  最大误差 {stats['max_deg']:.4f}°")

    table = {
        "resolution": [1440, 1080],
        "a": coef_a,
        "b": coef_b,
        "note": "u,v in pixels; output in mechanical degrees; 2 deg/V",
        "validation": stats,
    }
    with open(args.out, "w", encoding="utf-8") as f:
        json.dump(table, f, ensure_ascii=False, indent=2)
    print(f"\n已写入 {args.out}")


if __name__ == "__main__":
    main()
