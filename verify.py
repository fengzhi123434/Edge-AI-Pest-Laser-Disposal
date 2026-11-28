#!/usr/bin/env python3
"""
验证标定表：给一个像素 (u,v)，反查应输出的振镜机械角与 DAC 电压。
这是 RK3588 运行端多项式求值的 PC 版原型，逻辑与 C++ 版完全一致。

用法：
  python verify.py --calib calib.json --point 920,540
"""

import argparse
import json

from calibrate import eval_poly


def load_calib(path):
    with open(path, encoding="utf-8") as f:
        return json.load(f)


def solve_point(table, u, v):
    tx = eval_poly(table["a"], u, v)
    ty = eval_poly(table["b"], u, v)
    vx = tx / 2.0  # 2°/V
    vy = ty / 2.0
    return tx, ty, vx, vy


def main():
    parser = argparse.ArgumentParser(description="标定表反查验证")
    parser.add_argument("--calib", default="calib.json")
    parser.add_argument("--point", default="920,540", help="像素坐标 u,v")
    args = parser.parse_args()

    table = load_calib(args.calib)
    u, v = (float(x) for x in args.point.split(","))

    print(f"标定表分辨率: {table.get('resolution')}")
    res = table.get("resolution")
    if res and (u > res[0] or v > res[1]):
        print("⚠ 警告：输入像素超出标定分辨率，结果不可信，需重标")

    tx, ty, vx, vy = solve_point(table, u, v)
    print(f"\n像素 ({u:.0f}, {v:.0f}) →")
    print(f"  机械角  θx = {tx:+.4f}°,  θy = {ty:+.4f}°")
    print(f"  光学角  {2*tx:+.4f}°, {2*ty:+.4f}°")
    print(f"  DAC 电压 Vx = {vx:+.4f} V,  Vy = {vy:+.4f} V")

    if "validation" in table:
        val = table["validation"]
        print(f"\n标定表验证残差：均值 {val['mean_deg']:.4f}°，"
              f"最大 {val['max_deg']:.4f}°")


if __name__ == "__main__":
    main()
