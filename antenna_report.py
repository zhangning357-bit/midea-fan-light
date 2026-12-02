# -*- coding: utf-8 -*-
"""天线对比分析：解析 antenna-test 固件输出的日志，出对比表

典型用法：
  python -m esphome logs antenna-test.yaml --device antenna-test.local > ant-A.log
  # 换天线/换位置后
  python -m esphome logs antenna-test.yaml --device antenna-test.local > ant-B.log
  python antenna_report.py ant-A.log ant-B.log --labels 原装,外置3dBi

只统计 ANT,<ms>,<灯位>,<rssi> 原始样本行；ANT10 汇总行仅用于取 WiFi。
多份日志同灯位对比时会给出均值差（dB），>3dB 才算真实差异，1~2dB 在噪声范围内。
"""
import argparse
import csv
import io
import re
import statistics
import sys

KEYS = ["DINING", "LIVING", "CIWO", "ZHUWO", "JINMEN"]
CN = {
    "DINING": "餐厅",
    "LIVING": "客厅",
    "CIWO": "次卧",
    "ZHUWO": "主卧",
    "JINMEN": "进门次卧",
}

SAMPLE_RE = re.compile(r"ANT,(\d+),([A-Z]+),(-?\d+)")
WIFI_RE = re.compile(r"ANT10,(\d+),(-?[\d.]+),")

# 控灯固件的日志格式（板1/板2 没有专用测量固件时也能用）：
#   [I][ble_scan:097]: ADV from 00:00:70:22:05:51 rssi=-83
MAC_RE = re.compile(r"ADV from ([0-9A-Fa-f]{2}(?::[0-9A-Fa-f]{2}){5}) rssi=(-?\d+)")
MAC_TO_KEY = {
    "00:00:70:2A:95:31": "DINING",
    "00:00:70:31:40:84": "LIVING",
    "00:00:70:22:05:51": "CIWO",
    "00:00:70:29:F4:A2": "ZHUWO",
    "00:00:70:2C:A3:6C": "JINMEN",
}

# 判定档位（BLE 链路可用性经验值）
def grade(mean):
    if mean is None:
        return "无样本"
    if mean >= -60:
        return "优秀"
    if mean >= -70:
        return "良好"
    if mean >= -80:
        return "可用"
    if mean >= -85:
        return "勉强"
    return "不稳"


def parse(path):
    samples = {k: [] for k in KEYS}
    wifi = []
    with io.open(path, encoding="utf-8", errors="ignore") as f:
        for line in f:
            m = WIFI_RE.search(line)
            if m:
                try:
                    wifi.append(float(m.group(2)))
                except ValueError:
                    pass
                continue
            m = SAMPLE_RE.search(line)
            if m:
                key, rssi = m.group(2), int(m.group(3))
                if key in samples:
                    samples[key].append(rssi)
                continue
            m = MAC_RE.search(line)
            if m:
                key = MAC_TO_KEY.get(m.group(1).upper())
                if key:
                    samples[key].append(int(m.group(2)))
    return samples, wifi


def stats(vals):
    if not vals:
        return None
    vals_sorted = sorted(vals)
    n = len(vals_sorted)
    p10 = vals_sorted[max(0, int(n * 0.10) - 1)]
    p90 = vals_sorted[min(n - 1, int(n * 0.90))]
    return {
        "n": n,
        "mean": statistics.mean(vals_sorted),
        "median": statistics.median(vals_sorted),
        "min": vals_sorted[0],
        "max": vals_sorted[-1],
        "p10": p10,
        "p90": p90,
        "bad80": 100.0 * sum(1 for v in vals_sorted if v < -80) / n,
        "bad85": 100.0 * sum(1 for v in vals_sorted if v < -85) / n,
    }


def main():
    ap = argparse.ArgumentParser(description="天线测试日志对比")
    ap.add_argument("logs", nargs="+", help="一个或多个日志文件（每个=一种天线/位置）")
    ap.add_argument("--labels", default="", help="逗号分隔的标签，如 原装,外置3dBi")
    ap.add_argument("--min-samples", type=int, default=10, help="低于该样本数视为数据不足")
    ap.add_argument("--csv", default="", help="把明细导出为 CSV 文件")
    args = ap.parse_args()

    labels = [s.strip() for s in args.labels.split(",") if s.strip()]
    while len(labels) < len(args.logs):
        labels.append("方案%d" % (len(labels) + 1))

    datasets = []
    for path, label in zip(args.logs, labels):
        samples, wifi = parse(path)
        datasets.append({
            "label": label,
            "path": path,
            "samples": samples,
            "stats": {k: stats(v) for k, v in samples.items()},
            "wifi": stats(wifi) if wifi else None,
        })

    # ---- 单份概览 ----
    for ds in datasets:
        total = sum(s["n"] for s in ds["stats"].values() if s)
        print()
        print("=" * 62)
        print(f"【{ds['label']}】 {ds['path']}   有效样本 {total} 条")
        print("=" * 62)
        if ds["wifi"]:
            w = ds["wifi"]
            print(f"WiFi  {w['mean']:.0f} dBm (中位 {w['median']:.0f}, 范围 {w['min']:.0f}~{w['max']:.0f})")
        print(f"{'灯位':8s}{'样本':>6s}{'均值':>7s}{'中位':>7s}{'最弱':>6s}{'P10':>6s}{'<-80占比':>9s}{'判定':>7s}")
        for k in KEYS:
            s = ds["stats"][k]
            if not s:
                print(f"{CN[k]:8s}{'-':>6s}{'无数据':>7s}")
                continue
            flag = ""
            if s["n"] < args.min_samples:
                flag = " (样本少)"
            print(f"{CN[k]:8s}{s['n']:>6d}{s['mean']:>7.1f}{s['median']:>7.0f}"
                  f"{s['min']:>6d}{s['p10']:>6d}{s['bad80']:>8.0f}%{grade(s['mean']):>7s}{flag}")

    # ---- 多方案对比 ----
    if len(datasets) > 1:
        print()
        print("=" * 62)
        print("多方案对比（同灯位、同位置跑同样时长才有意义）")
        print("=" * 62)
        head = f"{'灯位':8s}" + "".join(f"{d['label']:>14s}" for d in datasets)
        if len(datasets) == 2:
            head += f"{'差值':>9s}{'结论':>10s}"
        print(head)
        print("-" * len(head))
        for k in KEYS:
            row = f"{CN[k]:8s}"
            means = []
            for d in datasets:
                s = d["stats"][k]
                if s:
                    row += f"{s['mean']:>8.1f} dB   "
                    means.append(s["mean"])
                else:
                    row += f"{'无数据':>14s}"
                    means.append(None)
            if len(datasets) == 2 and all(m is not None for m in means):
                diff = means[1] - means[0]
                if abs(diff) < 1.0:
                    verdict = "无差异"
                elif abs(diff) < 3.0:
                    verdict = "疑似噪声"
                else:
                    verdict = "B更好" if diff > 0 else "A更好"
                row += f"{diff:>+8.1f} dB{verdict:>10s}"
            print(row)
        print()
        print("提示：|差值| <3dB 基本落在测量噪声内，不要据此下结论；")
        print("      < -80dBm 的样本占比比均值更能反映'会不会掉线'。")

    # ---- CSV 导出 ----
    if args.csv:
        with io.open(args.csv, "w", encoding="utf-8-sig", newline="") as f:
            w = csv.writer(f)
            w.writerow(["方案", "文件", "灯位", "样本数", "均值dBm", "中位dBm",
                        "最弱dBm", "最强dBm", "P10", "P90", "<-80占比%", "<-85占比%", "判定"])
            for ds in datasets:
                for k in KEYS:
                    s = ds["stats"][k]
                    if not s:
                        continue
                    w.writerow([ds["label"], ds["path"], CN[k], s["n"],
                                f"{s['mean']:.1f}", f"{s['median']:.0f}", s["min"], s["max"],
                                s["p10"], s["p90"], f"{s['bad80']:.1f}", f"{s['bad85']:.1f}",
                                grade(s["mean"])])
        print(f"\n明细已导出: {args.csv}")


if __name__ == "__main__":
    main()
