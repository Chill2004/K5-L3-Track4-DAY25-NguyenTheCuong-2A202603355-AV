"""Plot CTE versus actuator delay from the AV lab's delay sweep CSV."""

import csv
from collections import defaultdict
from pathlib import Path

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt


LABELS = {
    ("pure_pursuit", False): "Pure pursuit",
    ("stanley", False): "Stanley",
    ("mpc", False): "MPC",
    ("mpc", True): "MPC có bù trễ",
}


def main():
    figures = Path(__file__).resolve().parent
    source = figures.parent / "results" / "delay_sweep.csv"
    series_by_speed = defaultdict(lambda: defaultdict(list))
    with source.open(encoding="utf-8", newline="") as csv_file:
        for row in csv.DictReader(csv_file):
            delay = float(row["delay"])
            compensated = float(row.get("comp_delay") or 0) > 0
            completed = row["completed"].strip().lower() in {"1", "true"}
            series_by_speed[float(row["v_set"])][row["kind"], compensated].append(
                (delay, float(row["cte_rms"]), completed)
            )

    if not series_by_speed:
        raise SystemExit(f"CSV không có dữ liệu: {source}")

    count = len(series_by_speed)
    figure, panels = plt.subplots(1, count, figsize=(4.3 * count, 4.2), squeeze=False,
                                  layout="constrained")
    for axis, (speed, series) in zip(panels[0], sorted(series_by_speed.items())):
        axis.set_title(f"Tốc độ đặt {speed:g} m/s")
        axis.set_xlabel("Trễ actuator (s)")
        axis.set_ylabel("CTE RMS (m)")
        axis.grid(alpha=0.25)
        ticks = sorted({point[0] for points in series.values() for point in points})
        axis.set_xticks(ticks)
        for key, label in LABELS.items():
            points = sorted(series.get(key, []))
            if not points:
                continue
            delays, errors, _ = zip(*points)
            line, = axis.plot(delays, errors, marker="o", label=label)
            failed = [(delay, error) for delay, error, completed in points if not completed]
            if failed:
                failed_delays, failed_errors = zip(*failed)
                axis.scatter(failed_delays, failed_errors, marker="x", s=100,
                             color=line.get_color(), zorder=4)
        axis.legend(fontsize=8)
    figure.suptitle("Sai số bám làn theo trễ actuator · × lượt chưa hoàn thành")
    output = figures / "delay_cte.png"
    figure.savefig(output, dpi=120)
    plt.close(figure)
    print(output)


if __name__ == "__main__":
    main()
