from pathlib import Path
import csv, json, sys
from math import dist
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
import numpy as np


def line_map(ax, c, events, track, boxes, case):
    for x, y, w, h in boxes:
        ax.add_patch(Rectangle((x - w / 2, y - h / 2), w, h, fc="#424e61"))
    if case != "T2":
        x, y, w, h = c["box"]
        ax.add_patch(Rectangle((x - w / 2, y - h / 2), w, h, fc="#dc572f", zorder=5))
    for event in events:
        if event["event"]=="RANDOM_BOX":
            x,y,w,h=event["box"]
            ax.add_patch(Rectangle((x-w/2,y-h/2),w,h,fc="#1564cc",zorder=5))
    first = True
    for e in events:
        if e["event"] == "FOLLOW":
            x, y = zip(*e["points"])
            ax.plot(
                x,
                y,
                "--",
                color="#9263ab" if first else "#4d8ac3",
                lw=1.4,
                label="Перший план" if first else None,
            )
            first = False
        if e["event"] == "HOLD":
            ax.scatter(*e["position"], marker="x", s=58, c="#c44923", zorder=6)
    ax.plot(track[:, 1], track[:, 2], color="#007568", lw=2.3, label="Траєкторія")
    pts = [c["spawn"]] + events[[e["event"] for e in events].index("GOALS")]["goals"]
    for i, (x, y) in enumerate(pts):
        ax.scatter(x, y, s=36, fc="white", ec="#132c49", zorder=7)
        ax.annotate(
            f"P{i}" if i else "Старт",
            (x, y),
            xytext=(4, 8),
            textcoords="offset points",
            weight="bold",
        )
    ax.set(
        xlim=(-1.45, 9.3),
        ylim=(-1.45, 4.25),
        xlabel="x, м",
        ylabel="y, м",
        aspect="equal",
    )
    ax.legend(loc="upper right", ncol=2, frameon=False)
    ax.grid(alpha=0.18)


def build(root):
    root = Path(root)
    dirs = {}
    source = None
    for file in sorted(root.glob("**/summary.json")):
        m = json.loads(file.read_text())
        if m["case"] == "T1":
            continue
        if source and m["source"] != source:
            raise ValueError("Mixed test sources")
        source = m["source"]
        dirs[m["case"]] = (file.parent, m)
    if not dirs:
        return
    label = (
        "Площинна модель" if source == "PLANAR_TEST" else "Gazebo Sim / ArduPilot SITL"
    )
    boxes = json.loads(Path("config/geometry.json").read_text())
    rows = []
    for case, (folder, m) in dirs.items():
        rows.append(m)
        if not m["success"]:
            continue
        c = json.loads((folder / "config.json").read_text())
        events = [
            json.loads(x) for x in (folder / "events.jsonl").read_text().splitlines()
        ]
        track = np.loadtxt(
            folder / "track.csv", delimiter=",", skiprows=1, usecols=range(9)
        )
        fig, ax = plt.subplots(figsize=(10.5, 5.6), layout="constrained")
        line_map(ax, c, events, track, boxes, case)
        ax.set_title(f"{case}   •   {label}", loc="left", weight="bold")
        fig.savefig(root / (case + ".png"), dpi=175)
        plt.close(fig)
        if case in ("T4","DEMO"):
            fig, axs = plt.subplots(
                2, 1, figsize=(10, 4.8), sharex=True, layout="constrained"
            )
            t = track[:, 0] - track[0, 0]
            axs[0].plot(
                t, np.hypot(track[:, 6], track[:, 7]), label="Команда", c="#146a9a"
            )
            axs[0].plot(
                t, np.hypot(track[:, 4], track[:, 5]), label="Швидкість", c="#048168"
            )
            axs[0].set_ylabel("м/с")
            axs[0].legend(frameon=False, ncol=2)
            axs[1].plot(t, track[:, 8], c="#146a9a")
            axs[1].set(xlabel="Час, с", ylabel="Дальність, м")
            for ax in axs:
                ax.grid(alpha=0.2)
                for e in events:
                    if e["event"] == "HOLD":
                        ax.axvline(e["t"] - track[0, 0], ls=":", c="#d04b24")
            fig.suptitle(case + ". Зупинки позначено пунктиром   •   " + label)
            fig.savefig(root / ("stops.png" if case=="T4" else "demo_stops.png"), dpi=160)
            plt.close(fig)
    with (root / "summary.csv").open("w", encoding="utf-8-sig") as f:
        writer = csv.DictWriter(
            f, fieldnames=list(dict.fromkeys(k for m in rows for k in m))
        )
        writer.writeheader()
        writer.writerows(rows)
    group = [dirs.get("T5_" + mode) for mode in ("off", "once", "stable")]
    if not all(x and x[1]["success"] for x in group):
        return

    def comparable(d):
        cfg = json.loads((d / "config.json").read_text())
        cfg.pop("smoothing")
        return cfg

    if not all(comparable(d) == comparable(group[0][0]) for d, _ in group):
        raise ValueError("Other parameters differ across T5")
    fig, axes = plt.subplots(1, 3, figsize=(11, 4), layout="constrained")
    for ax, (k, title) in zip(
        axes,
        [
            ("turns", "Повороти"),
            ("seconds", "Час, с"),
            ("actual_m", "Довжина траєкторії, м"),
        ],
    ):
        values = [m[k] for _, m in group]
        bars = ax.bar(
            ["Без", "1 прохід", "До кінця"],
            values,
            color=["#aabac8", "#4d84ae", "#087c70"],
            width=0.62,
        )
        ax.bar_label(
            bars,
            labels=[
                f"{v:.2f}".rstrip("0").rstrip(".").replace(".", ",") for v in values
            ],
            padding=4,
        )
        ax.set_ylim(0, max(values) * 1.22 + 0.1)
        ax.set_title(title, pad=8)
        ax.spines[["top", "right", "left"]].set_visible(False)
        ax.set_yticks([])
    fig.suptitle("T5. Вплив згладжування   •   " + label, weight="bold", fontsize=14)
    fig.savefig(root / "compare.png", dpi=175)
    plt.close(fig)


if __name__ == "__main__":
    build(sys.argv[1])
