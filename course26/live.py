from pathlib import Path
import json, sys
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.animation import FuncAnimation


def main(folder):
    folder = Path(folder)
    fig, ax = plt.subplots(figsize=(8, 5))

    def refresh(_):
        try:
            raw = (folder / "track.csv").read_text().splitlines()[1:-1]
            if not raw:
                return
            events = [
                json.loads(line)
                for line in (folder / "events.jsonl").read_text().splitlines()
            ]
            config = json.loads((folder / "config.json").read_text())
            x, y = zip(
                *[(float(t[1]), float(t[2])) for t in (l.split(",") for l in raw)]
            )
            ax.clear()
            files = list(folder.glob("*.npz"))
            if files:
                with np.load(max(files, key=lambda f: f.stat().st_mtime)) as data:
                    m = data["grid"]
                    a, b = config["origin"]
                    r = config["resolution"]
                    ax.imshow(
                        m,
                        origin="lower",
                        extent=[a, a + r * m.shape[1], b, b + r * m.shape[0]],
                        vmin=-20,
                        vmax=100,
                        cmap="Greys",
                        interpolation="nearest",
                    )
            for event in events:
                if event["event"] == "INSERTED":
                    x0,y0,w,h = event["box"]
                    col = "#d95223" if event["box"] == config["box"] else "#125bca"
                    ax.add_patch(plt.Rectangle((x0-w/2,y0-h/2),w,h,color=col,alpha=.77))
                if event["event"] == "GOALS":
                    for i, p in enumerate(event["goals"]):
                        ax.scatter(*p, color="navy")
                        ax.annotate(f" P{i+1}", p)
            actions = [
                e
                for e in events
                if e["event"] in ("HOLD", "FOLLOW", "DONE", "ABORT", "LAND")
            ]
            if actions and actions[-1]["event"] == "FOLLOW":
                ax.plot(*zip(*actions[-1]["points"]), "--", c="#e2542a", lw=2)
            ax.plot(x, y, c="#00796d", lw=2)
            ax.scatter(x[-1], y[-1], s=70, color="#00796d")
            ax.set(
                xlim=(-1.5, 9.6),
                ylim=(-1.6, 4.4),
                aspect="equal",
                xlabel="x, м",
                ylabel="y, м",
            )
            row = raw[-1].split(",")
            state = "LANDED" if any(e["event"]=="LANDED" for e in events) else row[-1]
            ax.set_title(
                f"R12    {state}    z = {float(row[3]):.2f} м    LiDAR = {float(row[8]):.2f} м"
            )
        except (ValueError, OSError, EOFError, IndexError):
            return

    anim = FuncAnimation(fig, refresh, interval=280, cache_frame_data=False)
    plt.show()


if __name__ == "__main__":
    main(sys.argv[1])
