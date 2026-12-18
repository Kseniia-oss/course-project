from pathlib import Path
import json
from math import dist


class Record:
    def __init__(self, folder, c, source, case):
        self.path = Path(folder)
        self.path.mkdir(parents=True, exist_ok=False)
        self.file = (self.path / "events.jsonl").open("w", encoding="utf8")
        self.csv = (self.path / "track.csv").open("w")
        self.csv.write("s,x,y,z,vx,vy,cmd_x,cmd_y,range_m,state\n")
        self.base = dict(
            source=source, case=case, smoothing=c["smoothing"], actual_m=0.0, min_m=None
        )
        (self.path / "config.json").write_text(json.dumps(c, indent=2))
        self.t = 0.0
        self.last = None
        self.start = None

    def event(self, event, **data):
        row = dict(t=round(self.t, 3), event=event, **data)
        self.file.write(json.dumps(row) + "\n")
        self.file.flush()
        print(
            f"{self.t:7.2f} {event}",
            {k: v for k, v in data.items() if k != "points"},
            flush=True,
        )

    def sample(self, p, z, v, cmd, r, state):
        if self.start is None:
            return
        if self.last is not None:
            self.base["actual_m"] += dist(self.last, p)
        self.last = p
        if r is not None:
            self.base["min_m"] = min(self.base["min_m"] or r, r)
        self.csv.write(",".join(map(str, [self.t, *p, z, *v, *cmd, r, state])) + "\n")
        self.csv.flush()

    def finish(self, m, landed, reason):
        data = dict(self.base, **(m.metrics if m else {}))
        data.update(
            seconds=self.t - self.start if self.start is not None else None,
            success=bool(landed and m and m.state == "DONE" and not reason),
            reason=reason,
        )
        self.event("RESULT", **data)
        (self.path / "summary.json").write_text(json.dumps(data, indent=2))
        self.file.close()
        self.csv.close()
        return data
