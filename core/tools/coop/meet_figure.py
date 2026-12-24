#!/usr/bin/env python3
"""Figure of a meet_replay output (planned meetings, offline check).

  meet_figure.py <replay.jsonl> <out.png> [title]

Left: the team map at the merge (free white, structure dark, unknown grey), each robot's track, the regions it
explored, and every meeting place P (numbered by meeting). Right: per robot, what it did over time (region, mapping,
to P, at P, idle), its slack to t_meet (t_meet - now - the bundle's return time), the go-to-P switch (triangle), and
each t_meet (dashed line); grey bands where a pair's link was down (-70 dBm).
"""
import json
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib import font_manager  # noqa: E402

for f in ("Noto Sans CJK KR", "Noto Sans KR", "NanumGothic", "Noto Sans CJK", "UnGraphic", "Noto Serif CJK KR"):
    hit = [x.name for x in font_manager.fontManager.ttflist if f in x.name]
    if hit:
        plt.rcParams["font.family"] = hit[0]
        break
plt.rcParams["axes.unicode_minus"] = False

COL = {"robot1": "#2f6fd6", "robot2": "#e8622c", "robot3": "#1aa673", "robot4": "#c79a00"}
PLATFORM_NAME = {"scout": "Scout", "anymal_c": "ANYmal", "drone": "드론"}
MODE = {"region": ("#9ec5ff", "구역으로"), "mapping": ("#3b7be0", "구역 탐사"), "to_P": ("#f2a33a", "P로"), "to_P_back": ("#b5651d", "P로 (되돌아가기)"),
        "at_P": ("#c0392b", "P에서 대기"), "idle": ("#dddddd", "할 일 없음")}


def main(path, out, title=""):
    rows = [json.loads(l) for l in open(path)]
    mp = next(r for r in rows if r["type"] == "map")
    setup = next(r for r in rows if r["type"] == "setup")
    states = [r for r in rows if r["type"] == "state"]
    events = [r for r in rows if r["type"] == "event"]
    links = [r for r in rows if r["type"] == "link"]
    robots = [r["name"] for r in setup["robots"]]
    kinds = [r["platform"] for r in setup["robots"]]
    # by platform; two robots of one platform also by their names
    NAME = {r: PLATFORM_NAME.get(k, k) + ("" if kinds.count(k) == 1 else " (%s)" % r) for r, k in zip(robots, kinds)}

    fig = plt.figure(figsize=(17, 7.5))
    ax = fig.add_axes([0.03, 0.08, 0.42, 0.82])
    c = mp["cell"]
    ax.set_facecolor("#e6e4df")
    for key, col in (("free", "white"), ("surface", "#444444")):
        pts = mp[key]
        if pts:
            ax.scatter([p[0] * c + c / 2 for p in pts], [p[1] * c + c / 2 for p in pts], s=1.2, marker="s", c=col,
                       linewidths=0)
    for r in robots:
        tr = [s["pos"] for s in states if s["robot"] == r]
        ax.plot([p[0] for p in tr], [p[1] for p in tr], color=COL.get(r, "k"), lw=2, label=NAME.get(r, r) + " 궤적")
        if tr:
            ax.plot(*tr[0], "o", color=COL.get(r, "k"), ms=7)
        for e in events:
            if e["robot"] == r and e["what"] == "region_done":
                ax.plot(*e["data"]["centre"], "s", mfc="none", mec=COL.get(r, "k"), ms=9, mew=1.5)
    seen = {}
    for s in states:
        if s["P"] is not None and s["epoch"] not in seen:
            seen[s["epoch"]] = s["P"]
    for k, p in seen.items():
        ax.plot(*p, "*", color="#c0392b", ms=18, mec="k")
        ax.annotate(f"P{k}", p, xytext=(6, 6), textcoords="offset points", fontsize=12, weight="bold")
    ax.set_aspect("equal")
    ax.set_xticks([])
    ax.set_yticks([])
    ax.legend(loc="lower left", fontsize=9)
    ax.set_title("지도와 궤적 (□ 탐사한 구역, ★ 만날 곳 P)", fontsize=12, loc="left")

    tl = fig.add_axes([0.5, 0.08, 0.48, 0.82])
    ymap = {r: i for i, r in enumerate(robots[::-1])}
    T = setup["duration_s"]
    for r in robots:
        y = ymap[r]
        ss = [s for s in states if s["robot"] == r]
        for a, b in zip(ss, ss[1:]):
            tl.add_patch(plt.Rectangle((a["t"], y - 0.3), b["t"] - a["t"], 0.35, color=MODE[a["mode"]][0], lw=0))
        # slack (min) as a line in the upper part of the robot's row, clipped to +-max_gap
        sl = [(s["t"], s["slack"]) for s in ss if s["slack"] is not None]
        if sl:
            g = setup["max_gap_s"]
            tl.plot([t for t, _ in sl], [y + 0.1 + 0.3 * max(-1, min(1, v / g)) for _, v in sl], color="k", lw=0.8)
            tl.axhline(y + 0.1, color="k", lw=0.3, ls=":")
        for e in events:
            if e["robot"] != r:
                continue
            if e["what"] == "steer" and e["data"]["what"].startswith("go_to_P"):
                tl.plot(e["t"], y + 0.15, "v", color="#c0392b", ms=10)
                tl.annotate(e["data"]["what"].split(":")[1], (e["t"], y + 0.2), fontsize=8)
            if e["what"] == "meet_part":
                tl.plot(e["t"], y - 0.35, "^", color="k", ms=8)
            if e["what"] == "meet_arrive":
                tl.plot(e["t"], y - 0.35, "o", color="#c0392b", ms=6)
    tms = sorted({s["t_meet"] for s in states if s["t_meet"] is not None})
    for t in tms:
        tl.axvline(t, color="#c0392b", ls="--", lw=1)
        tl.annotate("t_meet", (t, len(robots) - 0.45), fontsize=9, color="#c0392b", ha="center")
    down = {}
    for l in links:
        k = (l["a"], l["b"])
        if not l["up"]:
            down[k] = l["t"]
        elif k in down:
            tl.axvspan(down.pop(k), l["t"], color="grey", alpha=0.15, lw=0)
    for k, t0 in down.items():
        tl.axvspan(t0, T, color="grey", alpha=0.15, lw=0)
    tl.set_yticks([ymap[r] for r in robots])
    tl.set_yticklabels([NAME.get(r, r) for r in robots], fontsize=12)
    tl.set_xlim(0, T)
    tl.set_ylim(-0.6, len(robots) - 0.3)
    tl.set_xlabel("병합 후 시간 (s)")
    handles = [plt.Rectangle((0, 0), 1, 1, color=v[0]) for v in MODE.values()]
    labels = [v[1] for v in MODE.values()]
    handles += [plt.Line2D([], [], color="k", lw=0.8), plt.Line2D([], [], marker="v", color="#c0392b", ls=""),
                plt.Line2D([], [], marker="^", color="k", ls=""), plt.Line2D([], [], marker="o", color="#c0392b", ls=""),
                plt.Rectangle((0, 0), 1, 1, color="grey", alpha=0.15)]
    labels += ["여유 (t_meet - 지금 - 돌아올 시간)", "P로 출발", "합의 후 헤어짐", "P 도착", "링크 끊김 (-70 dBm)"]
    tl.legend(handles, labels, loc="upper center", bbox_to_anchor=(0.5, -0.08), ncol=5, fontsize=9, frameon=False)
    tl.set_title(f"로봇별 시간표 (max_gap {setup['max_gap_s']:.0f} s)", fontsize=12, loc="left")
    if title:
        fig.suptitle(title, fontsize=13, x=0.03, ha="left")
    fig.savefig(out, dpi=130)


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2], sys.argv[3] if len(sys.argv) > 3 else "")
