import json
import sys
import warnings
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
with warnings.catch_warnings():
    warnings.simplefilter("ignore")
    import matplotlib.pyplot as plt

COLUMNS = [
    ("max_speed", "Швидкість, м/с"), ("planned_length", "Довжина шляху, м"),
    ("traveled", "Пройдено, м"), ("plan_ms", "Час планування, мс"),
    ("expanded", "Розгорнуті клітини"), ("replans", "Перебудови"),
    ("straight_moves", "Гориз./верт. переходи"), ("diagonal_moves", "Діаг. переходи"),
    ("turns", "Повороти"), ("mission_time", "Тривалість, с"),
    ("min_scan", "Мін. відстань, м"), ("max_error", "Макс. похибка, м"), ("success", "Успіх"),
]


def load(paths):
    runs = []
    for path in paths:
        data = json.loads(Path(path).read_text())
        data["summary"]["max_speed"] = data["parameters"]["max_speed"]
        runs.append(data)
    return runs


def cell(value):
    if isinstance(value, bool):
        return "так" if value else "ні"
    return f"{value:.2f}" if isinstance(value, float) else str(value)


def table(runs):
    lines = ["| Запуск | " + " | ".join(title for _, title in COLUMNS) + " |",
             "|---" * (len(COLUMNS) + 1) + "|"]
    for run in runs:
        s = run["summary"]
        lines.append(f"| {s['label']} | " + " | ".join(cell(s[k]) for k, _ in COLUMNS) + " |")
    return "\n".join(lines)


def map_figure(run, out):
    fig, ax = plt.subplots(figsize=(7, 7))
    if run["occupied"]:
        xs, ys = zip(*run["occupied"])
        ax.scatter(xs, ys, s=1, c="black", label="Карта (зайняті клітини)")
    for i, plan in enumerate(run["plans"]):
        px, py = zip(*plan["path"])
        ax.plot(px, py, "--", color="tab:orange", linewidth=1,
                label="Заплановані шляхи" if i == 0 else None)
    tx, ty = zip(*run["track"])
    ax.plot(tx, ty, color="tab:blue", linewidth=2, label="Фактична траєкторія")
    for p in run["points"]:
        ax.plot(*p["target"], "r*", markersize=12)
        ax.annotate(f"P{p['index']}", p["target"], textcoords="offset points", xytext=(5, 5))
    ax.set_aspect("equal")
    ax.grid(alpha=0.3)
    ax.set_xlabel("x, м")
    ax.set_ylabel("y, м")
    ax.legend(loc="lower right")
    fig.savefig(out, dpi=130, bbox_inches="tight")
    plt.close(fig)


def speed_figure(runs, out):
    runs = sorted(runs, key=lambda r: r["summary"]["max_speed"])
    speeds = [r["summary"]["max_speed"] for r in runs]
    fig, axes = plt.subplots(1, 3, figsize=(12, 3.5))
    for ax, key, title in zip(axes, ("mission_time", "max_error", "min_scan"),
                              ("Тривалість місії, с", "Макс. похибка точки, м (допуск 0,2)",
                               "Мін. відстань до перешкод, м")):
        ax.plot(speeds, [r["summary"][key] for r in runs], "o-", color="#4285F4")
        ax.set_title(title)
        ax.set_xlabel("Гранична швидкість, м/с")
        ax.set_ylim(bottom=0)
        ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(out, dpi=130)
    plt.close(fig)


def main():
    paths = sys.argv[1:] or sorted(Path("results").glob("*.json"))
    runs = load(paths)
    out = Path("analysis")
    for run in runs:
        map_figure(run, out / f"map_{run['summary']['label']}.png")
    if len(runs) > 1:
        speed_figure([r for r in runs if r["summary"]["label"][:2] in ("T2", "T5")],
                     out / "speed.png")
    text = table(runs)
    print(text)
    (out / "results.md").write_text(text + "\n")


if __name__ == "__main__":
    main()
