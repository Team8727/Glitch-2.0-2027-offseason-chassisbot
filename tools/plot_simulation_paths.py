"""Draw PathPlanner and simulated odometry traces with the same field scale."""

import argparse
import csv
import math
from pathlib import Path

AUTOS = {"DriveForward": "Drive Forward", "Circle": "Circle"}
PLOT_WIDTH = 430
PLOT_HEIGHT = 294
PLOT_TOP = 115


def mark_route(cells, points, mask):
    if not points:
        return
    first_x, first_y = points[0]
    cells[first_y][first_x] |= mask
    for (start_x, start_y), (end_x, end_y) in zip(points, points[1:]):
        dx, dy = end_x - start_x, end_y - start_y
        steps = max(abs(dx), abs(dy))
        for step in range(1, steps + 1):
            x = start_x + round(dx * step / steps)
            y = start_y + round(dy * step / steps)
            cells[y][x] |= mask


def summary_panel(planned, driven, center_x, center_y, scale):
    cols, rows = 61, 18
    half_x, half_y = PLOT_WIDTH / (2 * scale), PLOT_HEIGHT / (2 * scale)
    min_x, max_x = center_x - half_x, center_x + half_x
    min_y, max_y = center_y - half_y, center_y + half_y

    def column(x):
        return round((x - min_x) / (max_x - min_x) * (cols - 1))

    def row(y):
        return round((max_y - y) / (max_y - min_y) * (rows - 1))

    cells = [[0] * cols for _ in range(rows)]
    mark_route(cells, [(column(x), row(y)) for x, y in planned], 1)
    mark_route(cells, [(column(x), row(y)) for x, y in driven], 2)
    y_labels = {row(tick): f"{tick:g}" for tick in ticks(min_y, max_y)}
    x_labels = [" "] * (cols + 2)
    for tick in ticks(min_x, max_x):
        label = f"{tick:g}"
        offset = max(0, min(column(tick) + 1 - len(label) // 2, len(x_labels) - len(label)))
        x_labels[offset:offset + len(label)] = label
    symbols = " .o#"
    lines = ["```text", "Field Y (m)", "       +" + "-" * cols + "+"]
    for index, cells_in_row in enumerate(cells):
        trace = "".join(symbols[cell] for cell in cells_in_row)
        lines.append(f"{y_labels.get(index, ''):>6} |{trace}|")
    lines.extend(["       +" + "-" * cols + "+",
                  "       " + "".join(x_labels).rstrip(),
                  "        Field X (m)", "```"])
    return "\n".join(lines)


def write_summary(summary_file, traces, center_x, center_y, scale):
    lines = [
        "### PathPlanner route comparison",
        "",
        "`.` Planned · `o` Simulated odometry · `#` Both in the same plot cell",
        "",
        "The plots share a field scale. Use the simulation test report for measured errors.",
    ]
    for title, (planned, driven) in traces.items():
        lines.extend(["", f"#### {title}", ""])
        if planned or driven:
            lines.append(summary_panel(planned, driven, center_x, center_y, scale))
        if not driven:
            lines.append("\nNo simulated odometry recorded.")
    with summary_file.open("a", encoding="utf-8") as summary:
        summary.write("\n".join(lines) + "\n")


def read_trace(path):
    planned, driven = [], []
    traces = {"planned": planned, "driven": driven}
    with path.open(newline="", encoding="utf-8") as source:
        for row in csv.DictReader(source):
            point = (float(row["x_m"]), float(row["y_m"]))
            if all(math.isfinite(value) for value in point):
                traces[row["trace"]].append(point)
    return planned, driven


def ticks(lower, upper):
    target_step = (upper - lower) / 6
    magnitude = 10 ** math.floor(math.log10(target_step))
    step = next(factor * magnitude for factor in (1, 2, 5, 10)
                if factor * magnitude >= target_step)
    return [index * step for index in range(math.ceil(lower / step), math.floor(upper / step) + 1)]


def plot_panel(title, planned, driven, left, center_x, center_y, scale):
    bottom = PLOT_TOP + PLOT_HEIGHT
    right = left + PLOT_WIDTH

    def project(point):
        x, y = point
        return (left + PLOT_WIDTH / 2 + (x - center_x) * scale,
                PLOT_TOP + PLOT_HEIGHT / 2 - (y - center_y) * scale)

    def trace(points, style):
        coordinates = " ".join(f"{x:.2f},{y:.2f}" for x, y in map(project, points))
        return f'<polyline class="{style}" points="{coordinates}"/>'

    panel = [
        f'<text class="panel-title" x="{left}" y="99">{title}</text>',
        f'<rect class="grid-background" x="{left}" y="{PLOT_TOP}" width="{PLOT_WIDTH}" height="{PLOT_HEIGHT}"/>',
    ]
    half_x, half_y = PLOT_WIDTH / (2 * scale), PLOT_HEIGHT / (2 * scale)
    for x_tick in ticks(center_x - half_x, center_x + half_x):
        x, _ = project((x_tick, center_y))
        panel.append(f'<path class="grid" d="M{x:.2f},{PLOT_TOP} V{bottom}"/>')
        panel.append(f'<text class="tick" x="{x:.2f}" y="{bottom + 20}" text-anchor="middle">{x_tick:g}</text>')
    for y_tick in ticks(center_y - half_y, center_y + half_y):
        _, y = project((center_x, y_tick))
        panel.append(f'<path class="grid" d="M{left},{y:.2f} H{right}"/>')
        panel.append(f'<text class="tick" x="{left - 9}" y="{y + 4:.2f}" text-anchor="end">{y_tick:g}</text>')
    axis_x, axis_y = left - 52, PLOT_TOP + PLOT_HEIGHT / 2
    panel.extend([
        f'<text class="axis" x="{left + PLOT_WIDTH / 2}" y="{bottom + 43}" text-anchor="middle">Field X (m)</text>',
        f'<text class="axis" x="{axis_x}" y="{axis_y}" text-anchor="middle" '
        f'transform="rotate(-90 {axis_x} {axis_y})">Field Y (m)</text>',
    ])
    if planned:
        panel.append(trace(planned, "planned"))
        start_x, start_y = project(planned[0])
        end_x, end_y = project(planned[-1])
        panel.append(f'<circle class="marker" cx="{start_x:.2f}" cy="{start_y:.2f}" r="5"/>')
        panel.append(f'<rect class="marker" x="{end_x - 4:.2f}" y="{end_y - 4:.2f}" width="8" height="8"/>')
    if len(driven) > 1:
        panel.append(trace(driven, "driven"))
    elif driven:
        x, y = project(driven[0])
        panel.append(f'<circle cx="{x:.2f}" cy="{y:.2f}" r="4" fill="#ed6347"/>')
    else:
        panel.append(f'<text class="missing" x="{left + PLOT_WIDTH / 2}" y="{bottom - 12}" '
                     'text-anchor="middle">No simulated odometry recorded</text>')
    return "\n".join(panel)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace_dir", type=Path)
    parser.add_argument("--summary", type=Path, help="append inline route plots to a GitHub Actions job summary")
    args = parser.parse_args()
    traces = {}
    for filename, title in AUTOS.items():
        csv_path = args.trace_dir / f"{filename}.csv"
        traces[title] = read_trace(csv_path) if csv_path.is_file() else ([], [])
    points = [point for series in traces.values() for trace in series for point in trace]
    if not points:
        print("No path coordinates were recorded; skipping the plot.")
        return

    xs, ys = zip(*points)
    center_x, center_y = (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2
    scale = min(PLOT_WIDTH / (max(xs) - min(xs) + 0.8),
                PLOT_HEIGHT / (max(ys) - min(ys) + 0.8))
    panels = "\n".join(plot_panel(title, planned, driven, 82 + index * 518,
                                  center_x, center_y, scale)
                       for index, (title, (planned, driven)) in enumerate(traces.items()))
    output = args.trace_dir / "path-comparison.svg"
    output.write_text(f'''<svg xmlns="http://www.w3.org/2000/svg" width="1080" height="486" viewBox="0 0 1080 486"
     role="img" aria-labelledby="title description">
<title id="title">PathPlanner route comparison</title>
<desc id="description">Planned paths and simulated odometry for Drive Forward and Circle, using equal field scales.</desc>
<style>
  text {{ font-family: system-ui, sans-serif; fill: #18304b; }}
  .title {{ font-size: 26px; font-weight: 700; }}
  .panel-title {{ font-size: 20px; font-weight: 650; }}
  .legend, .axis, .missing {{ font-size: 14px; }}
  .tick {{ font-size: 12px; fill: #485b70; }}
  .grid-background {{ fill: #f5f8fc; stroke: #cbd5e1; }}
  .grid {{ stroke: #dce5ef; fill: none; }}
  .planned, .driven {{ fill: none; stroke-linecap: round; stroke-linejoin: round; }}
  .planned {{ stroke: #244778; stroke-width: 6; }}
  .driven {{ stroke: #ed6347; stroke-width: 2.7; stroke-dasharray: 6 5; }}
  .marker {{ stroke: #244778; stroke-width: 2; fill: white; }}
</style>
<rect width="1080" height="486" fill="white"/>
<text class="title" x="26" y="39">PathPlanner route comparison</text>
<path class="planned" d="M28,63 H56"/><text class="legend" x="66" y="68">Planned</text>
<path class="driven" d="M157,63 H185"/><text class="legend" x="195" y="68">Simulated odometry</text>
<circle class="marker" cx="371" cy="63" r="5"/><text class="legend" x="382" y="68">Start</text>
<rect class="marker" x="437" y="59" width="8" height="8"/><text class="legend" x="452" y="68">Goal</text>
{panels}
</svg>
''', encoding="utf-8")
    print(f"Wrote {output}")
    if args.summary:
        write_summary(args.summary, traces, center_x, center_y, scale)


if __name__ == "__main__":
    main()
