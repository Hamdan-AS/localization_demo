import argparse
import csv
import math
from pathlib import Path
import statistics


def _float(row, key):
    try:
        return float(row[key])
    except (KeyError, TypeError, ValueError):
        return math.nan


def _series(rows, key):
    return [_float(row, key) for row in rows]


def _finite(values):
    return [value for value in values if math.isfinite(value)]


def _save(fig, output, name):
    fig.tight_layout()
    fig.savefig(output / name, dpi=160)
    fig.clf()


def generate_plots(csv_path, output_dir):
    import matplotlib.pyplot as plt

    with Path(csv_path).open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    if not rows:
        raise ValueError("metrics CSV contains no rows")
    output = Path(output_dir)
    output.mkdir(parents=True, exist_ok=True)
    event = _series(rows, "event_time_sec")
    origin = min(_finite(event))
    elapsed = [value - origin for value in event]
    gps = sorted(set(_finite(_series(rows, "gps_time_sec"))))
    lidar = sorted(set(_finite(_series(rows, "lidar_time_sec"))))

    fig, axes = plt.subplots(2, 1, figsize=(10, 6))
    axes[0].hlines(1, gps[0] - origin, gps[-1] - origin, label="GPS") if gps else None
    axes[0].hlines(0, lidar[0] - origin, lidar[-1] - origin, label="LiDAR") if lidar else None
    axes[0].set_yticks([0, 1], ["LiDAR", "GPS"])
    axes[0].set_xlabel("Elapsed time (s)")
    axes[0].set_title("Topic interval overlap")
    if len(gps) > 1:
        axes[1].plot([value - origin for value in gps[1:]],
                     [b - a for a, b in zip(gps, gps[1:])], label="GPS interval")
    if len(lidar) > 1:
        axes[1].plot([value - origin for value in lidar[1:]],
                     [b - a for a, b in zip(lidar, lidar[1:])], label="LiDAR interval")
    axes[1].set_xlabel("Elapsed time (s)")
    axes[1].set_ylabel("Inter-message interval (s)")
    axes[1].legend()
    _save(fig, output, "01_timing_overview.png")

    residual = _series(rows, "timestamp_residual_sec")
    valid_residual = _finite(residual)
    fig, axes = plt.subplots(2, 1, figsize=(10, 7))
    axes[0].plot(elapsed, residual, linewidth=0.8)
    axes[0].axhline(0.25, color="red", linestyle="--", label="250 ms")
    axes[0].set_ylabel("Residual (s)")
    axes[0].legend()
    axes[1].hist(valid_residual, bins=50)
    axes[1].set_xlabel("Residual (s)")
    axes[1].set_ylabel("Associations")
    _save(fig, output, "02_residuals.png")

    fig, axes = plt.subplots(2, 1, figsize=(10, 7))
    axes[0].plot(elapsed, _series(rows, "gps_queue_depth"), label="GPS")
    axes[0].plot(elapsed, _series(rows, "lidar_queue_depth"), label="LiDAR")
    axes[0].plot(elapsed, _series(rows, "velocity_queue_depth"), label="Velocity")
    axes[0].set_ylabel("Queue depth")
    axes[0].legend()
    axes[1].plot(elapsed, _series(rows, "buffer_memory_mb"))
    axes[1].set_ylabel("Buffer memory (MiB)")
    axes[1].set_xlabel("Elapsed time (s)")
    _save(fig, output, "03_queue_memory.png")

    fig, ax = plt.subplots(figsize=(10, 5))
    ax.plot(elapsed, _series(rows, "queue_wait_sec"), label="Queue wait")
    ax.plot(elapsed, _series(rows, "matching_duration_sec"), label="Match")
    ax.plot(elapsed, _series(rows, "processing_duration_sec"), label="Processing")
    ax.plot(elapsed, _series(rows, "output_latency_sec"), label="Output latency")
    ax.set_xlabel("Elapsed time (s)")
    ax.set_ylabel("Seconds")
    ax.legend()
    _save(fig, output, "04_latency.png")

    fig, axes = plt.subplots(2, 1, figsize=(10, 7))
    axes[0].plot(elapsed, _series(rows, "gps_age_sec"), label="GPS age")
    dropout = [float(value.lower() == "true") for value in
               (row["gps_dropout"] for row in rows)]
    axes[0].fill_between(elapsed, 0, dropout, alpha=0.25, label="dropout")
    axes[0].legend()
    tolerances = [0.01, 0.05, 0.10, 0.25, 0.50, 1.0]
    coverage = [sum(abs(value) <= limit for value in valid_residual)
                / len(rows) * 100.0 for limit in tolerances]
    axes[1].plot([value * 1000.0 for value in tolerances], coverage, marker="o")
    axes[1].set_xlabel("Tolerance (ms)")
    axes[1].set_ylabel("Coverage (%)")
    _save(fig, output, "05_dropout_coverage.png")

    fig, axes = plt.subplots(2, 1, figsize=(10, 8))
    axes[0].plot(_series(rows, "east_m"), _series(rows, "north_m"))
    axes[0].scatter([0.0], [0.0], color="red", label="Static reference")
    axes[0].set_xlabel("East (m)")
    axes[0].set_ylabel("North (m)")
    axes[0].axis("equal")
    axes[0].legend()
    axes[1].plot(elapsed, _series(rows, "horizontal_distance_m"), label="Horizontal")
    axes[1].plot(elapsed, _series(rows, "distance_3d_m"), label="3D")
    axes[1].set_xlabel("Elapsed time (s)")
    axes[1].set_ylabel("Distance (m)")
    axes[1].legend()
    _save(fig, output, "06_enu_distance.png")

    # The counters are cumulative in SyncMetrics, so plotting them directly
    # shows when each outcome accumulated during the run.  This is more useful
    # for diagnosing dropouts than a single end-of-run total.
    fig, axes = plt.subplots(2, 1, figsize=(10, 8), sharex=True)
    axes[0].plot(elapsed, _series(rows, "match_rate"), label="Match rate")
    axes[0].set_ylabel("Match rate")
    axes[0].set_ylim(-0.02, 1.02)
    axes[0].grid(True, alpha=0.25)
    axes[0].legend()
    counter_series = (
        ("accepted_count", "Accepted"),
        ("rejected_residual_count", "Residual rejected"),
        ("rejected_age_count", "Age rejected"),
        ("no_gps_count", "No GPS"),
    )
    for key, label in counter_series:
        axes[1].plot(elapsed, _series(rows, key), label=label)
    axes[1].set_xlabel("Elapsed time (s)")
    axes[1].set_ylabel("Cumulative frames")
    axes[1].grid(True, alpha=0.25)
    axes[1].legend()
    _save(fig, output, "07_match_quality.png")

    summary = ["# GPS-LiDAR Synchronization Metrics", ""]
    summary.append(f"- Associations: {len(rows)}")
    if valid_residual:
        ordered = sorted(abs(value) for value in valid_residual)
        p95 = ordered[min(len(ordered) - 1, math.ceil(0.95 * len(ordered)) - 1)]
        summary.extend([
            f"- Median absolute residual: {statistics.median(ordered):.6f} s",
            f"- P95 absolute residual: {p95:.6f} s",
            f"- Maximum absolute residual: {max(ordered):.6f} s",
        ])
    summary.extend([
        f"- Accepted: {_float(rows[-1], 'accepted_count'):.0f}",
        f"- Rejected by residual: {_float(rows[-1], 'rejected_residual_count'):.0f}",
        f"- Rejected by age: {_float(rows[-1], 'rejected_age_count'):.0f}",
        f"- No GPS: {_float(rows[-1], 'no_gps_count'):.0f}",
        f"- Final match rate: {_float(rows[-1], 'match_rate'):.2%}",
    ])
    (output / "sync_metrics_summary.md").write_text(
        "\n".join(summary) + "\n", encoding="utf-8"
    )


def main():
    parser = argparse.ArgumentParser(description="Plot GPS-LiDAR sync metrics CSV")
    parser.add_argument("csv")
    parser.add_argument("--output-dir", default="gps_lidar_sync_plots")
    args = parser.parse_args()
    generate_plots(args.csv, args.output_dir)


if __name__ == "__main__":
    main()
