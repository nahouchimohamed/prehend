# Configuration

`config/cell.json` holds link lengths and recovery policies keyed by alarm code (`E2001`, …).

`config/catalog.json` is an array of item profiles: `id`, `grip` (`vacuum`|`pinch`), `mass_kg`, `height_mm`, `width_mm`, optional vacuum/pinch thresholds, `speed_scale`, `max_attempts`, `fragile`.

# Job format

```json
{
  "job_id": "restock_demo",
  "shelf": {"origin_mm": [x,y,z], "pitch_mm": [dx,dy], "rows": 2, "cols": 3},
  "detections": [{"item": "pet_500", "x_mm": 0, "y_mm": 0, "yaw_deg": 0, "confidence": 0.9}]
}
```

Slots fill row-major. Telemetry is JSONL, one record per cycle. Summary fields: picks, failures, mean_cycle_s, picks_per_min.

Run:

```
prehend_cli run --catalog config/catalog.json --job config/jobs/restock_demo.json --telemetry out.jsonl
```
