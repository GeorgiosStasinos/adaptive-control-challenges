# Telemetry data

| File | Description |
| --- | --- |
| `raw/aircraft-telemetry.txt` | Original browser-console log of five values per record: altitude (`y`), horizontal velocity (`vx`), vertical velocity (`vy`), pitch rate (`pitch_rate`), and time (`T`). |
| `raw/time-only.txt` | Original separate log of timestamps only; not a five-value telemetry record and not an input to the parser. |
| `processed/aircraft-telemetry.csv` | Parsed data exported by `scripts/plot_telemetry.py`, with time as the first column. |

The five-value log has 6,419 records. Each original record contains a console prefix such as `VM478:458` followed by a numeric value. The parser accepts both prefixed and plain numeric lines, checks record size and strictly increasing time, and rejects invalid data rather than silently dropping it. Values are preserved as floating-point numbers; no interpolation or smoothing is applied. The separate timestamp-only log is preserved for provenance. The source does not identify which controller produced the aircraft telemetry, so no method is assigned to it.
