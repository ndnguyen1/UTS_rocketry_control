# Airbrake Telemetry — Updates

Running log of analysis work on the airbrake flight-computer UART logs.

## Data format

UART logs are CSV with columns:
`utc_time, unix_time_s, monotonic_ms, rx_bytes, raw_text, raw_hex`

The `raw_text` field carries two record types:

**1. `KAB` — airbrake controller state** (9 numbers after the tag):

| # | field | notes |
|---|-------|-------|
| 1 | `timestamp` | controller clock |
| 2 | `command` | commanded airbrake actuation |
| 3 | `last_fraction` | previous actuation fraction |
| 4 | `servo_pwm` | servo pulse width (µs) |
| 5 | `pred_apogee` | predicted apogee |
| 6 | `pred_apogee_energy` | predicted apogee (energy method) |
| 7 | `target_reachable` | binary 0/1 |
| 8 | `altitude` | m |
| 9 | `velocity` | m/s |

> Gotcha: KAB lines carry a leading `\r` byte (hex starts `0d4b4142`), so
> `startswith("KAB")` fails — `.strip()` first.

**2. `st=` — flight telemetry:** `st=<state> alt=<m> vel=<m/s> acc=<raw>`
(acc ~1000 ≈ 1 g). Flight states step `2 → 3 → 5 → 6 → 7`.

## Current files

- `airbrake_uart_log_5Sep26.csv` — current log (200 KAB rows, 576 `st=` rows, 216 other).
- `airbrake_uart_log_5Sep26_analysis.ipynb` — analysis notebook (8 cells).
- `kab_fields.png` — exported KAB field plots.

## History

- **Parsed the UART payload** — regex-extracted `st/alt/vel/acc` and the 9 KAB fields;
  handled the garbled boot lines (`BMP388 OK`, corrupted bytes) by skipping non-matching rows.
- **Characterised the first log** — the large all-`st=7` capture was a ~38 min static
  **bench test** (altitude 4–16 m, brakes never fired), ~25 Hz, no dropouts.
- **Found KAB records** in `_0` — 200 rows, plotted each of the 8 fields vs. its timestamp;
  labelled them once meanings were provided.
- **Concatenated logs** 0 → 1 → 2 into one file, header written once.
- **Combined notebook** — placed KAB (8 fields) and `st=` (alt/vel/acc) on one shared
  clock (seconds since first packet); the ~20 s KAB control window falls inside a real
  powered flight (acc spikes to ~15,466 during burn).

## Environment notes

- Run notebooks with `/usr/bin/python3` (3.9) via `nbclient` — has pandas/matplotlib/ipykernel.
- The default `jupyter` launcher points at a broken Homebrew Python 3.14 (`pyexpat`
  linking error) — do not use it to execute.

## Next steps

- Overlay KAB `altitude`/`velocity` against the `st=` `alt`/`vel` to check subsystem agreement.
- Mark deploy events (first non-zero `command`) on the altitude trace.
- Compare `pred_apogee` vs `pred_apogee_energy` convergence during the burn/coast.
