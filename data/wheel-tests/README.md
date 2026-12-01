# Wheel experiments

Original CSVs `wheel_bench_20261130_183121.csv` and `wheel_bench_20261130_183810.csv` are direct user-provided exports. `wheel_ground_20261130_190749_reconstructed.csv` is reconstructed from the supplied terminal DATA rows (35 rows; test IDs 1–4 assigned in order). This is not the original ground CSV; retrieve it from `~/RPOD/control/logs/wheel_bench_20261130_190749.csv` for archival provenance. Dates in filenames reflect the Pi clock.

Final ten samples, unloaded repeat:

| PWM | Left RPM | Right RPM |
|---:|---:|---:|
|25|27.124|20.334|
|35|38.583|31.792|
|50|55.250|47.167|

Ground commands, final five samples (RPM):

| Targets L/R | Mean L/R |
|---|---|
|15/15|13.50/12.92|
|20/20|20.08/20.17|
|15/25|15.83/24.76|
|25/15|24.91/15.08|

RPM is an interval-average encoder-derived estimate; PWM refers to the same preceding interval. No external ground truth trajectory or wheel slip measurement was collected.
