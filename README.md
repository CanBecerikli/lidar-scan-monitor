# LiDAR Scan Monitor

A command-line tool that reads an RPLIDAR over USB, prints the nearest object on every turn, and can log every point to a CSV file.

## Why I wrote it

While testing a LiDAR for our unmanned ground vehicle, a single corrupt packet (`Descriptor length mismatch`) stopped the whole program. This version skips the bad packet, clears the serial buffer and keeps reading.

## Run it

```bash
pip install -r requirements.txt
python lidar_monitor.py --port COM4
python lidar_monitor.py --port /dev/ttyUSB0 --csv scans.csv
```

Example line of output:

```
Turn    12 | 118 points | nearest   450.0 mm at  30.0 deg
```

The CSV file has one row per point: `time_s`, `turn`, `quality`, `angle_deg`, `distance_mm`.

## Test it without a sensor

```bash
python -m unittest
```

The tests use a fake sensor that fails halfway, to check that reading continues.
