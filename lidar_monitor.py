"""Read an RPLIDAR over USB and report the nearest object on every turn.

Example:
    python lidar_monitor.py --port COM4
    python lidar_monitor.py --port /dev/ttyUSB0 --csv scans.csv
"""
import argparse
import csv
import time


def nearest(scan):
    """Return (angle, distance_mm) of the closest valid point, or None."""
    valid = [(angle, distance) for _quality, angle, distance in scan if distance > 0]
    return min(valid, key=lambda point: point[1]) if valid else None


def clear_buffer(lidar):
    """Drop half-read bytes so that the next packet starts cleanly."""
    try:
        lidar._serial_port.reset_input_buffer()
    except Exception as error:
        print(f"[WARN] Buffer could not be cleared: {error}")


def monitor(lidar, sensor_error, writer=None, max_turns=None):
    """Read turns until stopped. A corrupt packet is skipped, not fatal."""
    turns = 0
    while True:
        try:
            for scan in lidar.iter_scans(max_buf_meas=500):
                turns += 1
                point = nearest(scan)
                if point:
                    print(f"Turn {turns:5d} | {len(scan):3d} points | nearest {point[1]:7.1f} mm at {point[0]:5.1f} deg")
                if writer:
                    now = time.time()
                    writer.writerows((f"{now:.3f}", turns, q, f"{a:.2f}", f"{d:.1f}") for q, a, d in scan)
                if max_turns and turns >= max_turns:
                    return turns
        except sensor_error as error:
            print(f"[SKIPPED] {error}. Resynchronising...")
            clear_buffer(lidar)
            time.sleep(0.1)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--port", required=True, help="serial port, such as COM4 or /dev/ttyUSB0")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--csv", help="also save every point to this file")
    args = parser.parse_args()

    from rplidar import RPLidar, RPLidarException

    lidar = RPLidar(args.port, baudrate=args.baud, timeout=3)
    log = open(args.csv, "w", newline="", encoding="utf-8") if args.csv else None
    writer = csv.writer(log) if log else None
    if writer:
        writer.writerow(["time_s", "turn", "quality", "angle_deg", "distance_mm"])

    try:
        lidar.start_motor()
        time.sleep(2)  # let the motor reach full speed
        clear_buffer(lidar)
        monitor(lidar, RPLidarException, writer)
    except KeyboardInterrupt:
        print("\nStopped by the user.")
    finally:
        if log:
            log.close()
        lidar.stop()
        lidar.stop_motor()
        lidar.disconnect()


if __name__ == "__main__":
    main()
