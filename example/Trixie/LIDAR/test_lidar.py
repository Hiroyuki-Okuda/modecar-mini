import time

import ydlidar
from lidar_config import PORT, configure_lidar


SCAN_COUNT = 10

ydlidar.os_init()
laser = ydlidar.CYdLidar()
configure_lidar(laser, ydlidar)

if laser.initialize():
    if laser.turnOn():
        scan = ydlidar.LaserScan()
        scan_number = 0

        while scan_number < SCAN_COUNT:
            if laser.doProcessSimple(scan):
                scan_number += 1
                print(f"Scan {scan_number}: {scan.points.size()} points")
                for point in scan.points:
                    print(
                        f"  angle={point.angle:.3f} rad, "
                        f"range={point.range:.3f} m, "
                        f"intensity={point.intensity}"
                    )
            else:
                print("Failed to get lidar data; retrying.")
                time.sleep(0.05)

        laser.turnOff()

laser.disconnecting()
