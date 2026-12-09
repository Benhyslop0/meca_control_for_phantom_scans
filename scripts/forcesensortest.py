#!/usr/bin/env python3

import time
import NetFT
from NetFT import Sensor
sensor = Sensor("192.168.1.1")
sensor.setBias()
sensor.zero()
sensor.startStreaming(handler=False)
try:

    sensor.tare()  # Zero the sensor with no load applied (averages 20 samples)
    print("Sensor tared. Mean values:", sensor.mean)
    sensor.startStreaming(handler=False)
    time.sleep(0.2)           # Let the first streamed sample arrive
    print("Streaming force/torque readings; press Ctrl+C to stop.")

    while True:
        values = sensor.getMeasurement()  # Get the most recent sample

          # Remove this line if you want to continuously print readings
        if values is None:
            print("No force/torque reading received")
            continue

        print(
            f"Fx: {values[0]:.2f} N, Fy: {values[1]:.2f} N, Fz: {values[2]:.2f} N, "
            # keep the rest of your formatting here
        )

except KeyboardInterrupt:
    print("\nStopping.")

finally:
    sensor.stopStreaming()