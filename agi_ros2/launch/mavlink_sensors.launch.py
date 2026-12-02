"""MAVLink telemetry only, using the hardware profile without requiring a vehicle model."""
from pathlib import Path
from runpy import run_path


def generate_launch_description():
    flight = run_path(str(Path(__file__).with_name('flight.launch.py')))
    return flight['generate_launch_description'](sensor_only=True)
