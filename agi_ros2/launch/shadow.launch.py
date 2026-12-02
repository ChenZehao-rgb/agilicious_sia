"""The hardware profile with an immutable prohibition on serial control frames."""
from pathlib import Path
from runpy import run_path


def generate_launch_description():
    flight = run_path(str(Path(__file__).with_name('flight.launch.py')))
    return flight['generate_launch_description'](shadow=True)
