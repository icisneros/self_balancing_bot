# self_balancing_bot
Arduino-powered self balancing robot.

A local simulator compiles and runs the balance sketch against simulated IMU
and motor interfaces, with a browser UI for PID tuning:

```sh
python3 -m venv simulator/.venv
simulator/.venv/bin/python -m pip install -r simulator/requirements.txt
simulator/.venv/bin/python simulator/run.py
```

Open **http://127.0.0.1:8765**. See [simulator/README.md](simulator/README.md)
for setup, model assumptions, and limitations. The simulator runs the current Arduino firmware.
Physical parameters and IMU mounting are configured in [simulator/robot.yaml](simulator/robot.yaml).

The [V2 calibration visualizer](visualizer/README.md) renders the FreeCAD assembly
from live FRDM-K64F attitude and encoder telemetry. It includes a demo mode,
CSV capture and motor jog controls for an isolated bench fixture.

## Mechanical design

Use **millimeters (mm)** for lengths and **kilograms (kg)** for mass in all
mechanical designs. See the [V1 and V2 CAD, engineering drawings and build instructions](mechanical/README.md).
