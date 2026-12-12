# Digital PID Controller Assignment

## Project purpose

This project reproduces the lecture's discrete-time PID controller example.
It compares P, PI, PD, and PID controllers using the same discrete-time plant.

The main implementation is a sample-by-sample simulation using the
incremental PID difference equation. The Octave Control package is used
separately to inspect closed-loop poles.

## Files

- `Assignment.m`: complete simulation, calculations, plots, and pole check.
- `README.md`: project overview and equations.
- `PID_Controller_Comparison.png`: generated response plot.
- `PID_Control_Signal.png`: generated PID control-signal plot.

The two PNG files are generated when the script runs.

## Parameters from the lecture

- Sampling period: `Ts = 0.1 s`
- Plant: `y[k+1] = 0.8*y[k] + 0.2*u[k]`
- PID gains: `Kp = 1`, `Ki = 2`, `Kd = 0.02`
- Reference: unit step, `r[k] = 1`
- Initial conditions: `u[-1] = e[-1] = e[-2] = 0`

## Incremental digital PID equation

`u[k] = u[k-1] + b0*e[k] + b1*e[k-1] + b2*e[k-2]`

where:

- `b0 = Kp + Ki*Ts + Kd/Ts`
- `b1 = -Kp - 2*Kd/Ts`
- `b2 = Kd/Ts`

For the lecture's PID gains:

- `b0 = 1.4`
- `b1 = -1.4`
- `b2 = 0.2`

Therefore:

`u[k] = u[k-1] + 1.4*e[k] - 1.4*e[k-1] + 0.2*e[k-2]`

The error is `e[k] = r[k] - y[k]`.

## Controllers compared

| Controller | Kp | Ki | Kd |
|---|---:|---:|---:|
| P | 1 | 0 | 0 |
| PI | 1 | 2 | 0 |
| PD | 1 | 0 | 0.02 |
| PID | 1 | 2 | 0.02 |

## Run using GNU Octave

Install the Control package if needed:

```bash
sudo apt install octave octave-control
```

Run from the project directory:

```bash
octave-clean Assignment.m
```

If the `octave-clean` alias is not available in a terminal, use:

```bash
env -i HOME="$HOME" PATH="/usr/bin:/bin" DISPLAY="$DISPLAY" \
XAUTHORITY="$XAUTHORITY" XDG_RUNTIME_DIR="/run/user/$(id -u)" \
octave Assignment.m
```

For command-line execution without graphical windows:

```bash
octave-cli Assignment.m
```

The script saves the figures as PNG files in the current working directory.

## Interpretation notes

- P control can leave a nonzero steady-state tracking error.
- Integral action can eliminate constant step tracking error when the closed loop is stable.
- Derivative action responds to changes in error and can affect transient behavior.
- A discrete-time closed-loop system is stable when all closed-loop poles are strictly inside the unit circle.
- Rise time is measured between the first 10% and 90% crossings of the response's final value.
- Settling time is measured using a ±2% band around the final value.
- Steady-state error is measured against the unit reference.

These results belong to this lecture's particular plant and gain choices. They are not universal PID performance guarantees.
