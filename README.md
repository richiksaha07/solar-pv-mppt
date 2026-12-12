# Solar PV MPPT using Perturb and Observe

Standalone PV system with a DC-DC boost converter, built in MATLAB/Simulink (Simscape Electrical).

## Files
- `solar_mppt.slx` - the Simulink model
- `build_model.m` - script that generates the model
- `images/` - scope screenshots

## Setup
| Item | Value |
|---|---|
| PV module | 1Soltech 1STH-215-P, 4 in series |
| Max power at 1000 W/m2, 25 C | about 852 W at 116 V |
| Irradiance | 1000 W/m2, drops to 700 at 0.7 s |
| Switching frequency | 5 kHz |
| Time step | 5 us (discrete) |
| Load | 60 ohm |

## How the MPPT works
The PV voltage and current pass through unit delays into a MATLAB Function block. Every 20 ms it averages them, calculates power and compares it with the previous value.

- Power went up and voltage went up: increase Vref
- Power went up and voltage went down: decrease Vref
- Power went down and voltage went up: decrease Vref
- Power went down and voltage went down: increase Vref

The step is 1 V. A bigger step tracks faster but oscillates more around the peak. The PI controller acts on Vpv - Vref. If Vpv is too high, the duty cycle goes up, which pulls the PV voltage down. Its output (0 to 0.9) is compared with a 5 kHz sawtooth to make the PWM.

## LC sizing
At the maximum power point Vin = 116 V and Vout = sqrt(P x R) = sqrt(852 x 60) = 226 V.

Duty cycle: D = 1 - Vin/Vout = 0.49

**Inductor (8 mH):** ripple = Vin x D / (L x f) = 116 x 0.49 / (0.008 x 5000) = 1.42 A, about 19 % of the 7.35 A input current.

**Output capacitor (470 uF):** ripple = Io x D / (C x f) = 3.77 x 0.49 / (0.00047 x 5000) = 0.79 V, about 0.35 %.

**Input capacitor (100 uF, 0.1 ohm):** ripple across the capacitance = 1.42 / (8 x 5000 x 100e-6) = 0.36 V. The series resistance adds about 0.14 V.

## PI tuning
Kp = 0.002, Ki = 1. The PI loop has to settle well within one MPPT period (20 ms), otherwise P&O reads a value that is still changing. Kp is small because the error is in volts and the output is a duty cycle. Raising Ki to 2 gave more ripple in PV voltage and power.

## Results
PV power:

![PPV](images/ppv.png)

Load voltage:

![Vout](images/vout.png)

## Running it
Open `solar_mppt.slx` and press Run, then open the two scopes. Needs Simscape Electrical with Specialized Power Systems (R2025b or older).
