# BalanceBot: what you need to write a controller

Start with `robot_io.py`. It shows how to read the IMU and wheels, send wheel torques, run at a
fixed rate and stop safely, the same on the robot and in the simulator (`bbsim.py`). It has no
controller: write yours in its `controller()`. `--read` prints the sensors with the motors off;
`--wheel-test` nudges each wheel forward (lift the robot first).

## Hardware

| part | what |
|---|---|
| computer | Raspberry Pi 4, Raspbian 11 (32-bit), Python 3.9 |
| CAN + IMU | mjbots pi3hat (4 CAN-FD buses, IMU on board), on the Pi's header |
| motor drivers | 2 × moteus r4.11, one per CAN bus |
| motors | 2 × mj5208, direct drive (no gearbox) |
| wheels | 115 mm PLA, no tires (low grip) |
| battery | 36 V (10S Li-ion): 42 V full, about 33 V empty. Charge it below ~34 V |
| rests | a tennis ball on each side: lying on one, the robot tilts about 66–68° |

Wiring (in `robot.json`):

| robot side (facing the Pi side) | CAN bus | moteus id | sign |
|---|---|---|---|
| left | 2 | 2 | −1 |
| right | 1 | 1 | +1 |

Sign: multiply the moteus position, velocity and torque by it, and + means rolling forward.
Both moteus are set to position limits nan, `servo.max_voltage` 44 V, flux braking above 42.5 V.

## Frames and signs

- Robot frame: x forward (toward the Pi side), y left (along the axle), z up.
- Pitch > 0: leaning forward. Wheel angle and speed > 0: rolling forward. Yaw > 0: turning left.
- The moteus measures the wheel *relative to the body*. Distance rolled on the floor is
  `r · (wheel angle + pitch)`; speed is `r · (wheel speed + pitch rate)`.
- Turning: yaw rate = `r · (right wheel speed − left wheel speed) / track`.

## IMU

- The pi3hat reports `accel_mps2` **with gravity removed** and `rate_dps` with its own gyro
  bias removed. The example's `raw_accel()` puts gravity back, so the accelerometer gives the tilt.
- Its axes are not the robot's. `robot.json` holds `imu_up` and `imu_axle` in the pi3hat's axes,
  measured on this robot from gravity (lying on its back ball, and held upright). The pi3hat's
  +y is up and +x is the axle. `robot_io.py` turns the readings into the robot frame for you.
  The simulated IMU has different axes; `robot_io.py` handles that too.
- It sits 35 mm forward of and 105 mm above the axle, so it also feels the robot's rotation.
- Measured at rest: noise 0.02–0.04 m/s², |g| reads 10.0 m/s².
- The accelerometer only shows tilt while the robot is not accelerating (a 20 N push reads
  like 45° of tilt). Use the gyro for fast changes.

## Numbers for a model

From the CAD at assumed densities (`model/mass_budget.md`; the simulator uses the same model,
`model/balance_bot.xml`):

| | |
|---|---|
| total mass | 2.08 kg |
| body (everything but wheels and rotors) | 1.75 kg, centre of mass 100 mm above the axle, 1 mm forward |
| body pitch inertia, about its centre of mass | 0.0107 kg·m² |
| yaw inertia (whole robot, about the vertical through the axle) | 0.0064 kg·m² |
| each wheel + rotor | 164 g, spin inertia 2.8e−4 kg·m² |
| wheel radius / track | 57.5 mm / 154.6 mm |
| balance point | about 1–3° from where the IMU calibration says upright (`pitch_trim_deg` in `robot.json` was learned on the robot) |

## Timing and limits

- One pi3hat cycle (both motor commands out, replies and IMU back) takes about 2.7 ms, so run
  at 200 Hz (5 ms). 400 Hz does not fit.
- A torque you send acts from the next cycle: one cycle of delay.
- Torque: motors peak at about 1.7 N·m; start with 0.8 or less. In the simulator (floor
  friction 0.6) a wheel slips above about 0.35 N·m; the bare PLA wheels may grip less than that.
  While a wheel slips, its speed says nothing about how fast the robot moves.
- Wheel speed: the moteus appear to cap it near 12 rev/s (75 rad/s), not yet investigated.
- The moteus watchdog stops a motor 0.1 s after the last command (`robot_io.py` sets this).
- Only one program can use the pi3hat at a time ("could not acquire lock"), and it needs sudo.

## Safety

- Hold it upright when starting, and keep a hand near. Stop the program with Ctrl-C.
- Keep a tilt cutoff (`robot_io.py`: 40°) and a torque limit in every program.
- To stop it in a hurry, tip it past the cutoff. Lifting it does not stop `robot_io.py`: the
  wheels just spin up.

## Access

Wireless: the robot makes its own Wi-Fi network, **BalanceBot** (ask for the password). Join it,
then `ssh c312@192.168.4.1` (user `c312`; ask for that password too). While joined, the laptop
has no internet over Wi-Fi, and neither does the Pi.

Over an Ethernet cable (always works): the Pi's Ethernet port has the fixed address 192.168.42.2.
Give your laptop's wired adapter 192.168.42.1, mask 255.255.255.0, no router, then
`ssh c312@192.168.42.2`. From a Mac or Linux, `ssh c312@raspberrypi.local` often works over the
cable with no setup.

- Copy your code to the Pi with `scp -r` or `rsync`, into a folder of your own (bring
  `robot.json` with it). The Pi already has numpy, moteus and moteus-pi3hat.
- Run it with `sudo python3 ...` (the pi3hat needs root), inside `tmux` so it survives a
  dropped connection.
- To put the Pi on an ordinary Wi-Fi network instead (for example to install packages), add the
  network to `/etc/wpa_supplicant/wpa_supplicant.conf` and run
  `sudo sh ~/balance-bot/robot/wifi_mode.sh client`; `... wifi_mode.sh ap` switches back.

## Simulator

`python3 robot_io.py --sim` (add `--view` to watch, run with `mjpython` on macOS; `--push 10`
shoves it at 3 s; `--friction 0.3` makes the floor slippery). `bbsim.Sim` also takes
`battery_mass`, `torque_scale` and `slippery_patch`, to try your controller on a robot unlike the
model, and `true_pitch()` / `true_position()` to check your estimates. The model is built from the
CAD. It has sensor noise and bias, the one-cycle delay and wheel slip, but not the moteus speed
cap or how the real floor grips PLA. A balance controller that ignores wheel slip falls to pushes
over roughly 15 N in it.

## What has been run on the real robot (Dec 2026)

Balancing and driving with the lab's own controller: works. Getting up off a tennis ball: does
not yet (the wheels stop accelerating at the speed cap). `robot_io.py` has only run in the
simulator so far.
