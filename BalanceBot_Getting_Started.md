# BalanceBot: getting started

## 1. Simulator (your laptop)

```
git clone https://github.com/JustinValentine/balancebot312sim.git
cd balancebot312sim
pip install -r requirements.txt          # Python 3.9 or newer
python3 robot_io.py --sim                 # prints the sensors; the robot falls over (no controller yet)
mjpython robot_io.py --sim --view         # with a 3D view (macOS; on Windows/Linux use python3)
```

Read `ROBOT.md` first: frames, signs, the IMU, masses, limits.

## 2. Write your controller

Everything goes in `controller(s, t)` in `robot_io.py`. Every 5 ms it gets the accelerometer,
gyro and both wheels (already in the robot's frame) and returns the two wheel torques.

A sensible order:
1. Estimate the tilt from the gyro and accelerometer. In `--sim`, check it against
   `robot.sim.true_pitch()`.
2. Balance in place.
3. Make it robust: `--push 10`, `--friction 0.3`, and a robot unlike the model
   (`bbsim.Sim` takes `battery_mass`, `torque_scale`).
4. Then driving and turning.

## 3. On the robot

1. Charge the battery (36 V pack; charge it below about 34 V).
2. Connect: join the Wi-Fi **BalanceBot** and `ssh c312@192.168.4.1`, or use an Ethernet cable
   (laptop at 192.168.42.1, then `ssh c312@192.168.42.2`). Ask Justin for the passwords.
3. Copy your folder over: `scp -r balancebot312sim c312@192.168.4.1:~/`
4. On the Pi, in that folder:
   - `sudo python3 robot_io.py --read`: motors off. Tilt it toward the Pi side: the tilt should go
     positive. Roll it forward: both wheels should go positive.
   - `sudo python3 robot_io.py --wheel-test`: lift it first; each wheel turns forward in turn.
   - `sudo python3 robot_io.py --torque-limit 0.3`: your controller. Hold it upright when it
     starts.

## Safety

- Keep a hand near it, and Ctrl-C stops the motors. Past 40° of tilt it stops by itself.
- Start with a low torque limit and raise it slowly (the motors can do 1.7 N·m).
- Lifting it does not stop it; tip it over instead.
