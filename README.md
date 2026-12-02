# BalanceBot simulator

A MuJoCo model of BalanceBot (two-wheeled balancing robot: Raspberry Pi 4, mjbots pi3hat, two
moteus r4.11 with mj5208 motors) and the code to talk to the real one. There is no controller
here: writing it is the job.

```
pip install -r requirements.txt
python3 robot_io.py --sim              # runs controller() against the model (it falls over until you write one)
mjpython robot_io.py --sim --view      # with a 3D view (on Windows/Linux: python3)
```

- `robot_io.py`: reads the sensors and drives the wheels, on the robot or in the simulator. Write your controller in `controller()`.
- `bbsim.py`: the simulator (physics and sensors only).
- `BalanceBot_Getting_Started.md`: where to start, in the simulator and on the robot.
- `ROBOT.md`: everything about the robot you need: frames, signs, IMU, masses, limits, safety, how to connect.
- `robot.json`: this robot's wiring and IMU calibration.
- `model/`: the MuJoCo model, built from the CAD.

On the robot: `sudo python3 robot_io.py --read` prints the sensors with the motors off.
