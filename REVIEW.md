# Reviewing a change

Grade every change against these criteria. A change that fails any of the first three is not ready.

1. **The check passes.** From the repository root, `pip install -r tools/check-requirements.txt` and then `python tools/check.py` ends with "All N checks passed." The pull request says so. The check runs without the robot, ROS, a microphone or an API key, and takes seconds.
2. **No secrets or bulky files.** No API keys, `.env` files, passwords, Tailscale or home network details, voice models, Whisper models or recordings. `.gitignore` keeps `.env`, `models/` and `*.wav` out, and the check scans for Anthropic keys, but read the diff anyway.
3. **Nothing moves without a way to stop it.** Any code that can drive motors or servos starts with every output at zero, stops them if commands stop arriving (a watchdog timeout), limits speed and acceleration, and never bypasses the hardware e-stop, which cuts motor and servo power but not the Pi.
4. **Hardware facts are measured, not guessed.** A changed size, pin, voltage or current says where the number came from (a measurement, a datasheet or a label). Robot model values still marked `MEASURE` in `ros/robot_description/urdf/robot.urdf.xacro` stay marked until they are measured.
5. **Power stays safe.** The TalentCell DC1 and DC2 barrel outputs (12 V) never connect to the Pi, which runs only from the USB-C PD output. Fuses are sized for the load (5 A on the bench, 10 A on the robot). A wiring change comes with a diagram or wire list.
6. **Instructions say where to run them.** Every command says whether it runs in PowerShell, in WSL (Ubuntu-24.04) or on the Pi over SSH, and can be copied and pasted.
7. **Reference files are left alone.** `docs/sim/world.pgm` and `world.yaml` are the Session 5 reference map; new maps get new names.
8. **One change, explained.** The pull request covers one thing, says why, follows the existing layout (`pc/`, `ros/`, `firmware/pico/`, `pi/`, `tools/`) and adds to `tools/check.py` when it adds something the check could test.
9. **Commits are authored as Doug**, with a `Co-Authored-By` line naming any AI model that helped.

## What needs Doug's bench test

The check cannot run the hardware. Before merging, the pull request lists which of these Doug must do, and he confirms each one:

- **Pico firmware or motor code:** wheels off the ground, MDD3A output LEDs or motors respond as expected, outputs drop to zero when the Pico loses its serial link, and the e-stop cuts motor power.
- **Wiring or power:** continuity and no short between VB+ and VB- before power-up, the voltage at the driver, the e-stop breaking the circuit, and fuse ratings.
- **Robot model:** `ros2 launch robot_description display.launch.py` in WSL shows the model in RViz, the wheel sliders turn the wheels, and new sizes match a ruler.
- **Voice loop (`pc/voice_loop.py`):** run it on the PC with the microphone. It must hear the wake word, pick up a follow-up without it, stop when interrupted, and finish speaking each reply.
- **Pi or ROS networking:** the laptop and Pi still see each other's topics (the talker and listener test).
