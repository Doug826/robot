# Home robot

I am building a home robot, starting with a voice loop on my PC.
The voice loop is hands-free: say "Robert" or "Hey Robert" and a question, and it transcribes your speech with Whisper, sends it to Claude and speaks the reply sentence by sentence with Piper, a local neural voice.
It notices when you stop talking, takes follow-up questions for 15 seconds without the wake word, and stops if you say "Robert" or "stop" while it is talking.
From the repository root, install the dependencies with `pip install -r pc/requirements.txt`, set `ANTHROPIC_API_KEY`, then run `python pc/voice_loop.py`; Ctrl+C quits.
The first run downloads the speech model and the voice.
I have also got a TurtleBot3 simulation map and Nav2 working; the saved map is in `docs/sim/`.
A first robot model (URDF) is in `ros/robot_description`, and `python tools/check.py` checks everything that can be tested without the robot (see `REVIEW.md`).
The Pico 2 motor firmware is in `firmware/pico` (see its README for wiring and the bench test).

Next I plan to connect the voice loop to the robot's movement and extend the hardware build.
