# Home robot

I am building a home robot, starting with a voice loop on my PC.
Phase 1 records speech, transcribes it with Whisper, sends the text to Claude and speaks the reply through the PC.
It also accepts typed messages and keeps a short conversation history.
From the repository root, install the dependencies with `pip install -r pc/requirements.txt`, set `ANTHROPIC_API_KEY`, then run `python pc/voice_loop.py`.
Press Enter to start recording and Enter again to stop, or type a message; `quit` exits.
The first run downloads the speech model.
I have also got a TurtleBot3 simulation map and Nav2 working; the saved map is in `docs/sim/`.
Next I plan to connect the voice loop to the robot's movement and extend the hardware build.
