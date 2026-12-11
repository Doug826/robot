# Notes for AI agents working in this repo

**Check command** (from the repository root, Linux, macOS or Windows):

```
pip install -r tools/check-requirements.txt
python tools/check.py
```

(Two separate lines: Windows PowerShell 5.1 does not accept `&&`.)

It must pass before any pull request. It needs no robot, ROS, microphone or API key, and never moves a motor. Review every change against `REVIEW.md`.

Layout: `pc/` is the voice loop on the Windows PC, `ros/` holds the ROS 2 Jazzy packages (built in WSL Ubuntu-24.04), `docs/sim/` the reference simulation map, `firmware/pico/` the Pico 2 MicroPython code, `pi/` the Raspberry Pi side, and `tools/` the repo check.

Rules:
- Work on a branch and open a pull request; never merge, and never push to `main` without Doug's say-so.
- Author commits as Doug (`git -c user.name="Doug" -c user.email="188716225+Doug826@users.noreply.github.com" commit ...`) with a `Co-Authored-By` line naming your model.
- Never commit keys, `.env` files, models or recordings.
- Leave `docs/sim/world.pgm` and `world.yaml` unchanged.
- Hardware changes need Doug's bench test; list it in the pull request (see `REVIEW.md`).
