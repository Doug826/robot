"""Repo check: everything that can be tested without the robot.

Run from the repository root:
    pip install -r tools/check-requirements.txt
    python tools/check.py

It needs no ROS install, no microphone, no API key and no hardware, and it
never moves a motor. It takes a few seconds. Exit code 0 means every check
passed; anything else prints what failed.

What it checks:
1. Every Python file in the repo compiles.
2. The robot model (ros/robot_description/urdf/robot.urdf.xacro) expands with
   xacro and parses as a URDF, forms one tree rooted at base_footprint, and is
   physically sensible: wheels and casters touch the floor, wheels are a
   mirrored pair spinning about y, every inertia is valid, the LiDAR sits above
   the chassis.
3. The ROS package files agree with the model (package.xml dependencies,
   CMakeLists installs urdf/ and launch/).
4. The saved simulation map (docs/sim/world.yaml + world.pgm) is complete and
   readable.
5. pc/requirements.txt is plain ASCII with pinned versions.
6. No API key or other secret is committed.
7. The Pico motor code (firmware/pico/motor.py), run on the PC with stand-in
   pins: motors start stopped, stay within the speed and acceleration limits,
   never drive both inputs of one channel at once, stop on S, on bad commands
   and when commands stop arriving (the watchdog).
"""

import importlib.util
import py_compile
import re
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
TOL = 1e-6
failures: list = []
passes = 0


def check(ok: bool, message: str) -> None:
    global passes
    if ok:
        passes += 1
    else:
        failures.append(message)


def tracked_files() -> list:
    try:
        out = subprocess.run(["git", "ls-files"], cwd=ROOT, capture_output=True,
                             text=True, check=True).stdout.split("\n")
        return [ROOT / f for f in out if f]
    except (OSError, subprocess.CalledProcessError):
        return [p for p in ROOT.rglob("*") if p.is_file() and ".git" not in p.parts]


def check_python(files: list) -> None:
    for path in files:
        if path.suffix == ".py":
            try:
                py_compile.compile(str(path), doraise=True)
                check(True, "")
            except py_compile.PyCompileError as err:
                check(False, f"Python does not compile: {path.relative_to(ROOT)}: {err.msg}")


def check_model() -> None:
    try:
        import xacro
        from urdf_parser_py.urdf import URDF, Cylinder, Sphere
    except ImportError:
        failures.append("Missing packages: run  pip install -r tools/check-requirements.txt")
        return

    xacro_file = ROOT / "ros/robot_description/urdf/robot.urdf.xacro"
    try:
        robot = URDF.from_xml_string(xacro.process_file(str(xacro_file)).toxml())
    except Exception as err:  # any xacro or URDF error is a failure
        failures.append(f"Robot model does not expand or parse: {err}")
        return
    check(True, "")

    links = {l.name: l for l in robot.links}
    joints = {j.name: j for j in robot.joints}
    children = {j.child: j for j in robot.joints}

    # One tree rooted at base_footprint, every joint pointing at real links.
    check(robot.get_root() == "base_footprint", f"Model root is {robot.get_root()}, expected base_footprint")
    for j in robot.joints:
        check(j.parent in links and j.child in links, f"Joint {j.name} refers to a missing link")
    check(len(robot.joints) == len(links) - 1, "Model is not a single tree (links and joints do not match)")
    for name in ["base_link", "chassis", "left_wheel", "right_wheel", "laser_frame", "arm_mount"]:
        check(name in links, f"Model is missing link {name}")
    if failures:
        return

    def height(link: str) -> float:
        """z of a link's origin above base_footprint (the floor), summing joint offsets."""
        z = 0.0
        while link in children:
            j = children[link]
            check(not any(abs(a) > TOL for a in j.origin.rpy[:2]) or link.endswith("wheel"),
                  f"Joint {j.name} is tilted; height check assumes level joints")
            z += j.origin.xyz[2]
            link = j.parent
        return z

    def shape(link: str):
        geo = links[link].collision.geometry if links[link].collision else links[link].visual.geometry
        return geo

    # Wheels: continuous, spin about y, mirrored left/right, touch the floor.
    lw, rw = joints.get("left_wheel_joint"), joints.get("right_wheel_joint")
    check(lw is not None and rw is not None, "Missing left_wheel_joint or right_wheel_joint")
    if lw and rw:
        for j in (lw, rw):
            check(j.type == "continuous", f"{j.name} should be continuous, is {j.type}")
            check(j.axis is not None and [round(a, 6) for a in j.axis] == [0, 1, 0],
                  f"{j.name} should spin about y (axis 0 1 0), is {j.axis}")
        check(lw.origin.xyz[1] > 0 > rw.origin.xyz[1], "Left wheel must be at +y and right wheel at -y")
        check(abs(lw.origin.xyz[1] + rw.origin.xyz[1]) < TOL, "Wheels are not mirrored about the centre line")
        check(abs(lw.origin.xyz[0] - rw.origin.xyz[0]) < TOL, "Wheels are not on the same axle line")
        for wheel in ("left_wheel", "right_wheel"):
            geo = shape(wheel)
            if isinstance(geo, Cylinder):
                bottom = height(wheel) - geo.radius
                check(abs(bottom) < 1e-4, f"{wheel} does not touch the floor (bottom at {bottom * 1000:.1f} mm)")
            else:
                failures.append(f"{wheel} should be a cylinder")

    # Casters: spheres resting on the floor.
    for caster in [n for n in links if "caster" in n]:
        geo = shape(caster)
        if isinstance(geo, Sphere):
            bottom = height(caster) - geo.radius
            check(abs(bottom) < 1e-4, f"{caster} does not touch the floor (bottom at {bottom * 1000:.1f} mm)")

    # LiDAR above everything on the chassis.
    check(height("laser_frame") > height("chassis"), "laser_frame is not above the chassis")

    # Every inertia is physically possible: positive mass, positive principal
    # moments, and each moment no bigger than the sum of the other two.
    for link in robot.links:
        if link.inertial is None:
            continue
        i = link.inertial.inertia
        check(link.inertial.mass > 0, f"{link.name} has mass {link.inertial.mass}")
        d = (i.ixx, i.iyy, i.izz)
        check(all(x > 0 for x in d), f"{link.name} has a non-positive moment of inertia {d}")
        check(d[0] <= d[1] + d[2] + TOL and d[1] <= d[0] + d[2] + TOL and d[2] <= d[0] + d[1] + TOL,
              f"{link.name} inertia breaks the triangle inequality {d}")


def check_package() -> None:
    pkg = ROOT / "ros/robot_description"
    tree = ET.parse(pkg / "package.xml").getroot()
    check(tree.findtext("name") == "robot_description", "package.xml name is not robot_description")
    deps = {e.text for e in tree.iter() if e.tag.endswith("depend")}
    for dep in ["xacro", "robot_state_publisher"]:
        check(dep in deps, f"package.xml is missing a dependency on {dep}")
    cmake = (pkg / "CMakeLists.txt").read_text()
    for folder in ["urdf", "launch"]:
        check(re.search(rf"install\s*\(\s*DIRECTORY[^)]*\b{folder}\b", cmake) is not None,
              f"CMakeLists.txt does not install {folder}/")
    launch = (pkg / "launch/display.launch.py").read_text()
    check("robot.urdf.xacro" in launch, "display.launch.py does not load robot.urdf.xacro")


def check_map() -> None:
    yaml_path = ROOT / "docs/sim/world.yaml"
    fields = dict(re.findall(r"^(\w+):\s*(.+?)\s*$", yaml_path.read_text(), re.M))
    for key in ["image", "resolution", "origin", "occupied_thresh", "free_thresh"]:
        check(key in fields, f"world.yaml is missing {key}")
    if "image" not in fields:
        return
    pgm = yaml_path.parent / fields["image"]
    check(pgm.exists(), f"Map image {fields['image']} is missing")
    if pgm.exists():
        data = pgm.read_bytes()
        header = re.match(rb"P5\s+(?:#[^\n]*\n\s*)*(\d+)\s+(\d+)\s+(\d+)\s", data)
        check(header is not None, "world.pgm is not a binary PGM (P5)")
        if header:
            w, h, maxval = (int(x) for x in header.groups())
            check(len(data) - header.end() == w * h, "world.pgm pixel data is the wrong size")
            check(maxval == 255, f"world.pgm max value is {maxval}, expected 255")
    try:
        res = float(fields.get("resolution", "0"))
        occ, free = float(fields.get("occupied_thresh", "0")), float(fields.get("free_thresh", "1"))
        check(res > 0, "Map resolution must be positive")
        check(0 < free < occ < 1, "Map thresholds must satisfy 0 < free_thresh < occupied_thresh < 1")
    except ValueError:
        failures.append("world.yaml has a non-numeric resolution or threshold")


def check_requirements() -> None:
    raw = (ROOT / "pc/requirements.txt").read_bytes()
    try:
        text = raw.decode("ascii")
    except UnicodeDecodeError:
        failures.append("pc/requirements.txt is not plain ASCII (re-save it as ASCII)")
        return
    for line in text.splitlines():
        line = line.strip()
        if line and not line.startswith("#"):
            check(re.match(r"^[A-Za-z0-9_.\-\[\]]+==[\w.\-+]+$", line) is not None,
                  f"Unpinned or malformed requirement: {line}")


def check_secrets(files: list) -> None:
    pattern = re.compile(rb"sk-ant-[A-Za-z0-9_\-]{10,}|ANTHROPIC_API_KEY\s*=\s*['\"][^'\"]+")
    for path in files:
        if path.name == ".env":
            failures.append(f"A .env file is committed: {path.relative_to(ROOT)}")
        try:
            if path.stat().st_size < 5_000_000 and pattern.search(path.read_bytes()):
                failures.append(f"Possible API key in {path.relative_to(ROOT)}")
        except OSError:
            pass


class _FakePWM:
    def __init__(self, pin):
        self.pin = pin
        self.duty = None
        self.hz = None

    def freq(self, hz):
        self.hz = hz

    def duty_u16(self, duty):
        assert isinstance(duty, int) and 0 <= duty <= 65535, duty
        self.duty = duty


class _FakePin:
    OUT = 1

    def __init__(self, n, mode=None, value=None):
        self.n = n
        self.level = value


def check_firmware() -> None:
    spec = importlib.util.spec_from_file_location("pico_motor", ROOT / "firmware/pico/motor.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    mod.Pin, mod.PWM = _FakePin, _FakePWM
    check(0 < mod.MAX_SPEED <= 1 and mod.ACCEL_PER_S > 0 and 0 < mod.WATCHDOG_S <= 1,
          "firmware limits out of range (MAX_SPEED, ACCEL_PER_S, WATCHDOG_S)")

    motors = [mod.Motor(2, 3), mod.Motor(4, 5)]
    pwms = [p for m in motors for p in (m.a, m.b)]
    check([p.pin.level for p in pwms] == [0, 0, 0, 0], "motor pins do not start low")
    drive = mod.Drive(motors)
    duties = lambda: [p.duty for p in pwms]
    check(duties() == [0, 0, 0, 0], "motors do not start stopped")
    full = mod.FULL_DUTY

    problems = set()

    def run(seconds, now, dt=0.02, cmd=None):
        """Advance time, optionally resending cmd each step like the Pi would."""
        prev = list(drive.speed)
        for _ in range(int(round(seconds / dt))):
            now += dt
            if cmd:
                drive.command(cmd, now)
            drive.update(now, dt)
            for m in motors:
                if m.a.duty and m.b.duty:
                    problems.add("both inputs of one channel driven at once")
                if max(m.a.duty, m.b.duty) > mod.MAX_SPEED * full + 1:
                    problems.add("duty above MAX_SPEED")
            for p, s in zip(prev, drive.speed):
                if abs(s) > abs(p) and abs(s - p) > mod.ACCEL_PER_S * dt + 1e-9:
                    problems.add("speed rose faster than ACCEL_PER_S")
            prev = list(drive.speed)
        return now

    now = run(1.0, 0.0)
    check(duties() == [0, 0, 0, 0], "motors moved with no command")
    check(drive.command("M 30 -30", now) == "OK", "M command refused")
    now = run(1.0, now, cmd="M 30 -30")
    d = int(0.3 * full + 0.5)
    check(duties() == [d, 0, 0, d], f"M 30 -30 gave duties {duties()}")
    now = run(1.0, now, cmd="M 100 -100")
    m = int(mod.MAX_SPEED * full + 0.5)
    check(duties() == [m, 0, 0, m], "M 100 -100 not held to MAX_SPEED")
    drive.command("M -40 40", now)  # reversing cuts the power first
    now += 0.02
    drive.update(now, 0.02)
    check(all(abs(x) <= mod.ACCEL_PER_S * 0.02 + 1e-9 for x in drive.speed),
          "reversing did not cut the power first")
    now = run(1.0, now, cmd="M -40 40")
    d = int(0.4 * full + 0.5)
    check(duties() == [0, d, d, 0], f"M -40 40 gave duties {duties()}")
    now = run(mod.WATCHDOG_S + 0.1, now)  # commands stop arriving
    check(duties() == [0, 0, 0, 0], "watchdog did not stop the motors")
    now = run(1.0, now, cmd="M 20 20")
    drive.command("S", now)
    drive.update(now + 0.02, 0.02)
    check(duties() == [0, 0, 0, 0], "S did not stop the motors")
    for bad in ["M nan 0", "M inf 0", "M 10", "M a b", "X", "M 1 2 3"]:
        check(drive.command(bad, now).startswith("ERR"), f"bad command accepted: {bad}")
    now = run(1.0, now)
    check(duties() == [0, 0, 0, 0], "a bad command moved the motors")
    for problem in sorted(problems):
        failures.append(problem)
    check(not problems, "")


def main() -> int:
    files = tracked_files()
    for name, step in [("Python compiles", lambda: check_python(files)),
                       ("Robot model", check_model),
                       ("ROS package files", check_package),
                       ("Simulation map", check_map),
                       ("PC requirements", check_requirements),
                       ("No secrets", lambda: check_secrets(files)),
                       ("Pico motor code", check_firmware)]:
        before = len(failures)
        try:
            step()
        except Exception as err:  # a crashing check is a failed check
            failures.append(f"{name}: check crashed: {err!r}")
        print(f"{'ok  ' if len(failures) == before else 'FAIL'}  {name}")
    print()
    if failures:
        print(f"{len(failures)} problem(s):")
        for f in failures:
            print(f"  - {f}")
        return 1
    print(f"All {passes} checks passed.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
