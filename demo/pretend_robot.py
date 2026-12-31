"""One pretend robot, for trying the operator screen without robots. operator_screen.py --pretend starts it."""
import sys
import tempfile
import types
from pathlib import Path

HERE = Path(__file__).resolve().parent
CODE = HERE.parent / "kip"
sys.path[:0] = [str(HERE), str(HERE.parent / "tests"), str(CODE)]
if sys.platform == "win32":                     # Windows has no file locks of this kind, and pretend robots need none
    sys.modules["fcntl"] = types.SimpleNamespace(LOCK_EX=0, LOCK_NB=0, flock=lambda *_: None)
import fake_motors as fake                      # noqa: E402  (first: it stands in for the hardware libraries)
import agent                                    # noqa: E402
import calibration                              # noqa: E402
import dxl_bus2                                 # noqa: E402
from calibration import Joint                   # noqa: E402
from motors import BOW, TURN                    # noqa: E402

name = sys.argv[1]
agent.socket.gethostname = lambda: name
dxl_bus2.LOCK_FILE = f"{tempfile.gettempdir()}/kip-pretend-{name}.lock"
calibration.FILE = Path(tempfile.mkdtemp()) / "calibration.json"
calibration.load.__defaults__ = calibration.save.__defaults__ = (calibration.FILE,)
calibration.save({TURN: Joint(2048, 1, -90, 90), BOW: Joint(2296, -1, 5, 96)}, name, {})
for motor in fake._connect(fake.FakeMotor(0, 4095, 2048), fake.FakeMotor(0, 4095, 2187)).values():
    motor.mem[0], motor.mem[42] = 29, 120
raise SystemExit(agent.main())
