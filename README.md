# KIP swarm

Runs three KIP robots live from one operator screen in a browser. The operator chooses what the robots do
(stay still, breathe, scan, look at each other, glance or nod at the person) and how they do it together
(in sync, in a wave, or independently), and can change the size, speed and timing while they move.

## Try it without robots

You need Python 3.9 or newer, and nothing else to install.

```
git clone https://github.com/Sokol1001/kip-swarm.git
cd kip-swarm
python3 operator_screen.py --pretend
```

On Windows, open a terminal in the folder and run `start_windows.bat --pretend`.

## Run the real robots

**These robots move.** Keep people and objects clear, and keep a hand near the 12 V plug the first time.

```
python3 operator_screen.py
```

It asks for each robot's password, sends the robot its code over SSH, and opens the page. Nothing moves until you
press Start. `--only kip3o` connects one robot; `--address kip1o=192.168.1.20` helps when a name isn't found.
The robots' login names are at the top of `operator_screen.py`; change them to match yours.

To stop: the red button, Esc on the page, or Enter in the terminal. A robot also stops about two seconds after it
stops hearing the computer.

A new robot needs `kip/setup/setup.sh` once, then `check_motors.py`, `measure_limits.py` and `small_move.py`, in that
order. The files in `calibrations/` belong to our particular robots; don't use them on others.

## What is where

| Path | What it is |
| --- | --- |
| `operator_screen.py`, `page.html` | The operator screen, on your computer |
| `kip/` | The code that runs on each robot |
| `calibrations/` | Corrected limits of kip1o and kip2o |
| `demo/` | The pretend robots |
| `tests/` | Tests with simulated motors: `python3 tests/test_live.py`, and the others the same way |

The screen is tested with simulated motors on Linux. It has not been tested on Windows yet.

## Credits

- `kip/dxl_bus.py`, `kip/motors.py`, `kip/spring.py` and most of `tests/fake_motors.py` come from
  [RoyTennenbaum/kip](https://github.com/RoyTennenbaum/kip), and `kip/dxl_bus2.py` follows the same design.
- The behaviours are adapted from Ofir Sadka's
  [simulation](https://peripheral-motion-kip-3d.copperthyme35.chatgpt.site/).
