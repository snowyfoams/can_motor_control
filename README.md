# can_motor_control

Python control for **LK Motor** brushless servos over a CAN bus (SocketCAN),
using the [`python-can`](https://python-can.readthedocs.io/) library.

## Files

| File | Purpose |
|------|---------|
| `motor_library.py` | `LKMotor` class — wraps the LK Motor CAN protocol (status reads, position/speed/torque control, encoder, lifecycle). |
| `config.py` | System parameters: direction signs, unit-conversion gains, test angles. |
| `main.py` | Single-motor test: homes a motor, then loops between two positions and logs feedback. |
| `demo_motors.py` | Demo: moves motors id 1 and 2 to a target, one after another. |
| `mac_can.py` | macOS libusb workaround so the `gs_usb` adapter opens without `sudo`. |
| `can_smoke.py` | Health check: pings motors and prints temp/voltage/error (`python3 can_smoke.py 1 2`). |
| `log/` | CSV-style feedback logs (`Test_log_<timestamp>.txt`). |

## Requirements

```bash
# Linux
pip install python-can numpy

# macOS (CANable / gs_usb adapter)
brew install libusb
pip install python-can numpy gs_usb pyusb
```

A USB-CAN adapter. This setup uses a **CANable / candleLight `gs_usb`** device:
on Linux the kernel exposes it as `can0`; on macOS it is driven in userspace via
libusb (see the macOS section below).

> **Open the bus once, share it.** A `gs_usb` adapter can only be opened a single
> time, so scripts open one bus with `open_bus()` and pass it to every motor as
> `LKMotor(motor_id=.., bus=bus)`, then call `bus.shutdown()` once at the end.

## macOS (CANable / gs_usb)

There is **no SocketCAN on macOS** — `motor_library.open_bus()` automatically uses
the userspace `gs_usb` backend instead. Just plug in the adapter and run; **no
`sudo` and no `ip link` needed** (`mac_can.py` skips the root-only kernel-driver
detach so libusb can seize the interface).

```bash
python3 can_smoke.py          # confirm both motors answer
python3 demo_motors.py
```

Notes:
- Each script opens the bus **once per process**. Don't open/close/reopen the bus
  within one process — `gs_usb`'s USB reset re-enumerates the adapter, which only
  settles cleanly across process restarts.
- If the adapter ever gets wedged (e.g. `Errno 84 Overflow`, `Pipe error`, or a
  segfault after a crash), **unplug it, wait a few seconds, and replug** to reset
  it, then rerun.

## Bringing up the CAN interface (Linux only)

> On macOS skip this section — see **macOS (CANable / gs_usb)** above; there is
> nothing to bring up.

The CAN interface must be **up** before running any script. For SocketCAN the
bitrate is set at the link level (the `bitrate=` argument in Python is ignored),
so it must match the motors — **1 Mbit/s** here.

Bring `can0` up (run once after each plug-in / reboot):

```bash
sudo ip link set can0 up type can bitrate 1000000
```

Verify it is up (state should be `ERROR-ACTIVE`, not `STOPPED`):

```bash
ip -details link show can0
```

To change the bitrate, bring it down first, then back up:

```bash
sudo ip link set can0 down
sudo ip link set can0 up type can bitrate 1000000
```

> **Tip:** to bring `can0` up automatically when the adapter is plugged in,
> add a udev rule at `/etc/udev/rules.d/90-can0.rules`:
> ```
> SUBSYSTEM=="net", ACTION=="add", KERNEL=="can0", RUN+="/sbin/ip link set can0 up type can bitrate 1000000"
> ```
> then `sudo udevadm control --reload`.

## Running

```bash
# Two-motor sequential demo (ids 1 and 2)
python3 demo_motors.py

# Single-motor position test (logs to log/)
python3 main.py
```

Stop with `Ctrl-C` — the scripts release the motors and shut down the bus on exit.

## Troubleshooting

- **`CanOperationError: Failed to transmit: Network is down [Error Code 100]`**
  The interface is down — run the `ip link set can0 up ...` command above.
- **`SocketcanBus was not properly shut down`**
  Harmless warning printed when a script crashes before its cleanup runs;
  goes away once the interface is up and the script exits normally.
