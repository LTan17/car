# GPIO encoder in test_motor

- A: Linux GPIO 149; B: Linux GPIO 200.
- Default controller: `/dev/gpiochip0`, global base 0 (Jetson Nano main GPIO).
  Confirm the controller/base on the target board; the constructor accepts a
  different chip path and base if needed. GPIO numbers are not header pin numbers.
- 11 pulses per motor revolution, reduction 30:1: 330 pulses per wheel revolution.
- x2 counts both A edges: **660 counts per wheel revolution**.
- Position is signed displacement from the test start, using the existing
  Motor wheel diameter of 6.5 cm. One wheel revolution is about 20.420 cm.
- A leading B increments the count. Use `Encoder(149, 200, true)` if the installed
  encoder's positive direction is opposite to the vehicle's forward direction.

Build/run on the Jetson from the repository root:

```sh
cmake -S . -B build -DBUILD_TEST_TOOLS=ON
cmake --build build --target test_motor -j2
sudo ./build/tests/test_motor 5
```

The optional second argument `tune` retains the existing motor PID auto-tune.
The motor runs for 10 seconds, then stops; GPIO readings continue until Ctrl+C.
The test prints counts, position in cm, and signed wheel RPM every 100 ms.
Ctrl+C/SIGTERM or a reported encoder read failure sends a zero-speed command.

GPIO access uses the Linux character-device v1 ABI for the older Jetson kernel,
without a libgpiod dependency. Both lines must be available as GPIO inputs;
an existing sysfs export or another owner can make the request fail with EBUSY.

## Hardware verification

Start stationary. With a zero speed command, rotate the wheel exactly one turn:
expect approximately +660 or -660 counts and 20.420 cm in magnitude. Rotate back
to check return to zero. Repeat with motor drive and the normal application load.
At 333 wheel RPM, the expected A event rate is 3663 counts/second.

This userspace reader samples B after receiving each A event. Scheduling delay
can therefore produce incorrect direction, and the v1 event queue can overflow
without reporting lost events. Accuracy at maximum RPM is not guaranteed; check
against known revolutions on the actual board. For guaranteed capture under load,
use a hardware counter or a kernel quadrature driver.

Linux ABI reference:
https://www.kernel.org/doc/html/v6.11/userspace-api/gpio/gpio-lineevent-data-read.html
