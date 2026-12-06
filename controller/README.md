# controller: ESP32-S3 arm firmware

One PlatformIO project for the 4-DOF arm with a gripper: running permit, joystick manual mode, gripper, the arm HTTP interface (4.2, 4.3, 4.5 to 4.8) and the status / alarm reports (2.1, 2.2).

| Environment | What it builds |
| --- | --- |
| `arm` | The firmware: state machine (STOP / IDLE / MANUAL), recovery on permit = 1, ultrasonic obstacle stop (4.8), joystick manual mode, gripper, engineering parameters on the serial HMI |
| `native` | PC unit tests for the kinematics and the joint interpolator |

## Project layout

```
controller/
├── platformio.ini
├── include/              Values you tune (no logic)
│   ├── BoardPins.h         GPIO pins
│   ├── NetConfig.example.h Wi-Fi / SCADA defaults (copy to NetConfig.h, git-ignored)
│   ├── SafetyIoConfig.h    obstacle thresholds, joystick
│   └── AppConfig.h         gripper range and speed, default baud rate
├── lib/
│   └── ArmKinematics/    Plain C++, unit-tested on the PC
│       ├── ArmConfig.h     link lengths, joint limits, servo mapping, home pose
│       ├── ToolHead.h      TCP offsets
│       └── ArmKinematics, JointInterpolator
├── src/
│   ├── main.cpp          Wires everything together; GRIP / PRM commands, INFO
│   ├── motion/           ArmDriver (servo output), ArmMachine (permit, modes), Recovery
│   ├── devices/          Gripper, Joystick, ObstacleMonitor
│   ├── network/          ControllerApi (/controller/...), ScadaClient (/scada/...), NetApply, AppNet
│   ├── settings/         Settings (network, in flash), EngParams (engineering parameters, in flash)
│   └── console/          SerialConsole (ArmTest commands), HmiCommands (INFO / J / SET ...)
├── test/                 test_kinematics (native), calib_* (standalone sketches)
└── tools/                serial_hmi, http_hmi (PC panels)
```

Every `src/` folder is on the include path (`platformio.ini`), so headers are included by name.

## State machine

| Mode | Status (2.1) | Allowed | Entered | Left |
| --- | --- | --- | --- | --- |
| **STOP** | `stop` | Nothing moves; servos hold, the gripper keeps its state. Serial engineering parameters and network settings | Power-up (the permit is never stored); permit 1 -> 0; the obstacle alarm (forces permit = 0) | permit = 1 -> recovery: open the gripper, move home -> IDLE. While the obstacle alarm is active, permit = 1 is refused (stays 0) |
| **IDLE** | `idle` | HTTP motion 4.2, 4.3; serial jogs, `GRIP`, engineering parameters | Recovery done | Long press of the joystick button -> MANUAL; permit = 0 or the obstacle alarm -> STOP |
| **MANUAL** | `manual` | Joystick moves the TCP in X-Y (Z held); a short click opens / closes the gripper. The obstacle alarm freezes the arm and blocks joystick moves until it clears; the mode stays MANUAL | Long press (1 s) of the joystick button, from any mode. Clears the permit | Long press again -> STOP |

The serial `STOP` is a STOP (permit = 0) while the recovery runs, otherwise it only stops a jog. The wrist turns toward the direction of each horizontal move (the ultrasonic sensor is on the front of the gripper).

## Build and test

```
pio run -e arm
pio test -e native
```

`pio test -e native` needs a host `g++` on the PATH. On Windows without one, PlatformIO's own package works:

```
pio pkg install -g -t platformio/toolchain-gccmingw32
```

then add `%USERPROFILE%\.platformio\packages\toolchain-gccmingw32\bin` to the PATH.

## Configuration

| What | Where |
| --- | --- |
| Wi-Fi name and password, SCADA receiver address and report paths | At run time with the serial panel (below), stored in the ESP32's flash and applied at once. `include/NetConfig.h` holds the defaults used until something is stored |
| Static IP, HTTP port, and the defaults above | `include/NetConfig.h`. Copy it from `include/NetConfig.example.h`. It is git-ignored |
| Pins (servos, joystick, ultrasonic, gripper servo on GPIO 18) | `include/BoardPins.h` |
| Link lengths, joint limits, servo mapping, speeds, home pose | `lib/ArmKinematics/ArmConfig.h` |
| Tool TCP offsets | `lib/ArmKinematics/ToolHead.h` |
| Obstacle thresholds, joystick | `include/SafetyIoConfig.h` |
| Gripper speed and mechanical range | `include/AppConfig.h` |
| Engineering parameters: gripper open / closed angles, joint soft limits, home pose, serial baud rate | Serial HMI (`PRM ...`), stored in flash. Defaults in `AppConfig.h` and `ArmConfig.h` |

Not measured yet, still at the proposed defaults: wrist servo direction, offset and limits, the ultrasonic tool offset, obstacle thresholds, joint speeds.

## GPIO wiring

Numbers are ESP32-S3 GPIO numbers, as in `include/BoardPins.h`. Nothing here has been checked on hardware yet.

| GPIO | Connects to | Notes |
| --- | --- | --- |
| 1 | Joystick VRX | ADC1_CH0. Joystick powered from 3.3 V |
| 2 | Joystick VRY | ADC1_CH1. Joystick powered from 3.3 V |
| 42 | Joystick SW button | Internal pull-up. Pressed = LOW |
| 11 | Base servo signal |  |
| 12 | Shoulder servo signal |  |
| 13 | Elbow servo signal |  |
| 14 | Wrist servo signal |  |
| 15 | Ultrasonic TRIG |  |
| 16 | Ultrasonic ECHO | Through a voltage divider, 5 V down to 3.3 V |
| 18 | Gripper servo signal | Servo powered from the 5 V servo supply |

Power and ground:

- **Servos** (GPIO 11 to 14 and 18): use a separate 5 V supply, and join its GND to the ESP32 GND. Do not power them from the board.
- **Joystick**: 3.3 V.
- **Ultrasonic sensor**: the firmware does not say what VCC to use. Check the module's datasheet.

Do not use these pins for anything else: GPIO 0, 3, 45, 46 (boot strapping), 19, 20 (USB), 43, 44 (UART0), 26 to 32 (flash/PSRAM on every module), and 33 to 37 (flash/PSRAM on octal modules such as N8R8 and N16R8).

## Status

Everything below has been verified **by build and PC unit tests only**. Nothing has run on an ESP32-S3 or on the arm yet.

| Part | State |
| --- | --- |
| FK, IK, limits, interpolation (`ArmKinematics`) | Done, 31 unit tests |
| Servo output, 50 Hz motion task, stop (`ArmDriver`) | Written, builds |
| Permit, status, manual mode, result rules (`ArmMachine`) | Written, builds |
| Serial console compatible with the ArmTest 3D GUI | Written, builds |
| Wi-Fi and `/controller/...` endpoints 4.2, 4.3, 4.5, 4.6, 4.7 | Written, builds |
| `/scada/report-current-status`, `/scada/report-alarm` queue | Written, builds |
| Obstacle monitor, joystick, endpoint 4.8 | Written, builds |
| Gripper servo (`Gripper`, 90 deg open, 180 deg closed, speed-limited), serial `GRIP` command, Gripper card in the serial panel. TCP = fingertip centre of the closed gripper, 85 mm below the wrist point (`ToolHead.h`) | Written, builds |
| State machine, recovery after permit = 1 (`ArmMachine`, `Recovery`) | Written, builds |
| Engineering parameters in flash (`EngParams`, `PRM` command, Mechanics card) | Written, builds |
| Joystick long press (manual mode) / short click (gripper) | Written, builds |

## Serial console

115200 baud. The texts the ArmTest GUI parses (`[Nano OK]`, `[Nano IK FAIL]`, `#OK:b,s,e`, the `STATUS` block) are unchanged.

`XYZ x y z`, `G x y z`, `HOME`, `STATUS`, `BOUNDS`, `STOP`, `PERMIT 0|1`, `STEP n`, `B|S|E|W <servo angle>`, `B+ B- S+ S- E+ E- W+ W-`, `HELP`.

Differences from ArmTest: motion is interpolated, so `STATUS` shows the commanded target. `INVBASE`, `PIN`, `TEST` and `RAW` are gone (these are compile-time settings now).

## Calibration sketches

`test/calib_*` are three standalone sketches for checking hardware. They use nothing from `lib/` and no external library, only constants at the top of each file and serial output of the raw and the processed values.

| Environment | What it does |
| --- | --- |
| `calib_joystick` | Prints raw ADC counts, calibrated millivolts, the normalised value and the value after deadband for both axes, plus the SW button |
| `calib_ultrasonic` | Prints the echo time, the raw distance, the corrected distance (`SCALE`, `OFFSET_MM`) and the median |
| `calib_servo` | Drives the four servo pins with raw LEDC PWM (no ESP32Servo). Serial commands: `u <n> <us>`, `a <n> <deg>`, `s <n>` sweep, `x <n>` off, `p` print (`n` = 1 to 4, 0 = all) |

```
pio run -e calib_servo -t upload
pio device monitor
```

The constants found this way are not copied into the firmware automatically: put them into `include/SafetyIoConfig.h`, `lib/ArmKinematics/ArmConfig.h` and `ArmHardware` (pulse range) by hand.

## Serial panel

`tools/serial_hmi/` is a small browser panel (Chrome or Edge, Web Serial) based on the ArmTest GUI, without the 3D view. It has three columns:

| Column | Cards |
| --- | --- |
| **Monitor** (read only) | Machine: mode, status, permit, motion, control, active alarms. Arm position: TCP and joint angles. Sensors: obstacle distance, joystick |
| **Operate** (commands) | Run: permit on / off, Stop. Jog: TCP XYZ, home, joint jog. Gripper: open / close / angle for commissioning |
| **Configure** (stored in flash, applied at once) | Communication: Wi-Fi, SCADA receiver (host, port, report paths), serial baud rate. Mechanics: gripper angles, joint soft limits, home pose |

Below 1250 px the Configure column moves under the other two.

```
python tools/serial_hmi/run_hmi.py          (or double-click run_hmi.bat)
python tools/serial_hmi/run_hmi.py --demo   simulated data, no board needed
```

Plug the board in through its UART USB port and close any other serial monitor first. The panel uses these extra console commands (`src/console/HmiCommands.cpp`):

| Command | Effect |
| --- | --- |
| `INFO` | One line `#INFO:{json}` with the live state. The panel polls it twice a second |
| `J <joint> <angle>` | Jog joint 1 to 4 to a physical angle |
| `SET SSID\|PASS\|GWHOST\|GWPORT <value>` | Store a network setting and apply it at once (`src/network/NetApply.cpp`): the SCADA receiver switches over 0.3 s after the last change, Wi-Fi reconnects 1.5 s after the last change. The value is the rest of the line. Only in IDLE or STOP |
| `SET STPATH\|ALPATH <path>` | Store the path of the status (2.1) or alarm (2.2) report on the SCADA receiver, for example `/system/webdev/SortingDemo/report_status`. Starts with `/`, at most 100 characters, no spaces. Without a path, the stored one is forgotten and the `NetConfig.h` default is used |
| `GRIP OPEN\|CLOSE\|OFF\|<angle>` | IDLE only: open, close (engineering parameter angles), servo angle 90 to 180 (clamped), or switch the PWM off so the servo goes limp. Answers `#GR:OK` / `#GR:ERR`. `INFO` has a `gripper` object (state, angle, target, range, TCP Z offset) |
| `PRM GRIP <open> <closed>` | Gripper servo angles, within the mechanical range (90 to 180) |
| `PRM LIMIT <joint> <min> <max>` | Joint soft limits in physical degrees. Must map to servo 0 to 180 and keep the home pose inside |
| `PRM HOME <q1> <q2> <q3> <q4>` / `PRM HOME HERE` | Home pose in physical degrees, or the current pose |
| `PRM BAUD <rate>` | Serial baud rate, from the next boot (reconnect the panel at that rate). The only parameter that needs a reboot |
| `PRM DEFAULT` | Forget every stored engineering parameter and apply the defaults at once (the baud rate after a reboot) |
| `FACTORY` | Forget the stored network settings and apply the `NetConfig.h` defaults at once |
| `REBOOT` | Restart (needed only for `PRM BAUD`) |

The Wi-Fi password is stored in the ESP32's flash unencrypted and is never printed back.

The **SCADA receiver** section sets the host, port and report paths, so the board can report to a different receiver (an Ignition WebDev project, the HTTP panel, ...) without a rebuild or a reboot. It shows the full URLs. **Default paths** forgets the stored paths. After a change the queued reports go to the new receiver, and the current status and the active alarms are sent to it again. Reports are retried until the receiver accepts them, so a wrong path holds up the later reports until the path is fixed.

Everything on the Configure column is applied at once except the serial baud rate (`PRM BAUD`), which needs **Reboot board**; the rate next to **Connect serial** must then match it (default 115200). Static IP and the HTTP port are compile-time (`NetConfig.h`).

## HTTP panel

`tools/http_hmi/` tests the board over Wi-Fi, without the gateway or Ignition. It is one Python script (standard library only) that serves a browser panel and does two jobs:

- **Receives the `/scada/...` reports** (2.1 status, 2.2 alarm) in place of the gateway, with the same validation (HTTP 400 and `{"error": ...}` for a bad body). The panel shows the current status and the active alarms, and logs every report.
- **Forwards the panel's `/controller/...` calls** to the ESP32, so the browser needs nothing from the board. It polls position, joint angles and obstacle distance, and offers permit, set arm position, set joint position and a raw request box with the full answer and round trip time.

```
python tools/http_hmi/run_http_hmi.py --esp32 http://192.168.1.50   (or double-click run_http_hmi.bat)
```

| Option | Default | Meaning |
| --- | --- | --- |
| `--esp32` | `http://192.168.1.50` | ESP32 base URL. Can also be changed in the panel |
| `--port` | `8080` | Port of the panel and of the `/scada` reports. Same as the gateway, so the board's settings need not change, but the gateway must not run at the same time |
| `--host` | `0.0.0.0` | Listen address. Must be reachable from the ESP32 |
| `--no-browser`, `--verbose` | | Do not open the browser; log every HTTP request |

At start it prints this PC's IP addresses. Set the board's gateway host to one of them, the gateway port to `--port` and the report paths to `/scada/report-current-status`, `/scada/report-alarm` (with the serial panel, or `NET_SCADA_HOST` / `NET_SCADA_PORT` / `NET_SCADA_STATUS_PATH` / `NET_SCADA_ALARM_PATH`), and allow the port through the Windows firewall (see `ignition_bridge/README.md`). Motion commands wait up to 30 s for the answer; send a second one while the first runs to see `rejected`.

Without a board, run it against the gateway's stub ESP32:

```
ignition_bridge\.venv\Scripts\arm-gateway-stub --port 8081 --gateway-url http://127.0.0.1:8080
python tools/http_hmi/run_http_hmi.py --esp32 http://127.0.0.1:8081
```

The forwarding endpoint only accepts `/controller/...` paths, but anyone on the network who can reach the port can use it to move the arm. Use it on the lab network only.

## Assumptions made where the specification and the guide are silent

Raise these for team review.

1. A command that is both blocked (machine not in IDLE, or another command running) and invalid is answered `"rejected"`: the machine state is checked first.
2. A `joint_number` outside 1 to 4 is answered `"invalid"`.
3. Malformed JSON, or a missing or wrongly typed field, is answered with HTTP 400 and `{"error": "..."}`. An unknown path gives 404. An empty body counts as `{}`.
4. If the HTTP client disconnects during a motion, the motion carries on and its result is dropped. Until it ends, other motion commands are `"rejected"`.
5. While the obstacle alarm is active, `set-arm-position` and `set-joint-position` for joints 1 to 3 are `"rejected"` even after a new running permit. Joint 4 (wrist) is still accepted, so the sensor can be turned away to clear the alarm. This mirrors the manual-mode rule.
6. On an obstacle stop, `report-current-status` with `"stop"` is sent even if the machine was already in `"stop"`.
7. Wrist during an XYZ move: the wrist turns to `heading - yaw`, clamped to its limits, and joints 1 to 3 wait until it is within 10 degrees. A purely vertical move leaves the wrist alone. In manual mode the TCP likewise waits until the wrist is within 15 degrees of the stick direction.
8. Serial jogs and `GRIP` work in IDLE only (use `PERMIT 1` on the console without the HMI). They are refused while a command is running and, for joints 1 to 3, while the obstacle alarm is active.
9. XYZ moves are interpolated in joint space, so the TCP path between two points is not a straight line.
10. Positions and angles are returned rounded to 0.1.
11. The servo pulse range is 544 to 2400 microseconds for 0 to 180 degrees, the Arduino Nano `Servo` default that the ArmTest calibration was done with.
12. The obstacle distance is the median of five readings at 20 Hz, so the alarm reacts after about 150 ms.
13. The joystick centre is read at power-up, so the stick must be released then.
14. During the recovery after permit = 1 (gripper opens, arm moves home) the status stays `"stop"` and HTTP motion is `"rejected"`; `"idle"` is reported once the arm is home. A permit = 1 refused because of an active obstacle alarm sends `"stop"` again. If the move home is refused, the machine goes back to STOP.
15. The obstacle alarm clears itself (distance back above the clear threshold). In MANUAL the alarm freezes the arm and the joystick cannot move the TCP until the alarm clears; the mode stays MANUAL.
16. Engineering parameters and network settings (`PRM`, `SET`, `FACTORY`) are refused outside IDLE and STOP.

## Trying it without the gateway

```
curl -X POST http://<esp32-ip>/controller/set-running-permit -H "Content-Type: application/json" -d "{\"permit\":true}"
curl -X POST http://<esp32-ip>/controller/set-arm-position -H "Content-Type: application/json" -d "{\"x\":180,\"y\":40,\"z\":50}"
curl -X POST http://<esp32-ip>/controller/get-current-joint-position -d "{}"
```

The status and alarm reports go to `http://<gateway host>:<gateway port><path>`, set with the serial panel (defaults: `NET_SCADA_HOST`, `NET_SCADA_PORT`, `NET_SCADA_STATUS_PATH`, `NET_SCADA_ALARM_PATH`). Without the gateway, the HTTP panel above receives and shows them.
