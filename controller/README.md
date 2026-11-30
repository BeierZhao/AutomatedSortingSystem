# controller: ESP32-S3 arm firmware

One PlatformIO project for both projects described in
[docs/development_guide.md](../docs/development_guide.md).

**`sorting` is the full firmware**: it drives every GPIO peripheral in the table below and serves every controller interface (4.1 to 4.8). `arm4dof` is a subset of it (no conveyor, part sensor or gripper) and is kept as it is; new work goes into `sorting` only.

| Environment | What it builds |
| --- | --- |
| `sorting` | Automated Sorting System, full build: state machine (STOP / IDLE / AUTO / MANUAL), sequence control with the vision client, `/controller/start`, ultrasonic obstacle stop (4.8), joystick manual mode, conveyor (4.4), part sensor, gripper, position config (4.1), sorting result report (2.3), engineering parameters on the serial HMI |
| `arm4dof` | 4-DOF arm, subset of `sorting`: shared arm controller, ultrasonic obstacle stop, joystick manual mode. Maintenance only |
| `native` | PC unit tests for the kinematics and the joint interpolator |

## State machine (sorting build)

| Mode | Status (2.1) | Allowed | Entered | Left |
| --- | --- | --- | --- | --- |
| **STOP** | `stop` | Nothing moves; servos hold, the gripper keeps its state. Serial engineering parameters and network settings | Power-up (the permit is never stored); permit 1 -> 0; any alarm (the alarm forces permit = 0) | permit = 1 -> recovery: open the gripper, move home -> IDLE. While the obstacle alarm is active, permit = 1 is refused (stays 0). Latched alarms are cleared (2.2 `false`) by that permit = 1 |
| **IDLE** | `idle` | HTTP motion 4.2, 4.3, 4.4; HTTP position config 4.1; serial jogs, `GRIP`, engineering parameters | Recovery done; AUTO ended normally | `/controller/start` -> AUTO; long press of the joystick button -> MANUAL; permit = 0 or an alarm -> STOP |
| **AUTO** | sequence steps | Only the sequence moves. HTTP motion is `"rejected"`, 4.1 answers `false`, no serial parameter changes | `/controller/start` (or serial `START`) in IDLE | Belt ran the feed max distance without a part -> home -> IDLE; long press -> MANUAL; permit = 0 or an alarm -> STOP |
| **MANUAL** | `manual` | Joystick moves the TCP in X-Y (Z held); a short click opens / closes the gripper. Every interlock and alarm is ignored (the operator watches) | Long press (1 s) of the joystick button, from any mode. Clears the permit | Long press again -> STOP |

`/controller/start` takes `{"start": true}` and answers `{}` like `set-running-permit`; anything other than `true` in IDLE is ignored. The serial `STOP` is a STOP (permit = 0) while AUTO or the recovery runs, otherwise it only stops a jog.

## Sequence control (AUTO)

`src/sorting/Sequencer.cpp`, one task. Per part:

1. Gripper open, arm home.
2. `moving conveyor`: the belt runs forward until the KY-032 part sensor fires (a part already at the dock is taken at once). After **feed max distance** without a part the sequence ends and the machine goes back to IDLE.
3. `read label`: POST `{}` to the vision phone (3.1). No answer, timeout or `"fault"`: alarm **Vision fault**. Part ID not an int32 (`"none"`, `"fault"`): alarm **Part ID unreadable**.
4. `generate trajectory`: destination -> repository from the position config. An unreadable destination (`"none"`, `"fault"`) or one that is not mapped goes to the repository mapped to `"none"`; none mapped: alarm **No repository for destination**. The dock, the repository and the points **approach height** above both must be reachable, otherwise alarm **Target unreachable**.
5. `pick up`: above the dock, down, close, up. 6. `place`: above the repository, down, open, up.
7. 2.3 with `sorting_result` `true` and the repository, then the next part.

An alarm reports 2.3 with `"manual"` / `false` for the part being handled, and the machine goes to STOP; the part is removed in MANUAL. A STOP or MANUAL during pick up / place also reports `"manual"` / `false`. The wrist turns toward the direction of each horizontal move (the ultrasonic sensor is on the front of the gripper); the gripper yaw does not matter for the pods.

## Build and test

```
pio run -e arm4dof
pio run -e sorting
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
| Pins (servos, joystick, ultrasonic, conveyor ULN2003 IN1 to IN4 on GPIO 3, 46, 9, 10 (3 and 46 are strapping pins, see the comment there), KY-032 part sensor on GPIO 17, gripper servo on GPIO 18) | `include/BoardPins.h` |
| Link lengths, joint limits, servo mapping, speeds, home pose | `lib/ArmKinematics/ArmConfig.h` |
| Tool TCP offsets | `lib/ToolHead/ToolHead.h` |
| Obstacle thresholds, joystick (both builds) | `src/common/SafetyIoConfig.h` |
| Conveyor steps per mm, step interval, direction, largest HTTP distance, part sensor debounce, gripper speed and mechanical range | `src/sorting/SortingConfig.h` |
| Engineering parameters (sorting): gripper open / closed angles, joint soft limits, home pose, approach height, feed max distance, vision host / port / path / timeout, serial baud rate | Serial HMI (`PRM ...`), stored in flash. Defaults in `SortingConfig.h` and `ArmConfig.h` |

Not measured yet, still at the proposed defaults: wrist servo direction, offset and limits, the ultrasonic tool offset, obstacle thresholds, joint speeds. The conveyor values (42.06 half steps/mm, 1500 us per half step) come from the teammate's test sketch in `../Conveyer System/ESP`, measured on a Wemos D1 R32, not yet on the S3.

## GPIO wiring

Numbers are ESP32-S3 GPIO numbers, as in `include/BoardPins.h`. The **Build** column says which firmware uses the pin. Nothing here has been checked on hardware yet.

| GPIO | Connects to | Build | Notes |
| --- | --- | --- | --- |
| 1 | Joystick VRX | both | ADC1_CH0. Joystick powered from 3.3 V |
| 2 | Joystick VRY | both | ADC1_CH1. Joystick powered from 3.3 V |
| 42 | Joystick SW button | both | Internal pull-up. Pressed = LOW |
| 3 | Conveyor stepper, ULN2003 IN1 | sorting | 28BYJ-48 through a ULN2003 board. Strapping pin (JTAG source), harmless unless that eFuse is burned |
| 46 | Conveyor stepper, ULN2003 IN2 | sorting | Strapping pin: must not be HIGH at reset in download mode. The ULN2003 input reads LOW, so it is fine. No pull-up on this line |
| 9 | Conveyor stepper, ULN2003 IN3 | sorting | |
| 10 | Conveyor stepper, ULN2003 IN4 | sorting | |
| 11 | Base servo signal | both | |
| 12 | Shoulder servo signal | both | |
| 13 | Elbow servo signal | both | |
| 14 | Wrist servo signal | both | |
| 15 | Ultrasonic TRIG | both | |
| 16 | Ultrasonic ECHO | both | Through a voltage divider, 5 V down to 3.3 V |
| 17 | KY-032 part sensor, S pin | sorting | Active LOW. Sensor powered from 3.3 V |
| 18 | Gripper servo signal | sorting | Servo powered from the 5 V servo supply |

Power and ground:

- **Servos** (GPIO 11 to 14 and 18): use a separate 5 V supply, and join its GND to the ESP32 GND. Do not power them from the board.
- **Joystick and KY-032**: 3.3 V.
- **Ultrasonic sensor**: the firmware does not say what VCC to use. Check the module's datasheet.
- **ULN2003 board**: the firmware does not say what supplies it. The 28BYJ-48 normally runs from 5 V.

Do not use these pins for anything else: GPIO 0, 45 (boot strapping; 3 and 46 are used only for the ULN2003, see above), 19, 20 (USB), 43, 44 (UART0), 26 to 32 (flash/PSRAM on every module), and 33 to 37 (flash/PSRAM on octal modules such as N8R8 and N16R8).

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
| Obstacle monitor, joystick, endpoint 4.8 (both builds) | Written, builds |
| sorting: conveyor (4.4), 28BYJ-48 + ULN2003 half-step drive, endpoint `/controller/move-conveyor` | Written, builds |
| sorting: KY-032 part sensor (`PartSensor`, debounce and re-arm), shown as `part_present` in `INFO` | Written, builds |
| sorting: position config (4.1) in flash, endpoint `/controller/update-position-config` | Written, builds |
| sorting: `/scada/report-sorting-result` (2.3) in the report queue, `SRTEST` test command | Written, builds |
| sorting: gripper servo (`Gripper`, 90 deg open, 180 deg closed, speed-limited), serial `GRIP` command, Gripper card in the serial panel. TCP = fingertip centre of the closed gripper, 85 mm below the wrist point (`ToolHead.h`) | Written, builds |
| sorting: state machine, recovery, `/controller/start`, alarm interlock (`ArmMachine`) | Written, builds |
| sorting: sequence control (`Sequencer`), vision client (3.1, `VisionClient`) | Written, builds |
| sorting: engineering parameters in flash (`EngParams`, `PRM` command, Engineering parameters card) | Written, builds |
| Joystick long press (manual mode) / short click (gripper, sorting) | Written, builds |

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

The constants found this way are not copied into the firmware automatically: put them into `src/common/SafetyIoConfig.h`, `lib/ArmKinematics/ArmConfig.h` and `ArmHardware` (pulse range) by hand.

## Serial panel

`tools/serial_hmi/` is a small browser panel (Chrome or Edge, Web Serial) based on the ArmTest GUI, without the 3D view. It has three columns:

| Column | Cards |
| --- | --- |
| **Monitor** (read only) | Machine: mode, status, permit, motion, control, active alarms; sorting: part at dock, conveyor, sorted / manual counters, last part. Arm position: TCP and joint angles. Sensors: obstacle distance, joystick |
| **Operate** (commands) | Run: permit on / off, Start AUTO, Stop. Jog: TCP XYZ, home, joint jog. Gripper (sorting): open / close / angle for commissioning |
| **Configure** (stored in flash, applied at once) | Communication: Wi-Fi, SCADA receiver (host, port, report paths), vision phone and serial baud rate (sorting). Mechanics (sorting): gripper angles, joint soft limits, home pose, approach height, feed max |

Below 1250 px the Configure column moves under the other two.

```
python tools/serial_hmi/run_hmi.py          (or double-click run_hmi.bat)
python tools/serial_hmi/run_hmi.py --demo   simulated data, no board needed
```

Plug the board in through its UART USB port and close any other serial monitor first. The panel uses these extra console commands (`src/common/HmiCommands.cpp`):

| Command | Effect |
| --- | --- |
| `INFO` | One line `#INFO:{json}` with the live state. The panel polls it twice a second |
| `J <joint> <angle>` | Jog joint 1 to 4 to a physical angle |
| `SET SSID\|PASS\|GWHOST\|GWPORT <value>` | Store a network setting and apply it at once (`src/common/NetApply.cpp`): the SCADA receiver switches over 0.3 s after the last change, Wi-Fi reconnects 1.5 s after the last change. The value is the rest of the line. Sorting: only in IDLE or STOP |
| `SET STPATH\|ALPATH\|SRPATH <path>` | Store the path of the status (2.1), alarm (2.2) or sorting result (2.3) report on the SCADA receiver, for example `/system/webdev/SortingDemo/report_status`. Starts with `/`, at most 100 characters, no spaces. Without a path, the stored one is forgotten and the `NetConfig.h` default is used. `SRPATH` is used by the sorting build only |
| `GRIP OPEN\|CLOSE\|OFF\|<angle>` | Sorting build only, IDLE only: open, close (engineering parameter angles), servo angle 90 to 180 (clamped), or switch the PWM off so the servo goes limp. Answers `#GR:OK` / `#GR:ERR`. `INFO` has a `gripper` object (state, angle, target, range, TCP Z offset) |
| `START` | Sorting build only: IDLE -> AUTO, like `/controller/start`. Answers `#ST:OK` / `#ST:ERR` |
| `PRM GRIP <open> <closed>` | Sorting: gripper servo angles, within the mechanical range (90 to 180) |
| `PRM LIMIT <joint> <min> <max>` | Sorting: joint soft limits in physical degrees. Must map to servo 0 to 180 and keep the home pose inside |
| `PRM HOME <q1> <q2> <q3> <q4>` / `PRM HOME HERE` | Sorting: home pose in physical degrees, or the current pose |
| `PRM APPROACH <mm>` / `PRM FEED <mm>` | Sorting: approach height (5 to 200) / feed max distance in AUTO (10 to 10000) |
| `PRM VHOST\|VPORT\|VPATH\|VTIMEOUT <value>` | Sorting: vision phone host, port, path, timeout in ms (1000 to 60000) |
| `PRM BAUD <rate>` | Sorting: serial baud rate, from the next boot (reconnect the panel at that rate). The only parameter that needs a reboot |
| `PRM DEFAULT` | Sorting: forget every stored engineering parameter and apply the defaults at once (the baud rate after a reboot) |
| `CV F\|B <mm>`, `CV STOP` | Sorting build only: jog the conveyor forward / backward 1 to 470 mm under the move-conveyor rules (IDLE only, nothing else running), or stop only the belt. Answers `#CV:OK` / `#CV:ERR`, then `#CV:DONE` (or `#CV:DONE aborted`) when the move ends. The panel's **Conveyor** card sends these |
| `SRTEST` | Sorting build only: queue one sorting result report with fixed example values (part `10234`, `Repo3`) to check the receiver and the path in use |
| `FACTORY` | Forget the stored network settings and apply the `NetConfig.h` defaults at once |
| `REBOOT` | Restart (needed only for `PRM BAUD`) |

The Wi-Fi password is stored in the ESP32's flash unencrypted and is never printed back.

The **SCADA receiver** section sets the host, port and report paths, so the board can report to a different receiver (an Ignition WebDev project, the HTTP panel, ...) without a rebuild or a reboot. It shows the full URLs. **Default paths** forgets the stored paths. After a change the queued reports go to the new receiver, and the current status and the active alarms are sent to it again. With the sorting build it also has the **result path** and a **Send test result** button (`SRTEST`); the test report is recorded by the receiver like a real part. Reports are retried until the receiver accepts them, so a wrong path holds up the later reports until the path is fixed.

Everything on the Configure column is applied at once except the serial baud rate (`PRM BAUD`), which needs **Reboot board**; the rate next to **Connect serial** must then match it (default 115200). Static IP and the HTTP port are compile-time (`NetConfig.h`).

`python tools/serial_hmi/run_hmi.py --demo sorting` shows the panel as for the sorting build.

## HTTP panel

`tools/http_hmi/` tests the board over Wi-Fi, without the gateway or Ignition. It is one Python script (standard library only) that serves a browser panel and does two jobs:

- **Receives the `/scada/...` reports** (2.1 status, 2.2 alarm, 2.3 sorting result) in place of the gateway, with the same validation (HTTP 400 and `{"error": ...}` for a bad body). The panel shows the current status, the active alarms and the last sorting results, and logs every report.
- **Forwards the panel's `/controller/...` calls** to the ESP32, so the browser needs nothing from the board. It polls position, joint angles and obstacle distance, and offers permit, set arm position, set joint position, move conveyor, update position config and a raw request box with the full answer and round trip time.

```
python tools/http_hmi/run_http_hmi.py --esp32 http://192.168.1.50   (or double-click run_http_hmi.bat)
```

| Option | Default | Meaning |
| --- | --- | --- |
| `--esp32` | `http://192.168.1.50` | ESP32 base URL. Can also be changed in the panel |
| `--port` | `8080` | Port of the panel and of the `/scada` reports. Same as the gateway, so the board's settings need not change, but the gateway must not run at the same time |
| `--host` | `0.0.0.0` | Listen address. Must be reachable from the ESP32 |
| `--no-browser`, `--verbose` | | Do not open the browser; log every HTTP request |

At start it prints this PC's IP addresses. Set the board's gateway host to one of them, the gateway port to `--port` and the report paths to `/scada/report-current-status`, `/scada/report-alarm` and (sorting build) `/scada/report-sorting-result` (with the serial panel, or `NET_SCADA_HOST` / `NET_SCADA_PORT` / `NET_SCADA_STATUS_PATH` / `NET_SCADA_ALARM_PATH` / `NET_SCADA_RESULT_PATH`), and allow the port through the Windows firewall (see `ignition_bridge/README.md`). Motion commands wait up to 30 s for the answer; send a second one while the first runs to see `rejected`.

Without a board, run it against the gateway's stub ESP32:

```
ignition_bridge\.venv\Scripts\arm-gateway-stub --port 8081 --gateway-url http://127.0.0.1:8080
python tools/http_hmi/run_http_hmi.py --esp32 http://127.0.0.1:8081
```

The forwarding endpoint only accepts `/controller/...` paths, but anyone on the network who can reach the port can use it to move the arm. Use it on the lab network only.

## Operator HMI

`tools/operator_hmi/` is the panel for the operator during production (sorting build). The serial and HTTP panels above are for commissioning. Like the HTTP panel, it is one Python script (standard library only) that serves the page, receives the `/scada/...` reports and calls the controller, so the controller's SCADA receiver must point at this PC (default port 8080, so only one of the gateway, the HTTP panel and this panel can run at a time). It takes the reports on the same paths as the controller's receiver settings: by default `/system/webdev/SortingDemo/report_status`, `/system/webdev/SortingDemo/report_alarm` and `/scada/report-sorting-result`; if the paths on the controller change, start it with the same `--status-path`, `--alarm-path` and `--result-path`. The Maintenance tab shows the paths in use.

```
python tools/operator_hmi/operator_hmi.py --esp32 http://192.168.1.50   (or double-click run_operator_hmi.bat)
python tools/operator_hmi/operator_hmi.py --demo                        simulated controller, no board needed
```

| Tab | What the operator does there |
| --- | --- |
| **Operation** | Machine mode (STOP / READY / AUTO with the sequence step / MANUAL) with how long it has been in it, what to do next, **Reset** (permit = 1, with a confirmation because the arm moves home), **Start** (`/controller/start`, in READY only) and **STOP** (permit = 0, always available, also the Esc key). Active alarms in a banner across the top with what to do for each one. Shift counters (sorted, not sorted, unreadable labels, parts per hour, parts per repository), last part, recent parts, arm position and obstacle distance |
| **Recipe** | Edits the position config (4.1): part dock, repositories `Repo1` to `Repo16`, destination -> repository. Checks the same rules as the firmware, keeps it on the HMI PC, imports / exports JSON, and downloads it to the controller (READY only) |
| **Maintenance** | Conveyor jog (4.4, READY only), controller address, link details |
| **History** | Event log (status, alarms, operator actions, refused commands, link) and every sorting result, with CSV download |

The page is in English or Chinese (button at the top right). Commands are only enabled when the controller answers and the machine is in a mode that accepts them; anything the controller refuses is shown and logged. Arm and joint jogs, the gripper and the engineering parameters are deliberately left out.

The controller has no endpoint to read its status, so the panel keeps the last status and active alarms in `data/state.json`. That copy stays right while the panel is closed: the controller cannot deliver its reports then, and it sends the current state again as soon as it can. Results go to `data/results.csv`, events to `data/events.log`, the recipe to `data/position_config.json` (`data_demo/` with `--demo`; both folders are git-ignored). Options: `--port`, `--status-path`, `--alarm-path`, `--result-path`, `--host`, `--data`, `--no-browser`, `--verbose`. Anyone who can reach the port can operate the machine; use it on the lab network only.

## Assumptions made where the specification and the guide are silent

Raise these for team review.

1. A command that is both blocked (machine not in IDLE, or another command running) and invalid is answered `"rejected"`: the machine state is checked first.
2. A `joint_number` outside 1 to 4 is answered `"invalid"`.
3. Malformed JSON, or a missing or wrongly typed field, is answered with HTTP 400 and `{"error": "..."}`. An unknown path gives 404. An empty body counts as `{}`.
4. If the HTTP client disconnects during a motion, the motion carries on and its result is dropped. Until it ends, other motion commands are `"rejected"`.
5. While the obstacle alarm is active, `set-arm-position` and `set-joint-position` for joints 1 to 3 are `"rejected"` even after a new running permit. Joint 4 (wrist) is still accepted, so the sensor can be turned away to clear the alarm. This mirrors the manual-mode rule.
6. On an obstacle stop, `report-current-status` with `"stop"` is sent even if the machine was already in `"stop"`.
7. Wrist during an XYZ move: the wrist turns to `heading - yaw`, clamped to its limits, and joints 1 to 3 wait until it is within 10 degrees. A purely vertical move leaves the wrist alone. In manual mode the TCP likewise waits until the wrist is within 15 degrees of the stick direction.
8. arm4dof: serial jog commands do not need the running permit (commissioning without the gateway). They are refused in manual mode, while an HTTP motion command is running, and for joints 1 to 3 while the obstacle alarm is active. Sorting: serial jogs and `GRIP` work in IDLE only (use `PERMIT 1` on the console without the HMI).
9. XYZ moves are interpolated in joint space, so the TCP path between two points is not a straight line.
10. Positions and angles are returned rounded to 0.1.
11. The servo pulse range is 544 to 2400 microseconds for 0 to 180 degrees, the Arduino Nano `Servo` default that the ArmTest calibration was done with.
12. The obstacle distance is the median of five readings at 20 Hz, so the alarm reacts after about 150 ms.
13. The joystick centre is read at power-up, so the stick must be released then.
14. Sorting: only one motion command runs at a time across the arm and the conveyor. `move-conveyor` follows the rules of 4.2 and 4.3: `"rejected"` outside IDLE or while any motion runs, and a running move is stopped and answered `"rejected"` by `set-running-permit` `false` or the serial `STOP`.
15. `move-conveyor`: `direction` `true` is the feed direction, the way the test sketch runs the belt (`kConveyorForwardReversed` in `SortingConfig.h` swaps it). A `distance` below 0 or above 470 mm is answered with HTTP 400, because 4.4 has no `"invalid"` result; 470 mm at about 15.8 mm/s takes about 30 s, the gateway's motion timeout. A distance of 0 is `"success"` without moving. The belt runs at a constant speed without a ramp, and the coils are switched off when it stops. A manual `move-conveyor` does not change the reported status.
16. `update-position-config`: malformed JSON is HTTP 400. A body that is valid JSON but incomplete or inconsistent is answered `{"operation_done": false}` and the reason is printed on the serial log: `repositories` needs 1 to 16 entries named `Repo<N>` with numeric `x`, `y`, `z`; `destinations` (may be empty, up to 64) must map each name to one of those repositories; `part_dock` needs numeric `x`, `y`, `z`. Reachability by the arm is not checked. On `false` the previous config stays in use. The config is kept in flash and loaded at boot. Destination names are case-sensitive and must match the OCR text.
17. `report-sorting-result` reports are never dropped from the queue and are retried until accepted, but they are not sent again after a reconnect (they are events, not states), so a result can reach the receiver twice only if its first answer was lost.
18. Sorting state machine: during the recovery after permit = 1 (gripper opens, arm moves home) the status stays `"stop"` and HTTP motion is `"rejected"`; `"idle"` is reported once the arm is home. A permit = 1 refused because of an active obstacle alarm sends `"stop"` again.
19. Sorting alarms: the obstacle alarm clears itself (distance back above the clear threshold); the sequence alarms (Vision fault, Part ID unreadable, No repository for destination, Target unreachable, Position config missing, Sequence motion refused) stay active until the next permit = 1, which reports them `false`. In MANUAL alarms change nothing.
20. Sorting: `update-position-config` answers `{"operation_done": false}` outside IDLE. Engineering parameters and network settings (`PRM`, `SET`, `FACTORY`) are refused outside IDLE and STOP.
21. The vision call (3.1) blocks only the sequence task; its timeout is the `VTIMEOUT` parameter (default 12 s, the app's own capture timeout is 8 s).

## Trying it without the gateway

```
curl -X POST http://<esp32-ip>/controller/set-running-permit -H "Content-Type: application/json" -d "{\"permit\":true}"
curl -X POST http://<esp32-ip>/controller/set-arm-position -H "Content-Type: application/json" -d "{\"x\":180,\"y\":40,\"z\":50}"
curl -X POST http://<esp32-ip>/controller/get-current-joint-position -d "{}"
```

Sorting build:

```
curl -X POST http://<esp32-ip>/controller/move-conveyor -H "Content-Type: application/json" -d "{\"direction\":true,\"distance\":100}"
curl -X POST http://<esp32-ip>/controller/update-position-config -H "Content-Type: application/json" -d "{\"repositories\":{\"Repo1\":{\"x\":50,\"y\":50,\"z\":0}},\"destinations\":{\"Hamilton\":\"Repo1\"},\"part_dock\":{\"x\":10,\"y\":10,\"z\":10}}"
```

The status, alarm and sorting result reports go to `http://<gateway host>:<gateway port><path>`, set with the serial panel (defaults: `NET_SCADA_HOST`, `NET_SCADA_PORT`, `NET_SCADA_STATUS_PATH`, `NET_SCADA_ALARM_PATH`, `NET_SCADA_RESULT_PATH`). Without the gateway, the HTTP panel above receives and shows them.
