# JAKA Zu 7 teleop for Meta Quest 3 (native Android, headset only)

```
Quest 3 app  --Wi-Fi, JAKA TCP/IP protocol V3-->  JAKA Zu 7 control cabinet
  controller tracking, safety, 125 Hz servo stream       (port 10001 commands, port 10000 status)
  realistic Zu 7 over passthrough
```

No PC and no Unity at run time. All safety rules (deadman, speed limits, workspace box, joint limits, timeouts,
glitch detection, E-STOP) run in the app's own control thread. Protocol details are checked against
*JAKA TCP/IP Control Protocol V3* and the *JAKA Zu Hardware User Manual*.

## 1. Get the APK

1. Open this repo's **Actions** tab, then the latest green **Build APK** run.
2. At the bottom, download **quest-jaka-teleop-apk** and unzip it to get `app-debug.apk`.

Every push rebuilds it after running the tests. If a build fails, send me the red error lines.

## 2. Sideload

1. Turn on **developer mode** for the headset (Meta Horizon phone app → your headset → Developer mode).
2. Plug the Quest into a PC by USB-C and accept "Allow USB debugging" in the headset.
3. Install with **Meta Quest Developer Hub** (drag the APK onto the device), **SideQuest**, or `adb install -r app-debug.apk`.
4. In the headset: **Library → Unknown Sources → JAKA Teleop**.

It starts in **simulation**: nothing is sent to a robot until you switch to REAL ROBOT.

## 3. Controls

| Controller | Button | Action |
|---|---|---|
| Right | **Trigger (hold)** | Deadman. The robot only moves while it is held. Release = stop. |
| Right | **B** | Switch mode: **MIRROR → GRAB → JOINT** |
| Right | A | Place the robot base at the controller (point it along robot +X). Remembered. |
| Left | **X** | **E-STOP** |
| Left | Y (hold 2 s) | Reset after an E-STOP, or retry connecting |
| Left | **Menu (≡)** | Setup panel: simulation / real robot, robot IP, speed |

**MIRROR**: hold the trigger and the robot copies your hand's movement from that moment, like a clutch. Release,
move your hand back, hold again.

**GRAB** (move the whole arm by its head): reach for the robot's head (a halo appears and the controller ticks),
**squeeze the grip** to pick it up, and move it where you want it. A blue see-through "ghost" arm shows the pose the
whole arm will take. Hold the **trigger** and the real arm follows (live while you keep holding the grip). Let go
of the grip and the target stays where you left it. Right thumbstick click puts the target back on the robot.

**JOINT** (one joint at a time): right thumbstick **left/right** chooses a joint (a yellow ring marks it, the HUD
shows `[J3 -91.3]`), hold the **trigger** and push the thumbstick **up/down** to turn it. Speed scales with how far
you push, up to `joint_speed_deg_s` (30°/s by default). It stops 2° short of each joint limit.

Colours: the light ring at the wrist and the HUD text are blue = ready, green = moving, amber = switching mode,
red = E-STOP. Status text floats above your left controller.

## 4. Connect to the arm over Wi-Fi

The headset talks straight to the control cabinet. It must be on the same network and subnet as the cabinet.

### Option A: the cabinet's own Wi-Fi (quickest)

Every JAKA control cabinet has a built-in Wi-Fi module (Hardware User Manual §3.1). It's the network the JAKA
App / Coboπ tablet uses.

1. Power on the cabinet and wait for it to finish booting (the JAKA App can connect).
2. Headset: **Settings → Wi-Fi**, pick the cabinet's network and enter its password (the same one the JAKA App
   tablet uses). If the Quest warns "no internet", choose to stay connected.
3. The robot's address on that network is usually **10.5.5.100** (the address your JAKA Weld app connects to).
   If not, use the address the JAKA App shows for the robot.

### Option B: a dedicated router (steadier, recommended for real use)

JAKA recommends a router reserved for the robot (Hardware User Manual §3.1). Plug the cabinet's LAN port into the
router, join the Quest to the router's **5 GHz** Wi-Fi, and keep the router close to the robot. Use the robot
address the JAKA App connects to on that network.

### Then, in the headset

1. Close every other program that controls the robot over TCP/IP, **including the JAKA Weld app**. Only one client
   can hold port 10001; a second one takes over from the first. The JAKA App can stay open.
2. Press **Menu (≡)** on the left controller. Use the left thumbstick: up/down picks a row, left/right changes it.
   - **ROBOT**: REAL ROBOT
   - **IP PART 1–4**: the robot's address, for example 10 . 5 . 5 . 100
   - **MAX SPEED**: 100 mm/s or less for the first tests
   - **APPLY + CONNECT**: push right. Settings are saved to config.txt.
3. The HUD says `connecting to ...`, then `robot ready`. On connect the app powers on and enables the robot, reads
   its kinematic model (`get_dh_param`), sets the network watchdog, sets the servo smoothing filter and enters servo
   mode at the robot's current pose. Nothing moves until you hold the trigger.

| HUD message | What to do |
|---|---|
| `cannot reach 10.5.5.100:10001 (timed out)` | Headset is on the wrong Wi-Fi or the IP is wrong. |
| `... (Connection refused)` | Cabinet still booting, or wrong device at that address. |
| `permission denied - check the control source` | Another device holds control. Check the JAKA App's control source setting. |
| `lost connection to robot (another app took port 10001?)` | Close the JAKA Weld app or other TCP/IP clients, then hold Y. |
| `robot protective stop` / `emergency stop is pressed` | Fix the cause on the robot, release the e-stop, then hold Y. |
| `no status from robot (Wi-Fi?)` | Weak or busy Wi-Fi. Move the router closer, or use option B. |

First real run: someone at the **physical e-stop**, nobody within reach, a tight workspace box, low speed.
`log.txt` (next to config.txt) records every non-streaming reply from the controller.

## 5. Realistic model

The app draws a Zu 7 in JAKA's red and silver, with sizes measured from JAKA's STEP model. For the exact CAD
shape, convert your STEP file on your PC (the CAD stays on your PC; it is not in this public repo):

```
pip install cadquery-ocp numpy
python tools/step_to_meshes.py "C:\RawlinsonAnd\Documents\Robot Arm\20260312142902A064\JAKA Zu 7-V2.0_20231016.STEP" --out meshes
adb push meshes /sdcard/Android/data/com.questjaka.teleop/files/
```

It writes `link0_red.stl` … `link6_cap.stl`, one set per arm segment in its joint frame, split by the CAD's colours.
Restart the app and the CAD meshes replace the built-in shapes. If the headset stutters, re-run with
`--deflection 1.0` for fewer triangles. To check alignment, set `show_skeleton = 1` (a yellow stick arm drawn on top).

## 6. Settings file

On first start the app writes `config.txt` to the headset at
`/sdcard/Android/data/com.questjaka.teleop/files/config.txt`. The setup panel covers the common settings. For the
rest, edit the file on a PC and push it back (or use SideQuest's file browser):

```
adb pull /sdcard/Android/data/com.questjaka.teleop/files/config.txt
adb push config.txt /sdcard/Android/data/com.questjaka.teleop/files/config.txt
```

Useful ones: `ws_min` / `ws_max` (workspace box), `max_lin_speed_mm_s`, `joint_speed_deg_s`, `tool_id` (select a
calibrated tool frame on connect), `servo_filter`, `watchdog_ms`. Bad lines are ignored, keep their default, and show
as "CONFIG: N ERRORS" in the headset.

## 7. What happens when things go wrong

| Event | Result |
|---|---|
| Trigger released / controller loses tracking / menu or setup panel open | Robot holds; trigger must be pressed again |
| App paused, crashed or headset taken off | No commands for `timeout_s` → robot holds |
| Robot status stops arriving (Wi-Fi) | E-STOP: the app takes the robot out of servo mode |
| Controller rejects a command, robot e-stop or protective stop | E-STOP, reason shown |
| Hand tracking jumps more than `max_jump_mm` (MIRROR) | Ignored, trigger must be re-pressed |
| Link to the controller drops for `watchdog_ms` | The controller's own network watchdog stops the program |
| App closed | Robot leaves servo mode, program stopped |

The robot's hardware e-stop and its own safety settings remain the real backstop.

## 8. Tests (run by GitHub before every build)

```
cd tests
g++ -std=c++17 -O2 -pthread -I../app/src/main/cpp/core test_core.cpp ../app/src/main/cpp/core/robot.cpp -o t && ./t
g++ -std=c++17 -O2 -Istubs -I../app/src/main/cpp/core -I../app/src/main/cpp/app test_app_math.cpp -o m && ./m
python test_step_to_meshes.py
```

`test_core` runs the control loop against a fake JAKA controller over real sockets: the connect sequence, Cartesian
and joint streaming, mode switching, rejected commands, lost status and reset. The converter test builds a STEP
assembly with OpenCascade and checks every part lands on the right joint.

## Known limits

- The first headset run is the first real test of the OpenXR layer and of the controller's handling of servo
  filters and mode switching.
- Controllers only (no hand tracking). The text display is basic.
- No collision checking beyond the workspace box and joint limits.

## JAKA Weld (phone + Quest panel app)

`jaka-weld/` holds a separate Android app: a welding pendant for the Zu 7 modelled on the JAKA Welding Kit (jog, teach P1–P9 × S1–S9 seams, run welding-kit template program, monitor). It runs on Android phones/tablets and as a 2D panel app on Quest. It is built by the **Build JAKA Weld APK** workflow; see `jaka-weld/SETUP_GUIDE.md`. Only one of the two apps can control the robot at a time.
