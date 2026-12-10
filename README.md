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
| Left | **Menu (≡)** | Open / close the **control window** (Setup, Jog, Monitor, Align, Settings) |

**MIRROR**: hold the trigger and the robot copies your hand's movement from that moment, like a clutch. Release,
move your hand back, hold again.

**GRAB** (move the whole arm by its head): reach for the robot's head (a halo appears and the controller ticks),
**squeeze the grip** to pick it up, and move it where you want it. A blue see-through "ghost" arm shows the pose the
whole arm will take. Hold the **trigger** and the real arm follows (live while you keep holding the grip). Let go
of the grip and the target stays where you left it. Right thumbstick click puts the target back on the robot.

**How the arm follows (MIRROR, GRAB and the Jog tab's Base X Y Z / Base rotate).** The headset works out the joint
angles itself, a small step at a time from the previous angles, and streams joints to the robot. So the arm never
flips to a different configuration, every joint stays 2° (`joint_margin_deg`) inside the Zu 7's real limits
(J1 ±360°, J2 −85°…265°, J3 ±175°, J4 −85°…265°, J5 ±360°, J6 ±360°), and no joint turns faster than
`ik_joint_speed_deg_s` (90°/s). If you drag the target out of reach, past a limit or through a singularity, the arm
stops at the closest pose it can reach (the GRAB ghost turns orange and the HUD says so) and carries on once the
target is reachable again.

**JOINT** (one joint at a time): right thumbstick **left/right** chooses a joint (a yellow ring marks it, the HUD
shows `[J3 -91.3]`), hold the **trigger** and push the thumbstick **up/down** to turn it. Speed scales with how far
you push, up to `joint_speed_deg_s` (30°/s by default). It stops 2° short of each joint limit.

Colours: the light ring at the wrist and the HUD text are blue = ready, green = moving, amber = switching mode,
red = E-STOP. A short status line floats above your left controller.

### The control window

Press **Menu (≡)** and a window opens in front of you, laid out and coloured like the JAKA Weld app (Roboto text,
rounded cards; text stays sharp at any distance). Point with the right
controller (a blue laser) and press the **trigger** to click. Squeeze the **grip** on the title bar to drag the window
somewhere else; press Menu again or the red **X** to close it. While the window is open the hand modes are paused;
the robot moves only from the Jog buttons.

| Tab | What's on it |
|---|---|
| **SETUP** | Robot IP keypad, SIMULATION / REAL ROBOT, CONNECT / DISCONNECT, POWER ON / OFF, ENABLE / DISABLE, CLEAR ERR, MANUAL / AUTO MODE |
| **JOG** | JOINTS (J1–J6 −/+), BASE X Y Z, or BASE ROTATE. **Hold** a button to move, release to stop (sliding off the button also stops). SPEED −/+ in percent |
| **MONITOR** | Connected / powered / enabled / servo / moving / in position / e-stop / protective stop / drag / soft-limit lights, mode, tool and user frame, error code, servo commands sent / accepted / rejected, follow error, joints and TCP |
| **ALIGN** | Lines the virtual arm up with the real one (below) |
| **SETTINGS** | Speeds, mirror scale, tool ID, servo smoothing, passthrough, stick overlay, arm model side. SAVE + RECONNECT writes config.txt |

### Lining the virtual arm up with the real one (ALIGN tab)

1. Connect to the robot. Open the window, ALIGN tab. A yellow dot sits 2 cm in front of the right controller.
2. Touch the yellow dot to the centre of the robot's tool flange and press **A** (no need to point at the window,
   so your hand stays put).
3. Jog the robot at least 15 cm sideways (JOG tab, BASE X Y Z), come back to the ALIGN tab, touch the flange again, press **A**.
4. The app works out where the robot base is and which way it faces, and shows the fit error in mm. It is saved.

Quick alternative: close the window, hold the right controller at the robot base pointing along the arm with
joint 1 at 0°, and press **A**.

### If the robot doesn't follow

Open **MONITOR** while you hold the trigger:
- **SERVO SENT** rises but **OK** doesn't, or **REJ** rises → the controller refuses servo commands. The error line
  says why (for example a permission / control source problem: another device holds control).
- **MODE MANUAL** → switch to **AUTO MODE** on the Setup tab (servo motion needs automatic mode).
- **USER** is not 0 and the model note says the check is undecided → the app refuses hand (Cartesian) motion so the
  arm can't go somewhere unexpected; Jog JOINTS still works. Set the user frame to 0 in the JAKA App.
- A workspace note → the robot is parked outside the `ws_min`/`ws_max` box. The app now lets it move back toward
  the box from wherever it is, but never further out.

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
2. Press **Menu (≡)**. On the **SETUP** tab type the robot's address on the keypad (for example 10.5.5.100),
   choose **REAL ROBOT**, press **CONNECT**. Set a low speed on the **SETTINGS** tab for the first tests.
3. The status says `connecting to ...`, then `robot ready`. The app reads the robot's joints, position and
   power state by asking over port 10001, like the JAKA Weld app, so it works whatever the controller's port-10000
   status push is set to (the factory setting can be once every 2 s). Port 10000 is used for extra flags (e-stop,
   mode, frames) when it sends them; MONITOR shows "Status push: live" or "none (polling)". On connect the app powers on and enables the robot,
   reads its kinematic model (`get_dh_param`) and tool offset, checks which way round the arm model is (below), sets
   the network watchdog and the servo smoothing filter, and enters servo mode at the robot's current pose. The
   virtual arm takes the robot's real joint angles. Nothing moves until you hold the trigger or a Jog button.

**Model check.** On connect the app computes the flange position from the robot's own kinematic model
(`get_dh_param`) and compares it with the position the robot reports. Measured on a real Zu 7 (firmware 1.7.1): the
model exactly as reported matches to 0.00 mm, so MONITOR normally shows `MODEL CHECK OK: ROBOT'S DH AS REPORTED`. The
fourth row of `get_dh_param` (home offsets) is not added to the joint angles; the robot has already applied it.

**One command per packet.** The controller treats everything that arrives in one network packet as a single command:
two commands sent together get one "function call failed". The app therefore never sends two commands closer than
`send_gap_ms` (5 ms), and asks questions one at a time. MONITOR's "dropped" counter shows packets that still ran
together on the way; a few are harmless. If it climbs quickly, lower `rate_hz` (the app raises `stepNum` to match).
`tools/jaka_diag.cmd` (Windows, double-click) or `tools/jaka_diag.py` checks all of this from a PC, read-only.

| HUD message | What to do |
|---|---|
| `cannot reach 10.5.5.100:10001 (timed out)` | Headset is on the wrong Wi-Fi or the IP is wrong. |
| `... (Connection refused)` | Cabinet still booting, or wrong device at that address. |
| `permission denied - check the control source` | Another device holds control. Check the JAKA App's control source setting. |
| `lost connection to robot (another app took port 10001?)` | Close the JAKA Weld app or other TCP/IP clients, then hold Y. |
| `robot protective stop` / `emergency stop is pressed` | Fix the cause on the robot, release the e-stop, then hold Y. |
| `robot does not answer position requests on port 10001` | Another client holds port 10001, or the cabinet is still booting. |
| `robot position updates stopped (Wi-Fi?)` | Weak or busy Wi-Fi. Move the router closer, or use option B. |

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
`/sdcard/Android/data/com.questjaka.teleop/files/config.txt`. The window's SETTINGS tab covers the common settings. For the
rest, edit the file on a PC and push it back (or use SideQuest's file browser):

```
adb pull /sdcard/Android/data/com.questjaka.teleop/files/config.txt
adb push config.txt /sdcard/Android/data/com.questjaka.teleop/files/config.txt
```

Useful ones: `ws_min` / `ws_max` (workspace box), `joint_min` / `joint_max` / `joint_margin_deg`, `ik_joint_speed_deg_s`, `poll_ms`, `max_lin_speed_mm_s`, `joint_speed_deg_s`, `jog_lin_speed_mm_s`, `jog_rot_speed_deg_s`,
`mirror_model`, `send_gap_ms`, `rate_hz`, `tool_id` (select a calibrated tool frame on connect), `servo_filter`, `watchdog_ms`. Bad lines are ignored, keep their default, and show
as "CONFIG: N ERRORS" in the headset.

## 7. What happens when things go wrong

| Event | Result |
|---|---|
| Trigger released / controller loses tracking / window opened | Robot holds; trigger must be pressed again |
| Jog button released, or the laser slides off it | Robot holds |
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

## Window font

The window text is Roboto (SIL Open Font License, `app/src/main/assets/Roboto-OFL.txt`), packed into a
signed-distance-field atlas `app/src/main/assets/ui_font.sdf` by `tools/make_ui_font.py` (needs numpy, scipy, Pillow,
fontTools). Only needed again to add characters.

## Known limits

- The first headset run is the first real test of the OpenXR layer and of the controller's handling of servo
  filters and mode switching.
- Controllers only (no hand tracking). The text display is basic.
- No collision checking beyond the workspace box and joint limits.

## JAKA Weld (phone + Quest panel app)

`jaka-weld/` holds a separate Android app: a welding pendant for the Zu 7 modelled on the JAKA Welding Kit (jog, teach P1–P9 × S1–S9 seams, run welding-kit template program, monitor). It runs on Android phones/tablets and as a 2D panel app on Quest. It is built by the **Build JAKA Weld APK** workflow; see `jaka-weld/SETUP_GUIDE.md`. Only one of the two apps can control the robot at a time.
