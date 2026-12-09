# JAKA Zu 7 teleop for Meta Quest 3 (native Android, headset only)

```
Quest 3 app  --Wi-Fi, JAKA TCP/IP protocol-->  JAKA Zu 7 controller
  controller tracking, safety limits, 125 Hz servo_p stream    (port 10001 commands, 10000 status)
  virtual Zu 7 over passthrough
```

No PC and no Unity at run time. All safety rules (deadman, speed limits, workspace box, timeouts, glitch
detection, E-STOP) run in the app's own control thread.

## 1. Get the APK (one-time GitHub setup, no software to install)

1. Create a **private** GitHub repository and upload this whole folder to it (web upload or `git push`).
2. GitHub builds it automatically: open the repo's **Actions** tab → latest *Build APK* run.
   It first runs the safety/protocol tests, then builds.
3. When it's green, download **quest-jaka-teleop-apk** at the bottom of the run page and unzip it → `app-debug.apk`.

If the build fails, copy the red error lines from the log and send them to me.

## 2. Sideload

1. Turn on **developer mode** for the headset (Meta Horizon phone app → your headset → Developer mode).
2. Plug the Quest into a PC/Mac by USB-C and accept the "Allow USB debugging" prompt in the headset.
3. Install with any of:
   - **Meta Quest Developer Hub** → drag `app-debug.apk` onto the device panel
   - **SideQuest** → "Install APK file from folder"
   - command line: `adb install -r app-debug.apk`
4. In the headset: App Library → filter **Unknown Sources** → **JAKA Teleop**.

## 3. First run (simulation)

It starts with `sim = 1`: virtual arm only, nothing is sent to a robot. Try both modes, the E-STOP and reset.

| Controller | Button | Action |
|---|---|---|
| Right | **Trigger (hold)** | Deadman. Robot moves only while held. Release = stop. |
| Right | A | Place the robot base at the controller (point it along robot +X). Remembered. |
| Right | B | Switch **Mirror** / **Twin** |
| Right | Grip | Twin: grab the yellow target marker |
| Right | Thumbstick click | Twin: snap the marker back to the robot's tool |
| Left | **X** | **E-STOP** |
| Left | Y (hold 2 s) | Reset after E-STOP / retry connecting |

- **Mirror**: hold the trigger and the robot copies your hand's movement from that moment (like a clutch).
- **Twin**: drag the marker where you want the tool (blue axis = tool direction), then hold the trigger.
- Arm colour: grey = holding, green = moving, red = E-STOP. The controller buzzes while moving.
- Status text floats above your left controller.

## 4. Settings file

On first start the app writes `config.txt` to the headset at
`/sdcard/Android/data/com.questjaka.teleop/files/config.txt`. Edit it on the PC and copy it back:

```
adb pull /sdcard/Android/data/com.questjaka.teleop/files/config.txt
adb push config.txt /sdcard/Android/data/com.questjaka.teleop/files/config.txt
```

(SideQuest's file browser works too.) Restart the app after changing it. Bad lines are ignored, keep their
default, and show as "CONFIG: N ERRORS" in the headset. `log.txt` in the same folder records what happened.

## 5. Real model (meshes)

1. Get the Zu 7 **URDF + STL meshes** from JAKA (their ROS package; ask your distributor if you don't have it).
   If the meshes are `.dae`, export them to `.stl` in Blender first.
2. On a PC with Python 3 + numpy:
   ```
   python tools/urdf_to_meshes.py path/to/jaka_zu7.urdf path/to/jaka_ros_package --out meshes
   adb push meshes /sdcard/Android/data/com.questjaka.teleop/files/
   ```
   The tool warns if the URDF's zero pose doesn't match the DH model; then the meshes would look misplaced.
3. Restart the app. With `show_skeleton = 1` a thin stick arm is drawn over the meshes: they should line up in
   every pose. Set it to 0 afterwards.

## 6. Going to the real robot

1. **Check the protocol file.** I couldn't verify JAKA's exact command names against an official document.
   Compare `app/src/main/cpp/core/jaka_protocol.hpp` with the *JAKA TCP/IP protocol* document for your controller
   version (command names `power_on`, `enable_robot`, `servo_move`, `servo_p`, field `catPosition`, status fields
   `joint_actual_position` / `actual_position`) and whether angles are degrees (`jaka_angle_unit` in config.txt).
   Fix anything that differs and push again; GitHub rebuilds the APK.
2. On the JAKA controller, enable TCP/IP remote control (see your controller manual).
3. Network: put the robot (wired) and the Quest on a **dedicated 5 GHz router** close to the robot.
   Wi-Fi dropouts stop the robot (E-STOP after `status_timeout_s`), so a busy office network will be frustrating.
4. In config.txt: `sim = 0`, `robot_ip = ...`, tighten `ws_min` / `ws_max` to your cell, keep
   `max_lin_speed_mm_s` at 100 or less for the first tests.
5. First run: someone at the **physical e-stop**, nobody in reach, robot well inside its workspace.
   The app powers on and enables the robot, enters servo mode at its current pose and holds.
   Check `log.txt`: every non-servo reply from the controller is written there.
6. If the log shows a DH warning: expected when a tool offset is set; otherwise fix `dh1`..`dh6` (display only).

## What happens when things go wrong

| Event | Result |
|---|---|
| Trigger released / controller loses tracking / headset menu opened | Robot holds; trigger must be pressed again |
| App paused, crashed or headset taken off | No commands for `timeout_s` → robot holds |
| Robot status stops arriving (Wi-Fi) | E-STOP: robot leaves servo mode |
| Controller rejects a command, robot e-stop or protective stop | E-STOP, message shown |
| Hand tracking jumps more than `max_jump_mm` | Ignored, trigger must be re-pressed |
| App closed | Robot leaves servo mode, program stopped |

The robot's own hardware e-stop and safety settings remain the real backstop.

## Tests (also run by GitHub before every build)

```
cd tests
g++ -std=c++17 -O2 -pthread -I../app/src/main/cpp/core test_core.cpp ../app/src/main/cpp/core/robot.cpp -o t && ./t
g++ -std=c++17 -O2 -Istubs -I../app/src/main/cpp/core -I../app/src/main/cpp/app test_app_math.cpp -o m && ./m
python3 test_urdf_to_meshes.py
```

`test_core` runs the control loop against a fake JAKA controller over real network sockets.

## Known limits

- Built and tested here only up to the Android/OpenXR layer; the first headset run is the first real test of it.
- Controllers only (no hand tracking). Text display is basic.
- Speed is limited, acceleration is not beyond what the controller's servo filter does.
- No collision checking beyond the workspace box.

---

## JAKA Weld (phone + Quest panel app)

`jaka-weld/` holds a separate Android app: a welding pendant for the Zu 7 modelled on the JAKA Welding Kit (jog, teach P1–P9 × S1–S9 seams, run welding-kit template program, monitor). It runs on Android phones/tablets and as a 2D panel app on Quest. It is built by the **Build JAKA Weld APK** workflow; see `jaka-weld/SETUP_GUIDE.md`.
