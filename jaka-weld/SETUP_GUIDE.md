# JAKA Weld: Android welding pendant for the JAKA Zu 7

An Android app that does on a phone or tablet what the JAKA welding control stick and the welding-kit screens in Coboπ do. You can jog the torch, record the safe, start, mid and end points for up to 9 programs × 9 seams, set the weld tasks, and start or stop welds. It connects to the controller using the JAKA TCP/IP Control Protocol V3.

---

## 1. How it works

```
 Android app ──TCP 10001 (JSON commands)──►  JAKA controller ──► Zu 7 arm
     ▲        ◄─TCP 10000 (status stream)──        │
     │                                             ▼
     │                              Welding kit (Coboπ JCApp, licensed)
     │                                             │ Modbus / hardwire
     └── taught points + task numbers ──►   template program ──► welder (arc, gas, wire)
         (user-defined system variables)
```

* **Port 10001** carries commands: power, enable, jog, moveL/moveC, load/run/pause/stop program, set DO, and read/write user-defined system variables. Only one client can hold this port. A second client takes it over from the first, but the Coboπ app can stay connected.
* **Port 10000** is the controller's status stream (pose, joints, enable, E-stop, IO, errors). The app shows it live.
* There are two ways to weld:
  * **Direct IO (default, no Coboπ needed):** the app moves the torch and switches a hardwired welder through the cabinet's digital I/O. See section 3A.
  * **JAKA welding kit:** the kit's commands (arc start, weaving, multi-pass, seam tracking) are not part of the TCP/IP protocol and only run inside a Coboπ program. The app writes the taught seam into system variables and runs a **template program** on the controller. See section 3B.

## 2. What the app does

| Welding kit / control stick | In the app |
|---|---|
| Motion joystick, Linear/Rotation, speed ± | **Jog** tab: Base/Tool/Joint, Linear/Rotation, hold-to-jog or 0.1/1/5 steps, speed ± |
| P / S selectors (1–9) | P1–P9 and S1–S9 selectors on the Teach and Weld tabs |
| Safe 1 / Weld start / mid / end / Safe 2 buttons | **Teach** tab, "Record" button for each point (stores the torch-tip pose), plus "Go" to move to it |
| Weld enable (dry run / weld) | **Weld** tab: DRY RUN / WELD MODE switch, passed to the program as `wp_dry_run` |
| Start / Pause / Stop | Run this seam, Run all seams, Pause, Resume, and a STOP button on every screen |
| Program / JOB welding tasks, weaving task | Per-seam task numbers and weld speed |
| Wire feed / retract, gas test | Hold buttons (hardwired welders, set the DO outputs in Setup) |
| Monitoring | **Monitor** tab: state, pose, DI/DO, log |
| — | **Path check**: drives the taught path with no program and no arc |

Weld parameters such as current, voltage, wire speed, arc start/end delays, weave pattern and width are kept in the welding kit's task tables. Up to 50 tasks are allowed of each kind. The app picks the task numbers. It does not copy the kit's parameter screens.

## 3A. Direct IO welding: no Coboπ, everything from the app or headset

Choose this in **Setup → How the welder is controlled → Direct IO**. It is the default. You don't need Coboπ, the welding kit, variables or a template program. The app moves the torch, and it switches the welder on and off through the control cabinet's digital I/O.

### What you need
* A MIG/MAG welder with a **hardwired robot or automation interface**: an arc-start (torch trigger) input, and ideally an "arc OK / current flowing" output. Many industrial welders have this as an option card. A manual welder can work by wiring a relay across the torch-trigger contacts.
* Relays/wiring from the JAKA cabinet DO and DI terminals (24 V) to the welder interface. Use the cabinet I/O pinout in the Hardware User Manual, and the welder's interface manual.

| Signal | Cabinet IO | Purpose |
|---|---|---|
| Arc start | DO (via relay) | Welder trigger: on = weld |
| Gas valve | DO (optional) | Pre-flow / post-flow, if the welder doesn't handle gas itself |
| Arc OK | DI | Welder says current is flowing. The app waits for it before moving, and stops if it drops |
| Wire speed / voltage | AO 0–10 V (optional) | Only if the welder has analog command inputs. Otherwise set them on the welder |

Enter the channel numbers under **Setup → Direct IO welder wiring**, then use **Monitor** and the Jog tab's **Gas test** button to check the outputs. Check them first with the welder **switched off**, or with a test lamp in place of the welder.

### Sequence per seam
Safe point 1 → approach start → gas pre-flow → **arc start** → wait for arc OK → dwell → weld move at weld speed → crater fill → **arc off** → gas post-flow → retract to safe point 2.

In DRY RUN the arc and gas outputs stay off, and the torch only moves along the seam.

### Fail-safes in the app
* STOP, any error, E-stop, protective stop, a lost arc-OK signal, lost robot status, or the app going to the background (headset off, Meta button) all switch **arc, gas and wire outputs off** and stop motion.
* If the command link has dropped, the app reconnects once and retries switching the outputs off.

### ⚠️ The hardware interlock you must add
The arc is switched by an output the app sets over Wi-Fi. If the Wi-Fi drops completely mid-weld, the controller's network watchdog stops the robot. But the JAKA V3 controller **does not switch outputs off** when the link is lost, so the arc could keep burning in one spot. You must therefore:
1. **Wire the arc-start relay through the robot E-stop / safety circuit**, so the robot or cabinet E-stop always cuts the welder trigger. Use a safety-rated relay, not just a software output.
2. Keep a **physical E-stop within reach** of whoever is wearing the headset, or have a second person on it.
3. Use a welder that stops the arc when the trigger opens. Its own "trigger lost" behaviour is your last line of defence.

Weld only with proper PPE, screens, fume extraction and fire watch, like any robotic welding cell. Wearing a headset doesn't protect your eyes from the arc if the passthrough cameras are your only view. Keep a welding-grade screen between you and the arc.

---

## 3B. Controller setup for the JAKA welding kit (only if you have Coboπ + licence)


### 3.1 Requirements (from the Welding Kit manual)
* Controller 1.7.2.40 or later (x64), Coboπ 2.1.4 or later, welding kit v3_1_6 installed, switched on in JCApp and **licensed**
* Welder connected (Modbus or hardwire) and showing "communication normal" in Device Configuration
* Torch TCP calibrated with the six-point method (average error ≤ 1 mm for touch sensing)
* Program/JOB, weaving and other task tables set up in the welding kit

### 3.2 Create the user-defined system variables
In Coboπ, create these **user-defined system variables**. The names must match the app's prefix (default `wp_`) exactly. **All of them are type Number.**

| Names | Meaning |
|---|---|
| `wp_safe1_x` `wp_safe1_y` `wp_safe1_z` `wp_safe1_rx` `wp_safe1_ry` `wp_safe1_rz` | Safe point 1 (mm, degrees, torch TCP) |
| the same six for `wp_start_…`, `wp_mid_…`, `wp_end_…`, `wp_safe2_…` | Weld start, weld mid (arc seams), weld end, safe point 2 |
| `wp_arc` | 1 = arc seam (MoveC through mid), 0 = straight |
| `wp_weld_task` | JOB task (JOB mode) or arc-start + weld task (Program mode) |
| `wp_arc_end_task` | Arc-end task (Program mode) |
| `wp_weave_task` | Weaving task, 0 = no weave |
| `wp_speed` | Weld travel speed, mm/s |
| `wp_dry_run` | 1 = dry run (no arc), 0 = weld |
| `wp_prog`, `wp_seam` | P and S numbers |

That makes 38 variables, all numbers, each starting at 0. In the template program, build each point from its six numbers (for example with a calculate/pose block: `[wp_start_x, wp_start_y, wp_start_z, wp_start_rx, wp_start_ry, wp_start_rz]`) before using it in MoveJ, MoveL or MoveC.

**Check it from the app:** Weld tab → **Check variables**. The app asks the controller for every variable and lists any that are missing or the wrong type. Weld runs do the same check before anything moves.

> Optional: Setup → turn off "Write poses as 6 numbers" to use five **Pose** variables (`wp_safe1` … `wp_safe2`) instead. The TCP/IP manual doesn't document the value format for pose variables, and the SDK manual says pose variables hold rotations in **radians**. Only use this mode after checking with Check variables and a Path check.

### 3.3 Build the template program `weld_template.jks`
In Programming, open **Extend** and filter by `jaka_welding_kit`:

```
1  IF wp_dry_run == 1
       Switch Welding Mode → Dry run
   ELSE
       Switch Welding Mode → Weld
2  MoveJ   → wp_safe1
3  MoveL   → wp_start                          (approach speed)
4  JOB Welding – Arc Start   (task = wp_weld_task)
       [Program mode: Program Welding – Arc Start, arc start task = wp_weld_task, welding task = wp_weld_task]
5  IF wp_weave_task > 0 → Activate Weaving Weld (task = wp_weave_task)
6  IF wp_arc == 1 → MoveC via wp_mid to wp_end, speed wp_speed
   ELSE          → MoveL to wp_end,             speed wp_speed
7  IF wp_weave_task > 0 → Deactivate Weaving Weld
8  JOB Welding – Arc End
       [Program mode: Program Welding – Arc End, arc end task = wp_arc_end_task]
9  MoveL   → wp_safe2
```

**Check this first:** the manual describes typing numbers into the task fields of the welding-kit blocks. It only says outright that the Timed Wire Feed block accepts a dragged-in variable. If a block won't take `wp_weld_task` or `wp_weave_task`, use an IF/ELSE chain on the variable with fixed task numbers in each branch, or keep one template per task set. Touch sensing, laser seam finding/tracking and multi-pass blocks can go into the same template as needed.

Save it, then enter the same file name in the app's Setup. Trajectory files use the prefix `track/`.

## 4. Network
* The phone or tablet must be on the same subnet as the control cabinet. The default robot IP in the manuals is 192.168.0.10. The welder and laser tracker share that subnet.
* For field use, a small Wi-Fi access point on the cabinet LAN works well. Wired USB-C Ethernet works too.
* On connect, the app sets the controller's network-exception handling to **stop the program** if the link drops (Setup, "Network watchdog ms").
  Per the V3 protocol, this handler stops motion but **does not yet switch DOs off**. That is the reason the app never drives the arc output directly.

## 5. First-run checklist (direct IO)
1. Use the control stick to power up the cabinet, power on and enable the robot, then **lock** the stick (orange) so the app can control it.
2. Join the cabinet Wi-Fi from the phone or headset. In Setup, enter the IP (usually 10.5.5.100) and press **Connect**.
3. Jog: check each axis at low speed. Releasing the button must stop the motion.
4. Setup → Direct IO welder wiring: enter the arc-start DO, gas DO and arc-OK DI. With the **welder switched off**, press **Gas test** and check the output lights on the cabinet.
5. Teach: on P1 S1, record Safe 1, Start, End and Safe 2.
6. Weld: run **Path check**, then **Run this seam** in DRY RUN, and watch the torch follow the seam.
7. Test the hardware interlock: press the E-stop and confirm the welder trigger drops.
8. Only then, with PPE, screens and fume extraction in place, switch to WELD MODE.

## 6. Safety
* The **hardware E-stop** on the cabinet or teach pendant is the primary stop. Keep it within reach. The app's STOP button is a software stop sent over Wi-Fi.
* Hold-to-jog stops when you release the button and when the app goes to the background. The controller watchdog stops the program if the link drops.
* Weld mode needs a deliberate switch and shows a red banner. Dry run is the default each time the app starts.
* Only one client may control port 10001. Don't run a second copy of this app or the Quest teleop app against the same robot at the same time.

## 7. Building the APK
* **GitHub Actions**: this app lives in `jaka-weld/` in the `kingdonk-ops/Jaka` repo. Any push that changes `jaka-weld/**` runs **Build JAKA Weld APK (phone + Quest)** (`.github/workflows/build-weld-apk.yml`). Open the repo's **Actions** tab, select the run, and download the **jaka-weld-apk** artifact (a zip containing `app-debug.apk`). You can also start a build by hand with "Run workflow".
* **Android Studio** (Ladybug or newer): File → Open → the `jaka-weld` folder, then Run, or Build → Build APK(s).
* The same APK installs on Android phones/tablets (Android 10+) and on Meta Quest.

## 8. Running on a Meta Quest headset
The app runs on Quest as a **2D panel app** (a floating window), not an immersive VR app. It works alongside passthrough, so you can see the robot while you jog and teach.
1. Turn on Developer Mode for the headset (Meta Horizon phone app → Devices → Developer mode).
2. Connect the headset to a PC with USB-C and accept "Allow USB debugging" in the headset.
3. Install with Meta Quest Developer Hub (drag the APK in) or `adb install -r app-debug.apk`.
4. In the headset, open **Library → Unknown Sources → JAKA Weld**.
5. Connect the Quest's Wi-Fi to the robot network, the same subnet as the cabinet.

Using it on Quest:
* Point the controller ray at a button and **hold the trigger** to jog. Release the trigger and the robot stops. A pinch-and-hold with hand tracking works the same way.
* The panel opens at 1024 × 720 dp and can be resized. All buttons are at least 48 dp, Meta's minimum hit target.
* Taking the headset off, or pressing the Meta button, pauses the app, which stops any active jog.
* Your Quest teleop app and this app both use port 10001. Only one of them can control the robot at a time, so close one before connecting the other.

## 9. Source map
| File | Purpose |
|---|---|
| `net/JakaClient.kt` | Port 10001 JSON command client (brace-framed, one request at a time) |
| `net/StatusStream.kt` | Port 10000 status listener with auto-reconnect |
| `data/Models.kt` | Programs, seams, points, settings, persistence |
| `WeldViewModel.kt` | Connect, jog, teach, path check, template runner, STOP |
| `ui/Screens.kt` | Setup / Jog / Teach / Weld / Monitor tabs |
