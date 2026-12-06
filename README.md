# L2 Viewer

A native macOS app (Swift, SwiftUI, Metal) for capturing and viewing point clouds from the
[Unitree 4D LiDAR L2](https://www.unitree.com/L2/).

The first version does the following:

- connects to the L2 over Ethernet (UDP), with no ROS and no Unitree C++ SDK needed
- shows a live preview of the incoming points
- runs a timed **scan**: it collects every point for 5–60 s while the lidar stays still
- shows the cloud in an orbitable 3D view with **rainbow false colour** by height, distance or intensity
- exports scans to **PLY**, which CloudCompare, MeshLab, Open3D and Blender can open, and re-opens PLY files
- includes `l2probe`, a command-line tool for testing the connection without the GUI

Requirements: **macOS 15 Sequoia or later**, and **Xcode 16 or later** (or the Command Line
Tools for Xcode 16 or later). The app builds with SwiftPM, so there is no Xcode project to open.

---

## 1. Connect the lidar to your Mac

### What's in the box / what you need

| Item | Purpose |
|---|---|
| L2 lidar + its cable harness | The harness splits into a **DC barrel (3.5 × 1.35 mm) power plug**, an **RJ45 Ethernet** plug and a 4‑pin serial plug |
| 12 V DC power adapter (included) | Powers the lidar. The Ethernet and serial lines **do not** carry power |
| Ethernet port on the Mac | Most Macs need a **USB‑C / Thunderbolt to Ethernet adapter** |
| Ethernet cable | Use a direct cable from the lidar to the Mac. You don't need a switch |

From the factory the L2 runs in **Ethernet mode**, with these settings:

| | IP address | UDP port |
|---|---|---|
| Lidar | `192.168.1.62` | `6101` (receives commands) |
| Host computer (your Mac) | `192.168.1.2` | `6201` (receives point / IMU data) |

The lidar **sends its data to 192.168.1.2:6201**, so your Mac's Ethernet adapter must use that address.

### Steps

1. **Plug in the hardware.** Connect the harness's RJ45 plug to the Mac's Ethernet adapter. Then
   plug the 12 V adapter into the harness's DC jack. The lidar should start spinning within a few
   seconds; you'll hear and feel it.
2. **Give the Mac's Ethernet adapter a static IP.**
   - Open *System Settings › Network*, then pick the Ethernet adapter (for example "USB 10/100/1000 LAN"
     or "Thunderbolt Ethernet") › **Details… › TCP/IP**.
   - Set *Configure IPv4* to **Manually**:
     - IP Address: `192.168.1.2`
     - Subnet Mask: `255.255.255.0`
     - Router: leave this empty
   - Click **OK**. Wi‑Fi can stay on for internet access as long as your Wi‑Fi network is
     **not** also 192.168.1.x. If it is, see *Troubleshooting* below.

   You can also do this in Terminal:
   ```bash
   networksetup -listallnetworkservices
   ```
   ```bash
   sudo networksetup -setmanual "USB 10/100/1000 LAN" 192.168.1.2 255.255.255.0
   ```
   (Replace the service name with the one the first command lists for your adapter.)
3. **Check that the lidar responds:**
   ```bash
   ping 192.168.1.62
   ```
4. **Check that data arrives** with the command-line probe. It builds on the first run:
   ```bash
   scripts/probe.sh
   ```
   The probe prints one line per second of the form
   `[  1s] datagrams … point pkts … imu pkts … points …`. Each point packet holds up to 300
   samples, so at about 64 k points/s expect roughly 200 point packets per second, plus IMU
   packets. It also prints a few sample XYZ points.
5. **Allow local network access.** The first time L2 Viewer (or Terminal running `l2probe`)
   talks to the lidar, macOS Sequoia asks whether it may access devices on your local network.
   Click **Allow**. If you missed the prompt, turn it on in *System Settings › Privacy &
   Security › Local Network*. If the macOS firewall is on, also allow incoming connections for L2Viewer.

> **Serial / USB mode.** The L2 can also stream over its 4‑pin UART plug, using a USB‑to‑serial
> converter at 4,000,000 baud. This app only supports **Ethernet**, which is the factory default
> and the faster link. If someone switched your unit to serial mode (work mode bit 3), switch it
> back with Unitree's *Unilidar 2* PC software. See the
> [Unilidar 2 user manual](https://oss-global-cdn.unitree.com/static/Unilidar%202%20User%20Manual.pdf).

---

## 2. Build and run

Clone the repo on the Mac, then:

```bash
scripts/build.sh
```
```bash
scripts/run.sh
```

| Script | What it does |
|---|---|
| `scripts/build.sh [release\|debug]` | `swift build`, then assembles and ad‑hoc signs `build/L2Viewer.app`; also copies `build/l2probe` |
| `scripts/run.sh [--console] [--no-build]` | Builds, then opens the app. `--console` runs it in the foreground so log output appears in the terminal |
| `scripts/probe.sh [args]` | Command-line connection test (see `--help`) |
| `scripts/test.sh` | Runs the `LidarKit` unit tests (needs the full Xcode, because XCTest isn't in the Command Line Tools) |
| `scripts/clean.sh` | Deletes `.build/` and `build/` |

You can also run `swift run L2Viewer` directly during development, or open `Package.swift` in Xcode.

Optional environment variables for `build.sh`: `BUNDLE_ID`, `VERSION` and `BUILD_NUMBER`.

The app is ad‑hoc signed and not notarized. Because you build it locally, Gatekeeper doesn't
quarantine it. If you copy it to another Mac, right-click › Open the first time you launch it.

---

## 3. Using the app

1. Click **Connect** in the sidebar. The defaults match the factory settings. The status dot
   turns green ("Streaming") and the live preview fills in.
2. Put the lidar somewhere stable, choose a **Duration** and click **Start Scan**. The L2 uses a
   non‑repetitive scan pattern, so a longer scan gives a denser cloud (about 64 k points/s, so a
   10 s scan is about 600 k points).
3. When the scan finishes, the view switches to **Scan**. Use the toolbar's *Live / Scan*
   control to switch between the live view and the scan.
4. **Navigate the 3D view:**
   - drag to orbit
   - right‑drag, ⌥‑drag or ⇧‑drag to pan
   - scroll or pinch to zoom
   - double‑click or press **F** to frame the whole cloud
5. **Display** settings: *Colour by* height, distance or intensity (Turbo rainbow colour map,
   with the range clipped to the 2nd–98th percentile), point size, a 1 m ground grid, and axes
   (X red, Y green, Z blue). The *Range filter* discards returns closer or farther than the
   limits you set. Use it to remove hits on the mount or on far‑away clutter.
6. **Export PLY…** saves the scan as a binary PLY with float `x y z intensity`, in metres, in the
   lidar frame.
7. **Load Demo Cloud** shows a synthetic room, so you can try the viewer without the hardware.

**Coordinate frame** (from Unitree's SDK): the origin is the centre of the lidar's bottom
mounting face, **+X points away from the cable outlet**, +Y is 90° counter‑clockwise from X, and
**+Z is up**.

---

## 4. Troubleshooting

| Symptom | Fix |
|---|---|
| "No data yet" / probe prints zeros | Is the lidar powered and spinning? Is the Ethernet adapter set to `192.168.1.2/24`? Does `ping 192.168.1.62` work? Is Local Network permission granted? |
| `cannot bind UDP port 6201` | Another program is already using the port. This could be a second L2Viewer, `l2probe`, or Unitree's tools. Quit it and retry. |
| Your home/office network is also `192.168.1.x` | Turn Wi‑Fi off while you use the lidar, or use Unilidar 2 to change the lidar's IP to another subnet (for example lidar `192.168.123.62`, host `192.168.123.2`). Then set the Mac to the new host IP and enter the new lidar IP in the sidebar. |
| Lidar isn't spinning but is powered | It may have been left in standby. Click **Start motor**, or run `scripts/probe.sh --start`. |
| Cloud looks sparse | Scan for longer. The pattern fills in over time. |

---

## 5. Project layout

```
Package.swift                 SwiftPM manifest (macOS 15+)
Sources/LidarKit/             Device + data layer (Foundation only, reusable)
  Protocol.swift              L2 wire protocol: framing, CRC, packet decoding, polar→XYZ
  PacketFramer.swift          Splits a byte stream into validated packets
  LidarConnection.swift       UDP socket, receive thread, commands (start/stop motor…)
  CaptureBuffer.swift         Thread-safe live ring buffer + scan accumulation + stats
  PointCloud.swift            Point / cloud types, bounds, colour-range statistics
  PLY.swift                   PLY export / import
  DemoScene.swift             Synthetic test cloud
Sources/L2Viewer/             SwiftUI app
  L2ViewerApp.swift           App entry, menus
  LidarSession.swift          App model (connection, scan, files)
  ContentView.swift           Sidebar + viewer
  Rendering/                  Metal renderer, orbit camera, shaders
Sources/l2probe/              Command-line connection tester
Tests/LidarKitTests/          Unit tests for protocol + PLY
Resources/Info.plist          App bundle Info.plist template
scripts/                      build / run / probe / test / clean
docs/protocol.md              Notes on the L2 packet format
```

## 6. Ideas for next iterations

- IMU‑based motion compensation and handheld mapping (for example feed the points and IMU into a
  LiDAR‑inertial odometry such as Unitree's `point_lio_unilidar`)
- Voxel down‑sampling, outlier removal, ground‑plane fitting and measurements
- Recording and playback of raw packet streams
- Work‑mode configuration (wide 192° FOV, 2D mode, power‑on standby) and IP configuration from the app
- Exporting to LAS/LAZ and E57
