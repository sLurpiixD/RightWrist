# Right Wrist · Kinect v2

This Windows application tracks the right forearm and hand with Kinect v2, calculates wrist pitch and yaw, and sends servo targets to an Arduino Uno. It can run independently or as part of an upper-body robot.

[Academic release v1.0.0](https://github.com/sLurpiixD/RightWrist/releases/tag/v1.0.0) · [Build and calibration](Kinect%20V2%20Joint%20Tracking/README_BUILDS.md) · [Team credits](CREDITS.md)

## First run

1. [Clone and build](#clone-and-build) the Visual Studio solution with Git LFS installed.
2. Start with the serial port disconnected and **Enable Angle Output** unchecked.
3. [Verify pitch and yaw](#verify-pitch-and-yaw) with **Check IK** before connecting the servos.
4. [Check the hardware configuration](#check-the-hardware-configuration) for your controller.

Wrist extension is positive and flexion is negative. The servo target is a command. The software does not measure the robot’s physical wrist angle.

## Team

Kenneth Aldrin C. Contridas developed the wrist software from a template shared by classmates. Charlie C. Reposar Jr. derived the inverse kinematics equations. Rohanne James T. Paquibot designed and fabricated the mechanical wrist. Shan Andrei G. Perez and Xainna Anne Zellenne L. Bascon handled testing and documentation.

See [credits and acknowledgments](CREDITS.md) for the tools and project background.

## Clone and build

Use 64-bit Windows, Git with Git LFS, Visual Studio with the .NET desktop development workload and .NET Framework 4.8 targeting pack, and the Microsoft Kinect for Windows SDK 2.0. The SDK supplies Microsoft.Kinect.dll. Git LFS supplies the Emgu/OpenCV DLLs.

```powershell
git lfs install
git clone https://github.com/sLurpiixD/RightWrist.git
cd RightWrist
git lfs pull
git lfs fsck
```

Open `RightWrist.sln`, select **Release | Any CPU** and build. Start the app with the serial port disconnected and **Enable Angle Output** unchecked. Build output goes to `Kinect V2 Joint Tracking/bin/Demos`. Keep the native DLLs beside the EXE. A missing Microsoft.Kinect reference usually means the SDK is missing or Visual Studio needs reopening after installation. If an Emgu DLL opens as a small text pointer, check the output of `git lfs pull` before rebuilding.

## Verify pitch and yaw

Download either HTML file and open it locally in a browser. Both work offline.

| Tool | Pitch | Yaw | Use |
| --- | --- | --- | --- |
| [Manual calculator](Right-Wrist-Manual-Calculator.html) | acos | acos | Follow the derivation step by step from four joint coordinates |
| [Pose calculator](RightWrist-Calculator.html) | acos | atan2 | Compare neutral and current poses or load a saved CSV |
| Windows GUI (Check IK) | atan2 | atan2 | Inspect a tracked frame |

For the manual calculator, enter the **CURRENT** hand tip, thumb, wrist and elbow coordinates from **Check IK**. Compare the results with **IK (current)** before neutral subtraction. The manual method uses the projected forearm length to compute yaw. When that length is zero, yaw is undefined.

Try the three examples in the pose calculator with a straight neutral reference.

| Pose | θ | Signed pitch | Display angle |
| --- | ---: | ---: | ---: |
| Extension | 60° | +30° | 120° |
| Straight | 90° | 0° | 90° |
| Flexion | 120° | −30° | 60° |

Let A point from wrist to hand tip, B from wrist to thumb, and C from wrist to elbow. The hand normal is **P = A × B**. The calculator measures θ between P and C and computes **pitch = 90° − θ**. The GUI computes the same angle with `atan2(p, Ch)`, where p is the signed component of C along P and Ch is the length of C projected onto the hand plane. Reversing the cross product flips the pitch sign.

Use the current main branch for this correction. The v1.0.0 release is an earlier snapshot.

Choose **Check IK** to capture one frame. Use the **CURRENT** joint coordinates and compare your manual calculation with **IK (current)**. The GUI uses the two-argument arctangent in [Form1.cs](Kinect%20V2%20Joint%20Tracking/kinecttouch/Form1.cs). Search for **Atan2Angles** to inspect the projections and sign convention.

| Reading | Meaning |
| --- | --- |
| IK | Signed angle from the current frame |
| Delta | Current IK minus the captured neutral IK |
| Angle | 90° plus Delta |
| Target | Servo command in degrees |

Use **Set Neutral 90** before comparing Delta or Angle. The controller applies its own calibration and limits. Agreement with a manual calculation checks the arithmetic. Measuring physical wrist accuracy requires an independent reference.

## Connect the wrist to the arm application

| Wrist target | Wire slot (zero-based) | Uno | ESP32-S3 | Mega sketch |
| --- | --- | --- | --- | --- |
| Pitch | 15 | D9 | GPIO4 | D37 |
| Yaw | 16 | D10 | GPIO5 | D38 |

Use one process to own the Kinect body stream and one serial writer per controller. The wrist app's `IkSolver.cs` computes the angles, `RobotConfig.cs` maps them to servo commands, and `SerialLink.cs` encodes the packets. Preserve the wrist solver's calibration and last-valid-pose handling when integrating it into the arm app.

The PlatformIO receivers use 115200 baud, 8N1 and newline-terminated ASCII. An angle frame has this layout:

```text
<A,seq,6,32768,1,A0,...,A16,checksum>
```

Send all 17 integer angle fields. The checksum is the low eight bits of the sum of the sequence (0–255), scope, both masks and all 17 angles. The receiver requires the exact wrist scope and masks shown above. With a separate wrist board, send its wrist frame from the combined app. With one board for the whole arm, the combined firmware must dispatch the appropriate slots and preserve each joint's limits, pin assignments and watchdog behavior. A wider arm mask will be rejected by the standalone wrist firmware.

## Check the hardware configuration

Open the matching PlatformIO folder under `Arduino ino` and run `pio run` to compile. Use `pio device list` to identify the board's COM port. Close any serial monitor before selecting that port in the Windows app. The Uno and ESP32-S3 receivers support the read-only status query `<WRIST?>` followed by a newline.

The 16-tooth servo gear drives the 26-tooth wrist gear. The Uno sends pitch directly after smoothing. Logical 40°, 90° and 160° request the same servo angles. Verify the straight pose, both limits and powered park unloaded after changing gears. Pitch is limited to 40–160° and yaw to 72–130°. Both straight angles default to 90°. The app E-stop and Uno one-second watchdog request 40° logical pitch (40° servo command) and 90° yaw. The first valid frame applies immediately. The ESP32-S3 and Mega use the same limits and park at 40°/72° on timeout. Check these against the assembled wrist's travel and straight-hand position before enabling output. Use an external servo supply with a common controller ground. Kinect can occasionally identify the pinky side as the thumb. Verify tracking with motor output disabled first.

See the [build and calibration notes](Kinect%20V2%20Joint%20Tracking/README_BUILDS.md) for the manual centering and IK calibration sequence.

## License

The [MIT License](LICENSE) covers only the original code and modifications that **sLurpiixD** authored and has the right to license. In mixed-source files, only those portions are covered. The grant excludes the classmates’ starter code, other contributors’ work, and third-party libraries, binaries, and assets.

Copyright (c) 2026 sLurpiixD
