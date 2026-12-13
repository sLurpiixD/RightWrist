# Kinect v2 right wrist

This Windows application tracks the right forearm and hand and sends two servo targets, wrist pitch and wrist yaw. Use it as the wrist component of a larger arm controller.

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

The Uno uses 16:16 pitch gears (1:1). The Uno maps logical pitch 15–165° to servo commands 50–140° after smoothing. Each 10° of logical travel commands 6° of servo travel. Logical 90° now commands 95° and 120° commands 113°. Recheck the straight-hand calibration. The 50° lower limit is provisional. Inspect the mechanism before powered testing. Do not apply the 26:16 Mega correction. Pitch is limited to 15–165° and yaw to 70–135°. The app E-stop and Uno one-second watchdog request 15° logical pitch (50° servo command) and 90° yaw. The first valid frame applies immediately. The separate ESP32-S3 firmware still allows yaw 65–140° and parks at 15°/65° on timeout. Check these against the assembled wrist's travel and straight-hand position before enabling output. Use an external servo supply with a common controller ground. Kinect can occasionally identify the pinky side as the thumb. Verify tracking with motor output disabled first.

See the [build and calibration notes](Kinect%20V2%20Joint%20Tracking/README_BUILDS.md) for the manual centering and IK calibration sequence.
