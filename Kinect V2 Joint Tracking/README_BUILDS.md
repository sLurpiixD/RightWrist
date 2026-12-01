# Right Wrist build

Open `RightWrist.sln` in the workspace root and build with Visual Studio. Press F5 to start the Right Wrist demo. Release output is in `Kinect V2 Joint Tracking\bin\Demos\head_control_RightWrist.exe`.

The Kinect tracks the right shoulder, elbow, wrist and hand. Extend the right arm sideways until calibration completes. If tracking drops out, wrist pitch and yaw hold their last values. Use **Record IK range** to measure travel and set mechanical limits before enabling output.

The Mega uses D37 for wrist pitch and D38 for wrist yaw. The PC preserves the original serial frame layout with wrist channels 15 and 16. The wrist sketch waits for a valid right-wrist angle frame before attaching either servo. E-stop and the one-second serial watchdog act on the wrist pair. Use an external servo supply and common ground.

Keep the Emgu CV 2.4.9 native x64 dependencies beside the executable. Runtime UI styling is in Form1.Theme.cs. The custom 3D view is created at runtime to preserve the WinForms designer.
