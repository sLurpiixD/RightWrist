# Right Wrist build

Open `RightWrist.sln` in the workspace root and build with Visual Studio. Press F5 to start the Right Wrist demo. Release output is in `Kinect V2 Joint Tracking\bin\Demos\head_control_RightWrist.exe`.

The Kinect tracks the right shoulder, elbow, wrist and hand. Extend the right arm sideways until calibration completes. If tracking drops out, wrist pitch and yaw hold their last values. Use **Record IK range** to measure travel and set mechanical limits before enabling output.

The Mega uses D37 for wrist pitch and D38 for wrist yaw. The PC preserves the original serial frame layout with wrist channels 15 and 16. The wrist sketch waits for a valid right-wrist angle frame before attaching either servo. E-stop and the one-second serial watchdog act on the wrist pair. Use an external servo supply and common ground.

For the ESP32-S3 DevKitC-1 N16R8, open `Arduino ino/Kinect_Servo_Controller_Platform` in PlatformIO. Use the USB-to-UART port and select its COM port at 115200 baud in the Right Wrist app. Close the PlatformIO serial monitor before connecting the app. The firmware assigns wrist pitch to GPIO4 and yaw to GPIO5. Both signals stay idle until a valid wrist angle frame arrives. The one-second watchdog targets the original 0-degree neutral. Verify mechanical travel and neutral before powering the servos. Use an external servo supply with its ground connected to ESP32 GND.

For positioning before Kinect tracking, connect the controller and select **Manual servo calibration** on the servo tab. Enter absolute pitch and yaw in whole degrees within the applied servo limits, then click **Move and hold**. Editing an input takes effect on the next click. The controller holds the last applied pair while manual mode is active. Ending manual mode stops the stream and the one-second watchdog targets neutral. Enable angle output separately to start Kinect control. The first PWM target after controller startup is applied immediately. Use verified mechanical limits and start with the linkage unloaded.

Keep the Emgu CV 2.4.9 native x64 dependencies beside the executable. Runtime UI styling is in Form1.Theme.cs. The custom 3D view is created at runtime to preserve the WinForms designer.
