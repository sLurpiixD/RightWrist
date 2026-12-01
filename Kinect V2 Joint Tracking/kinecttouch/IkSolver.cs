using System;
using System.Numerics;
using Microsoft.Kinect;

namespace head_control
{
    /// <summary>Validated 3D positions of the joints used by the IK chains.</summary>
    public sealed class BodySnapshot
    {
        public Vector3 ShoulderR;
        public Vector3 ElbowR;
        public Vector3 WristR;
        public Vector3 HandR;

        // Per-joint validity. A missing joint must never invalidate the whole body.
        public bool ShoulderRValid;
        public bool ElbowRValid;
        public bool WristRValid;
        public bool HandRValid;

        /// <summary>True when every joint needed for a stable T-pose calibration is tracked exactly.</summary>
        public bool CalibrationReady;

        public bool RightArmValid
        {
            get { return ShoulderRValid && ElbowRValid && WristRValid && HandRValid; }
        }

        public bool IsCalibrationPose()
        {
            Vector3 upper = ElbowR - ShoulderR;
            Vector3 forearm = WristR - ElbowR;
            float length = upper.Length() + forearm.Length();
            Vector3 span = WristR - ShoulderR;
            return RightArmValid && length > 0.1f &&
                   Math.Abs(span.X) > 0.8f * length &&
                   Math.Abs(upper.Y) < 0.25f * length &&
                   Math.Abs(span.Y) < 0.25f * length;
        }

        public static BodySnapshot FromBody(Body body)
        {
            if (body == null)
                return null;
            BodySnapshot s = new BodySnapshot();
            bool shoulder, elbow, wrist, hand;
            s.ShoulderRValid = TryGetJoint(body, JointType.ShoulderRight, out s.ShoulderR, out shoulder);
            s.ElbowRValid = TryGetJoint(body, JointType.ElbowRight, out s.ElbowR, out elbow);
            s.WristRValid = TryGetJoint(body, JointType.WristRight, out s.WristR, out wrist);
            s.HandRValid = TryGetJoint(body, JointType.HandRight, out s.HandR, out hand);
            s.CalibrationReady = s.RightArmValid && shoulder && elbow && wrist && hand;
            return s.ShoulderRValid && s.ElbowRValid ? s : null;
        }

        private static bool TryGetJoint(Body body, JointType type, out Vector3 value, out bool exactlyTracked)
        {
            Joint joint = body.Joints[type];
            exactlyTracked = joint.TrackingState == TrackingState.Tracked;
            if (joint.TrackingState == TrackingState.NotTracked)
            {
                value = Vector3.Zero;
                return false;
            }

            value = ToVector(joint);
            return IsFinite(value);
        }

        private static Vector3 ToVector(Joint joint)
        {
            return new Vector3(joint.Position.X, joint.Position.Y, joint.Position.Z);
        }

        private static bool IsFinite(Vector3 v)
        {
            return !float.IsNaN(v.X) && !float.IsInfinity(v.X) &&
                   !float.IsNaN(v.Y) && !float.IsInfinity(v.Y) &&
                   !float.IsNaN(v.Z) && !float.IsInfinity(v.Z);
        }

        /// <summary>
        /// Exponential blend of two poses, used for optional PC-side smoothing.
        /// t = 0 keeps the old pose, t = 1 jumps to the new pose.
        /// </summary>
        public static BodySnapshot Lerp(BodySnapshot from, BodySnapshot to, float t)
        {
            if (to == null)
                return from;
            if (from == null)
                return to;

            BodySnapshot s = new BodySnapshot();
            s.ShoulderR = Blend(from.ShoulderR, from.ShoulderRValid, to.ShoulderR, to.ShoulderRValid, t);
            s.ElbowR = Blend(from.ElbowR, from.ElbowRValid, to.ElbowR, to.ElbowRValid, t);
            s.WristR = Blend(from.WristR, from.WristRValid, to.WristR, to.WristRValid, t);
            s.HandR = Blend(from.HandR, from.HandRValid, to.HandR, to.HandRValid, t);

            s.ShoulderRValid = to.ShoulderRValid;
            s.ElbowRValid = to.ElbowRValid;
            s.WristRValid = to.WristRValid;
            s.HandRValid = to.HandRValid;
            s.CalibrationReady = to.CalibrationReady;
            return s;
        }

        private static Vector3 Blend(Vector3 from, bool fromValid, Vector3 to, bool toValid, float t)
        {
            if (!toValid)
                return from;
            if (!fromValid)
                return to;
            return Vector3.Lerp(from, to, t);
        }

        public Vector3[] ToArray()
        {
            return new Vector3[]
            {
                ShoulderR, ElbowR, WristR, HandR
            };
        }

        public bool[] ToValidityArray()
        {
            return new bool[]
            {
                ShoulderRValid, ElbowRValid, WristRValid, HandRValid
            };
        }
    }

    public sealed class IkResult
    {
        public float[] Angles;
        public bool ReachOk;
    }

    /// <summary>
    /// Analytic right-arm solver. Link lengths are the raw Kinect distances
    /// from the calibration pose (metres), so no scaling is applied.
    /// </summary>
    public sealed class IkSolver
    {
        private static readonly Vector3 WorldUp = new Vector3(0f, 1f, 0f);
        private static readonly Vector3 WorldRight = new Vector3(1f, 0f, 0f);

        private sealed class ChainFrame
        {
            public Vector3[] Axes;
            public int[] Origins;
        }

        private bool _calibrated;
        private BodySnapshot _neutral;
        private ChainFrame _armR;

        public bool IsCalibrated
        {
            get { return _calibrated; }
        }

        public void Calibrate(BodySnapshot s)
        {
            if (s == null)
                return;

            _neutral = s;
            _armR = BuildArm(s.ShoulderR, s.ElbowR, s.WristR, s.HandR);
            _calibrated = true;
        }

        public IkResult Solve(BodySnapshot current, float[] previous, out bool reachOk)
        {
            IkResult result = new IkResult();
            result.Angles = previous != null ? (float[])previous.Clone() : NeutralAngles();
            reachOk = false;
            if (!_calibrated || current == null)
                return result;

            reachOk = current.RightArmValid && SolveArm(current, result.Angles, _armR);
            result.ReachOk = reachOk;
            return result;
        }

        public static float[] NeutralAngles()
        {
            float[] angles = new float[RobotConfig.ServoCount];
            for (int i = 0; i < angles.Length; i++)
                angles[i] = RobotConfig.Servos[i].Neutral;
            return angles;
        }

        /// <summary>
        /// Forward-kinematics reconstruction of the solved model. Each chain is
        /// anchored to the live body root so the solved skeleton can be compared
        /// directly with the Kinect skeleton in the 3D view.
        /// </summary>
        public Vector3[] ForwardKinematics(float[] angles, BodySnapshot current)
        {
            if (!_calibrated || angles == null || current == null)
                return null;

            return Forward(BuildAnchoredArmPoints(current), _armR.Axes, _armR.Origins,
                           new int[] { 10, 11, 12, 13, 14, 15, 16 }, angles);
        }

        private Vector3[] BuildAnchoredArmPoints(BodySnapshot current)
        {
            Vector3 neutralShoulder = _neutral.ShoulderR;
            Vector3 neutralElbow = _neutral.ElbowR;
            Vector3 neutralWrist = _neutral.WristR;
            Vector3 neutralHand = _neutral.HandR;

            Vector3 shoulder = current.ShoulderR;
            float upperLength = Vector3.Distance(
                current.ShoulderR,
                current.ElbowR);
            float foreLength = Vector3.Distance(
                current.ElbowR,
                current.WristR);
            float handLength = Vector3.Distance(
                current.WristR,
                current.HandR);

            if (upperLength < 1e-4f)
                upperLength = Vector3.Distance(neutralShoulder, neutralElbow);
            if (foreLength < 1e-4f)
                foreLength = Vector3.Distance(neutralElbow, neutralWrist);
            if (handLength < 1e-4f)
                handLength = Vector3.Distance(neutralWrist, neutralHand);

            Vector3 upperDir = SafeNormalize(neutralElbow - neutralShoulder, WorldUp);
            Vector3 foreDir = SafeNormalize(neutralWrist - neutralElbow, upperDir);
            Vector3 handDir = SafeNormalize(neutralHand - neutralWrist, foreDir);

            Vector3 elbow = shoulder + upperDir * upperLength;
            Vector3 wrist = elbow + foreDir * foreLength;
            Vector3 hand = wrist + handDir * handLength;
            return new Vector3[] { shoulder, elbow, wrist, hand };
        }

        private ChainFrame BuildArm(Vector3 shoulder, Vector3 elbow, Vector3 wrist, Vector3 hand)
        {
            Vector3 up = WorldUp;
            Vector3 upper = SafeNormalize(elbow - shoulder, up);
            Vector3 fore = SafeNormalize(wrist - elbow, upper);
            Vector3 palm = SafeNormalize(hand - wrist, fore);
            Vector3 pitch = SafeNormalize(Vector3.Cross(up, upper), WorldRight);
            Vector3 hinge = SafeNormalize(Vector3.Cross(upper, fore), pitch);
            Vector3 wristPitch = SafeNormalize(Vector3.Cross(fore, up), pitch);
            Vector3 wristYaw = SafeNormalize(Vector3.Cross(fore, wristPitch), hinge);

            ChainFrame frame = new ChainFrame();
            frame.Axes = new Vector3[] { up, pitch, upper, hinge, fore, wristPitch, wristYaw };
            frame.Origins = new int[] { 0, 0, 0, 1, 1, 2, 2 };
            return frame;
        }

        private bool SolveArm(BodySnapshot current, float[] angles, ChainFrame frame)
        {
            Vector3 shoulder = current.ShoulderR;
            Vector3 elbow = current.ElbowR;
            Vector3 wrist = current.WristR;
            Vector3 hand = current.HandR;

            Vector3[] points = BuildAnchoredArmPoints(current);

            int[] positionIndices = new int[] { 10, 11, 12, 13 };
            int[] fullMap = new int[] { 10, 11, 12, 13, 14, 15, 16 };
            int[] orientationIndices = new int[] { 14, 15, 16 };

            float[] previous = new float[fullMap.Length];
            for (int i = 0; i < fullMap.Length; i++)
                previous[i] = angles[fullMap[i]];

            // Position is solved analytically from the tracked bone directions.
            // This removes the CCD branch that could mirror the arm or flip it.
            for (int i = 0; i < positionIndices.Length; i++)
                angles[positionIndices[i]] = RobotConfig.Servos[positionIndices[i]].Neutral;

            Vector3 neutralUpper = SafeNormalize(points[1] - points[0], WorldUp);
            Vector3 neutralFore = SafeNormalize(points[2] - points[1], neutralUpper);
            Vector3 neutralHinge = SafeNormalize(Vector3.Cross(neutralUpper, neutralFore), WorldRight);
            Vector3 upperTarget = SafeNormalize(elbow - shoulder, neutralUpper);
            Vector3 foreTarget = SafeNormalize(wrist - elbow, neutralFore);

            Vector3 neutralHoriz = neutralUpper - WorldUp * Vector3.Dot(neutralUpper, WorldUp);
            Vector3 targetHoriz = upperTarget - WorldUp * Vector3.Dot(upperTarget, WorldUp);
            float yaw = 0f;
            if (neutralHoriz.LengthSquared() > 1e-8f && targetHoriz.LengthSquared() > 1e-8f)
                yaw = SignedAngleDeg(neutralHoriz, targetHoriz, WorldUp);

            Vector3 upperAfterYaw = RotateAroundAxis(neutralUpper, Vector3.Zero, WorldUp, yaw);
            Vector3 pitchAxis = SafeNormalize(
                RotateAroundAxis(Vector3.Cross(WorldUp, neutralUpper), Vector3.Zero, WorldUp, yaw),
                WorldRight);
            float pitch = SignedAngleDeg(upperAfterYaw, upperTarget, pitchAxis);
            pitch = Clamp(pitch, -89.5f, 89.5f);

            Vector3 upperAfterPitch = RotateAroundAxis(upperAfterYaw, Vector3.Zero, pitchAxis, pitch);
            Vector3 hingeAfterPitch = RotateAroundAxis(
                RotateAroundAxis(neutralHinge, Vector3.Zero, WorldUp, yaw),
                Vector3.Zero, pitchAxis, pitch);
            Vector3 desiredHinge = SafeNormalize(
                Vector3.Cross(upperTarget, foreTarget), hingeAfterPitch);
            float roll = SignedAngleDeg(hingeAfterPitch, desiredHinge, upperAfterPitch);

            // Elbow bend is the angle between the two limb vectors, not the
            // accumulated shoulder rotation. This keeps the elbow independent
            // of shoulder yaw/pitch/roll.
            float neutralBend = SignedAngleDeg(neutralUpper, neutralFore, neutralHinge);
            float targetBend = SignedAngleDeg(upperTarget, foreTarget, desiredHinge);
            float elbowAngle = targetBend - neutralBend;

            ApplyAngle(angles, positionIndices[0], yaw);
            ApplyAngle(angles, positionIndices[1], pitch);
            ApplyAngle(angles, positionIndices[2], roll);
            ApplyAngle(angles, positionIndices[3], elbowAngle);

            // Keep the same equivalent-angle branch from frame to frame.
            for (int i = 0; i < positionIndices.Length; i++)
                angles[positionIndices[i]] = NearestEquivalent(angles[positionIndices[i]], previous[i]);

            for (int i = 0; i < orientationIndices.Length; i++)
                angles[orientationIndices[i]] = RobotConfig.Servos[orientationIndices[i]].Neutral;

            Vector3[] currentAxes;
            Vector3[] fk = ForwardWithAxes(points, frame.Axes, frame.Origins, fullMap, angles,
                                           out currentAxes);
            Vector3 handDirection = SafeNormalize(hand - wrist, foreTarget);
            Vector3 currentHand = SafeNormalize(fk[3] - fk[2], handDirection);

            float rollDelta = SignedAngleDeg(currentHand, handDirection, currentAxes[4]);
            ApplyAngle(angles, (int)ServoIndex.RElbowRoll, rollDelta);

            fk = ForwardWithAxes(points, frame.Axes, frame.Origins, fullMap, angles,
                                 out currentAxes);
            currentHand = SafeNormalize(fk[3] - fk[2], handDirection);
            float pitchDelta = SignedAngleDeg(currentHand, handDirection, currentAxes[5]);
            ApplyAngle(angles, (int)ServoIndex.RWristPitch, pitchDelta);

            fk = ForwardWithAxes(points, frame.Axes, frame.Origins, fullMap, angles,
                                 out currentAxes);
            currentHand = SafeNormalize(fk[3] - fk[2], handDirection);
            float yawDelta = SignedAngleDeg(currentHand, handDirection, currentAxes[6]);
            ApplyAngle(angles, (int)ServoIndex.RWristYaw, yawDelta);

            for (int i = 0; i < orientationIndices.Length; i++)
                angles[orientationIndices[i]] =
                    NearestEquivalent(angles[orientationIndices[i]], previous[positionIndices.Length + i]);

            return true;
        }

        private static float NearestEquivalent(float value, float previous)
        {
            // Recover from a previous accumulated value instead of preserving
            // an invalid multi-turn branch indefinitely.
            while (previous > 360f)
                previous -= 360f;
            while (previous < -360f)
                previous += 360f;

            while (value - previous > 180f)
                value -= 360f;
            while (value - previous < -180f)
                value += 360f;
            return value;
        }

        private static Vector3[] Forward(Vector3[] neutralPoints, Vector3[] axes,
                                         int[] origins, int[] map, float[] angles)
        {
            Vector3[] currentAxes;
            return ForwardWithAxes(neutralPoints, axes, origins, map, angles,
                                   out currentAxes);
        }

        /// <summary>
        /// Matrix-style serial-chain forward kinematics. Each joint axis is
        /// transformed by all preceding joints, so child axes stay attached to
        /// their parent segment instead of remaining fixed in world space.
        /// </summary>
        private static Vector3[] ForwardWithAxes(Vector3[] neutralPoints, Vector3[] axes,
                                                 int[] origins, int[] map, float[] angles,
                                                 out Vector3[] currentAxes)
        {
            Vector3[] points = (Vector3[])neutralPoints.Clone();
            currentAxes = (Vector3[])axes.Clone();

            for (int i = 0; i < axes.Length && i < map.Length; i++)
            {
                Vector3 axis = currentAxes[i];
                Vector3 origin = points[origins[i]];
                float theta = PhysicalAngle(angles, map[i]);

                for (int j = origins[i] + 1; j < points.Length; j++)
                    points[j] = RotateAroundAxis(points[j], origin, axis, theta);

                for (int k = i + 1; k < currentAxes.Length; k++)
                {
                    currentAxes[k] = RotateAroundAxis(
                        currentAxes[k], Vector3.Zero, axis, theta);
                }
            }
            return points;
        }

        private static float PhysicalAngle(float[] angles, int servoIndex)
        {
            ServoConfig c = RobotConfig.Servos[servoIndex];
            float relative = angles[servoIndex] - c.Neutral;
            return c.Invert ? -relative : relative;
        }

        private static void ApplyAngle(float[] angles, int servoIndex, float physicalDelta)
        {
            ServoConfig c = RobotConfig.Servos[servoIndex];
            float servoDelta = c.Invert ? -physicalDelta : physicalDelta;
            float min = RobotConfig.UseServoLimits ? c.Min : RobotConfig.ReleasedMin;
            float max = RobotConfig.UseServoLimits ? c.Max : RobotConfig.ReleasedMax;
            angles[servoIndex] = Clamp(angles[servoIndex] + servoDelta, min, max);
        }

        private static Vector3 RotateAroundAxis(Vector3 point, Vector3 origin, Vector3 axis, float degrees)
        {
            float radians = degrees * (float)Math.PI / 180f;
            Vector3 k = SafeNormalize(axis, WorldUp);
            Vector3 v = point - origin;
            float cos = (float)Math.Cos(radians);
            float sin = (float)Math.Sin(radians);
            Vector3 rotated = v * cos + Vector3.Cross(k, v) * sin + k * Vector3.Dot(k, v) * (1f - cos);
            return origin + rotated;
        }

        private static float SignedAngleDeg(Vector3 from, Vector3 to, Vector3 axis)
        {
            Vector3 k = SafeNormalize(axis, WorldUp);
            Vector3 a = from - k * Vector3.Dot(from, k);
            Vector3 b = to - k * Vector3.Dot(to, k);
            if (a.LengthSquared() < 1e-10f || b.LengthSquared() < 1e-10f)
                return 0f;
            a = Vector3.Normalize(a);
            b = Vector3.Normalize(b);
            return (float)(Math.Atan2(Vector3.Dot(k, Vector3.Cross(a, b)), Vector3.Dot(a, b)) * 180.0 / Math.PI);
        }

        private static Vector3 ProjectToSphere(Vector3 point, Vector3 center, float radius)
        {
            Vector3 v = point - center;
            if (v.LengthSquared() < 1e-8f)
                return center + WorldUp * radius;
            return center + Vector3.Normalize(v) * radius;
        }

        private static Vector3 SafeNormalize(Vector3 v, Vector3 fallback)
        {
            if (v.LengthSquared() < 1e-10f)
                return fallback;
            return Vector3.Normalize(v);
        }

        private static float Clamp(float value, float min, float max)
        {
            if (value < min)
                return min;
            if (value > max)
                return max;
            return value;
        }
    }
}
