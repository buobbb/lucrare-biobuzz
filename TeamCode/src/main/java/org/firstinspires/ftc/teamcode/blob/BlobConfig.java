package org.firstinspires.ftc.teamcode.blob;

import com.acmerobotics.dashboard.config.Config;
import com.blob.BlobParams;
import com.blob.localization.GoBildaPinpointDriver;
import com.blob.localization.Localizer;
import com.blob.localization.OctoQuadFWv3Localizer;
import com.blob.localization.OctoQuadLocalizer;
import com.blob.localization.OctoQuadTwoWheelLocalizer;
import com.blob.localization.PinpointLocalizer;
import com.blob.localization.SdkPinpointLocalizer;
import com.blob.tuning.TuningConfig;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManager;
import com.qualcomm.robotcore.eventloop.opmode.OpModeRegistrar;

/**
 * EXAMPLE. Copy this into your TeamCode module and edit the values.
 *
 * <p>A single place holding every blob configurable, wired so FtcDashboard can edit it live. This is
 * the file the {@code BlobParams} reference describes in prose, kept next to the docs so you can see
 * the whole configuration surface at once instead of assembling it from tables.
 *
 * <p>The numbers below are one real robot's tuned values. Yours will differ. What is worth copying is
 * the shape: statics for the dashboard, a {@code sync} that pushes them into the live params, and a
 * single {@code localizerMode} that decides which odometry hardware gets built.
 *
 * <p>The library takes config as an instance you hand to the constructor, while FtcDashboard can
 * only edit static fields. So the statics live here and {@link #sync} copies them into the live
 * params object every loop, which is what keeps dashboard sliders working. {@code Blob.update()}
 * re-reads the gains from params each loop anyway, so a value edited mid-run takes effect
 * immediately, exactly like the old static {@code BlobConstants} did.
 *
 * <p>See <a href="blob-params.md">blob-params.md</a> for what each value means, and
 * <a href="localization.md">localization.md</a> for what each {@code LocalizerMode} needs in the
 * robot configuration.
 */
@Config
public class BlobConfig {

    /**
     * Which odometry hardware to localize from. Every one of these is two pods plus an IMU; they
     * differ in whose IMU it is and who fuses it.
     *
     * <p>Changing this is not enough on its own. Each mode needs a matching entry in the robot
     * config, and the OctoQuad modes need their pod geometry filled in below.
     */
    public enum LocalizerMode {
        /**
         * goBILDA Pinpoint via the SDK's own driver. Config entry: "goBILDA Pinpoint Odometry
         * Computer". This is what our robot runs, and it needs nothing changed on the hub.
         */
        PINPOINT_SDK,

        /**
         * goBILDA Pinpoint via blob's bundled driver. Config entry: "blob Pinpoint (goBILDA)".
         * Only for SDKs older than 10.2, which have no built-in Pinpoint driver.
         */
        PINPOINT_BUNDLED,

        /**
         * OctoQuad MK2 via the SDK's built-in driver. Config entry: "OctoQuadFTC".
         *
         * <p>If your board's firmware minor revision is newer than the SDK driver expects, this
         * puts a permanent warning banner on the Driver Station even though nothing is wrong. Use
         * {@link #OCTOQUAD_MK2_FWV3} instead in that case.
         */
        OCTOQUAD_MK2,

        /**
         * OctoQuad MK2 via blob's vendored copy of DigitalChickenLabs' firmware v3 driver.
         * Config entry: "blob OctoQuad (FW v3)". This is what our robot runs.
         *
         * <p>Same board, same behaviour as {@link #OCTOQUAD_MK2}. The only difference is that a
         * newer-minor firmware revision is logged rather than raised as a Driver Station banner,
         * because a newer minor revision is backward compatible and nothing is actually broken.
         */
        OCTOQUAD_MK2_FWV3,

        /**
         * Any OctoQuad, including MK1, with heading from the Control Hub IMU. blob integrates the
         * pods itself. Needs an "imu" in the config, the hub orientation, and the pod offsets in
         * INCHES.
         */
        OCTOQUAD_TWO_WHEEL
    }

    /** Which of the above to build. The only line to change when swapping odometry hardware. */
    public static LocalizerMode localizerMode = LocalizerMode.PINPOINT_SDK;

    // HardwareMap
    public static String leftFrontName = "m3";
    public static String leftBackName = "m2";
    public static String rightFrontName = "m2e";
    public static String rightBackName = "m0e";
    public static String pinpointName = "pinpoint";

    public static boolean leftFrontReversed = false;
    public static boolean leftBackReversed = false;
    public static boolean rightFrontReversed = true;
    public static boolean rightBackReversed = true;

    // In-position thresholds
    public static double hDefTresh = Math.toRadians(3);
    public static double xDefTresh = 1;
    public static double yDefTresh = 1;
    public static double defaultVelocityThresh = 4;
    public static double defaultTransThresh = 2;

    // PID. kI and hI are ignored: Blob.update() forces the integral term to zero.
    public static double kP = 0.1, kI = 0, kD = 0.02;
    public static double hP = 1.67, hI = 0, hD = 0.1;

    // Deceleration, from the deceleration tuner
    public static double xDeceleration = 148.49, yDeceleration = 152.71;

    public static double lateralMultiplier = 1.4;
    public static double voltageConstant = 12;

    // Localization
    public static double xOffset = -4.17323;
    public static double yOffset = 0.556929134;
    public static GoBildaPinpointDriver.EncoderDirection xPodDirection = GoBildaPinpointDriver.EncoderDirection.FORWARD;
    public static GoBildaPinpointDriver.EncoderDirection yPodDirection = GoBildaPinpointDriver.EncoderDirection.REVERSED;
    public static GoBildaPinpointDriver.GoBildaOdometryPods podType = GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD;

    /**
     * Aims the PID at the glide-predicted position instead of the current one. Was a static on the
     * old Blob; it lives on the instance now, so Robot.update() pushes it across.
     */
    public static boolean usePredictiveDecel = true;

    // OctoQuad geometry. Ignored unless localizerMode is one of the OCTOQUAD_ ones.
    public static String octoQuadName = "octoquad";
    public static int octoQuadPortX = 7;   // forward-reading pod
    public static int octoQuadPortY = 0;   // strafe-reading pod
    /**
     * Counts per mm of pod travel. The Quickstart guide recommends MEASURING this by pushing the
     * robot a known distance rather than trusting the spec figure, because it depends on the wheel
     * as built, not on paper. This is the goBILDA 4-bar spec value; swingarm is 13.26291192.
     */
    public static double octoQuadCountsPerMM = 19.89436789;

    /**
     * Pod directions. Required: with the robot at 0 degrees, pushing it FORWARD must make the X pod
     * count up, and pushing it LEFT must make the Y pod count up. Expect to flip at least one.
     */
    public static GoBildaPinpointDriver.EncoderDirection octoQuadXDirection = GoBildaPinpointDriver.EncoderDirection.REVERSED;
    public static GoBildaPinpointDriver.EncoderDirection octoQuadYDirection = GoBildaPinpointDriver.EncoderDirection.FORWARD;

    /**
     * Corrects the IMU reporting more or less rotation than actually happened. The guide calls
     * calibrating this critical; a wrong scalar does not cause drift while still, it makes every
     * turn come out the wrong size. Measure with DigitalChickenLabs' HeadingScalarCalibrator.
     */
    public static double octoQuadImuHeadingScalar = 1.0;

    /** Hardware velocity averaging window, ms. Longer is smoother with more lag. */
    public static int octoQuadVelocityIntervalMS = 25;

    /** How long to wait for the MK2 IMU to finish calibrating at init, ms. */
    public static long octoQuadInitTimeoutMs = 3000;

    public static boolean octoQuadInvertHeading = false;

    /**
     * TCP offsets are derived from xOffset/yOffset rather than typed in, because the conversion is
     * not just inches to millimetres. The OctoQuad wants the vector from the mathematical TCP, where
     * the two pods' lines of travel cross, to the point we actually want to track. Relative to the
     * Pinpoint's per-pod offsets that swaps the axes and flips both signs:
     *
     *   octoQuadTcpOffsetMM_X = -yOffset * 25.4 = -109.354
     *   octoQuadTcpOffsetMM_Y = -xOffset * 25.4 =  +82.500
     *
     * Doing it by hand and getting it wrong does not break straight lines. It makes the reported
     * position wobble every time the robot turns, which reads like a PID problem.
     *
     * See the OctoQuad Localizer Quickstart, "Localizer TCP Offset".
     */
    /** Two-wheel mode only. Pod offsets in INCHES, same measurements the Pinpoint uses. */
    public static double octoQuadTicksPerInch = 19.89436789 * 25.4;

    // -----------------------------------------------------------------------------------
    // Measured drivetrain constants, from blob: Autotune. Paste its output here.
    //
    // All zero means not measured, and Blob.State.RST refuses to drive rather than following a
    // model of nothing. State.PID ignores them entirely, so leaving them empty costs nothing.
    // -----------------------------------------------------------------------------------
    public static double forwardKS = 0, forwardKV = 0, forwardKA = 0;
    public static double lateralKS = 0, lateralKV = 0, lateralKA = 0;
    public static double angularKS = 0, angularKV = 0, angularKA = 0;

    /** How fast an RST velocity loop should converge, seconds. Autotune suggests a value. */
    public static double rstTauClosedLoop = 0.08;
    /** Its integral pole. Disturbances only: it does not slow tracking down. */
    public static double rstTauIntegral = 0.4;
    /** Final approach time constant, seconds. Larger settles gentler, smaller arrives sooner. */
    public static double rstApproachTau = 0.25;
    /** How fast a turn to ask for, as opposed to how fast to meet it. */
    public static double rstHeadingTau = 0.3;
    /** Speed caps, 0 to derive them from the constants and the battery. */
    public static double rstMaxVelocity = 0, rstMaxAngularVelocity = 0;
    /** How much of the achievable speed to use. The rest is headroom for the loop. */
    public static double rstSpeedFraction = 0.85;

    // Curves
    public static double splineLookahead = 6.0;
    public static int splineSamples = 64;

    /**
     * Records paths for {@code pusher visualiser}. Only does anything on the dev artifact; the
     * competition one has no recorder to switch on.
     */
    public static boolean recordTrace = false;

    /** Logs every follower loop for tools/replay-follower.py. Dev artifact only, a row per loop. */
    public static boolean recordFollower = false;

    /** Builds the localizer for {@link #localizerMode}. */
    public static Localizer localizer(HardwareMap hardwareMap, BlobParams params) {
        switch (localizerMode) {
            case PINPOINT_BUNDLED:
                return new PinpointLocalizer(hardwareMap, params);
            case OCTOQUAD_MK2:
                return new OctoQuadLocalizer(hardwareMap, params);
            case OCTOQUAD_MK2_FWV3:
                return new OctoQuadFWv3Localizer(hardwareMap, params);
            case OCTOQUAD_TWO_WHEEL:
                return new OctoQuadTwoWheelLocalizer(hardwareMap, params);
            case PINPOINT_SDK:
            default:
                return new SdkPinpointLocalizer(hardwareMap, params);
        }
    }

    /** A fresh params object with everything above applied. */
    public static BlobParams params() {
        BlobParams p = new BlobParams();
        sync(p);
        return p;
    }

    /** Pushes the current static values into an existing params object. Call once per loop. */
    public static void sync(BlobParams p) {
        p.leftFrontName = leftFrontName;
        p.leftBackName = leftBackName;
        p.rightFrontName = rightFrontName;
        p.rightBackName = rightBackName;
        p.pinpointName = pinpointName;
        p.leftFrontReversed = leftFrontReversed;
        p.leftBackReversed = leftBackReversed;
        p.rightFrontReversed = rightFrontReversed;
        p.rightBackReversed = rightBackReversed;

    

        p.headingThreshRad = hDefTresh;
        p.xThresh = xDefTresh;
        p.yThresh = yDefTresh;
        p.defaultVelocityThresh = defaultVelocityThresh;
        p.defaultTransThresh = defaultTransThresh;

        p.kP = kP; p.kI = kI; p.kD = kD;
        p.hP = hP; p.hI = hI; p.hD = hD;

        p.forwardKS = forwardKS; p.forwardKV = forwardKV; p.forwardKA = forwardKA;
        p.lateralKS = lateralKS; p.lateralKV = lateralKV; p.lateralKA = lateralKA;
        p.angularKS = angularKS; p.angularKV = angularKV; p.angularKA = angularKA;
        p.rstTauClosedLoop = rstTauClosedLoop;
        p.rstTauIntegral = rstTauIntegral;
        p.rstApproachTau = rstApproachTau;
        p.rstHeadingTau = rstHeadingTau;
        p.rstMaxVelocity = rstMaxVelocity;
        p.rstMaxAngularVelocity = rstMaxAngularVelocity;
        p.rstSpeedFraction = rstSpeedFraction;

        p.xDeceleration = xDeceleration;
        p.yDeceleration = yDeceleration;
        p.lateralMultiplier = lateralMultiplier;

        p.xOffset = xOffset;
        p.yOffset = yOffset;
        p.xPodDirection = xPodDirection;
        p.yPodDirection = yPodDirection;
        p.podType = podType;

        p.octoQuadName = octoQuadName;
        p.octoQuadPortX = octoQuadPortX;
        p.octoQuadPortY = octoQuadPortY;
        p.octoQuadCountsPerMM_X = octoQuadCountsPerMM;
        p.octoQuadCountsPerMM_Y = octoQuadCountsPerMM;
        p.octoQuadXDirection = octoQuadXDirection;
        p.octoQuadYDirection = octoQuadYDirection;
        p.octoQuadImuHeadingScalar = octoQuadImuHeadingScalar;
        p.octoQuadVelocityIntervalMS = octoQuadVelocityIntervalMS;
        p.octoQuadInitTimeoutMs = octoQuadInitTimeoutMs;
        p.octoQuadInvertHeading = octoQuadInvertHeading;
        // Must come after xOffset/yOffset are set above; it reads them.
        p.octoQuadOffsets();
        p.octoQuadTicksPerInch = octoQuadTicksPerInch;
        // The two-wheel localizer reuses the Pinpoint's pod geometry, so there is one set to tune.
        p.parallelPodYOffset = xOffset;
        p.perpendicularPodXOffset = yOffset;

        p.splineLookahead = splineLookahead;
        p.splineSamples = splineSamples;
        p.recordTrace = recordTrace;
        p.recordFollower = recordFollower;
    }

    /**
     * Points the library's bundled tuning OpModes at these values instead of stock defaults.
     * Without this they would tune against a robot that is not yours. The SDK calls any
     * {@code @OpModeRegistrar} method at startup, so nothing else has to reference this class.
     */
    @OpModeRegistrar
    public static void registerTuning(OpModeManager manager) {
        TuningConfig.useParams(BlobConfig::params);
        TuningConfig.useLocalizer(BlobConfig::localizer);
    }
}