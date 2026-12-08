package org.firstinspires.ftc.teamcode.Biobuzz.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.pedropathing.tuning.autotune.Procedure;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.pedro.procedures.ForesightTuner;

/**
 * Your robot, as Pedro Pathing sees it: a mecanum drivetrain and a goBILDA Pinpoint. Everything in the
 * robot that drives with Pedro (AutoTune, the example OpModes) builds its Follower here.
 *
 * Fill it in with AutoTune (http://192.168.43.1:10158 on the robot's Wi-Fi, after a deploy):
 *   1. Mecanum procedure: motor names and directions go in MECANUM.
 *   2. Pinpoint procedure: pod offsets and directions go in PINPOINT.
 *   3. Foresight procedure: it prints a lambda; paste its lines into FORESIGHT.
 * Until step 3 is done Pedro cannot follow a path. Pedro's docs: https://pedropathing.com
 *
 * Pedro's poses are field coordinates in inches from the field's corner, heading in radians,
 * counter-clockwise: the same numbers as the Pedro Visualizer and (with this repo's field image)
 * PathPlanner.
 */
public class Constants {
    /** Motor names exactly as in the robot's configuration on the Driver Hub. */
    public static final MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("leftFront_leftOdometry");
        c.frontRightName.set("rightFront_centerOdometry");
        c.backLeftName.set("leftRear");
        c.backRightName.set("rightRear_rightOdometry");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    /** The Pinpoint. Offsets: how far the X (forward) pod sits LEFT of the robot's centre, the Y pod FORWARD of it. */
    public static final PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-4.81446183572604);
        c.yPodOffset.set(-4.008915518212506);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    /** Paste the lines of the lambda AutoTune's Foresight procedure prints in here. */
    public static final ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.3690919905455153);
                Controller secondaryTranslationalForward = Controller.proportional(0.1363696281869436);
                Controller primaryTranslationalLateral = Controller.proportional(0.5705442407955879);
                Controller secondaryTranslationalLateral = Controller.proportional(0.21080085175108038);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.013367924375225158));
                c.brake.set(Controller.proportionalFeedforward(0.011362735718941384));

                c.headingFeedback.set(Controller.proportional(6.995036971177747));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.06773554493619002, 0.0039853864392787545));

                c.linearBrakeCoefficients.set(Matrix.diag(0.08785962799743102, 0.06959282857513155));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.001593463731013719, 0.0015659578683250549));

                c.maxAchievableForwardVelocity.set(73.03179046703305);
                c.maxAchievableStrafeVelocity.set(58.34236326235492);
                c.naturalForwardDeceleration.set(28.666189060162694);
                c.naturalStrafeDeceleration.set(66.92071365826644);
            }
    );

    public static PinpointLocalizer localizer(HardwareMap hardwareMap) {
        return new PinpointLocalizer(hardwareMap, localizerConfig);
    }

    public static Mecanum drivetrain(HardwareMap hardwareMap) {
        return new Mecanum(hardwareMap, drivetrainConfig);
    }

    public static Foresight foresight() {
        return new Foresight(foresightConfig);
    }

    /** The Follower your OpModes drive with. Build ONE per OpMode: each one opens the Pinpoint. */
    public static Follower createFollower(HardwareMap hardwareMap) {
        return new Follower(localizer(hardwareMap), drivetrain(hardwareMap), foresight());
    }
}