package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.Tuner;

import org.firstinspires.ftc.teamcode.Biobuzz.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.procedures.ForesightTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.MecanumTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.PinpointTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.Tests;

/**
 * AutoTune's menu. When the Robot Controller app starts, Pedro's tuning library finds these @Tuner
 * methods and lists them on the page the robot hosts at http://192.168.43.1:10158 (robot Wi-Fi, any
 * browser). Run them in this order on a new chassis; Constants says where each answer goes.
 *
 * procedures/ is a copy of Pedro's Quickstart (github.com/Pedro-Pathing/Quickstart). If AutoTune
 * misbehaves after a Pedro update, copy that folder again from the Quickstart.
 */
public class Tuning {

    /** Spins each motor and asks which way it went: names and directions for Constants.MECANUM. */
    @Tuner
    public static Procedure mecanumTuner() {
        return new MecanumTuner();
    }

    /** Push forward, push left, turn 180: pod directions and offsets for Constants.PINPOINT. */
    @Tuner
    public static Procedure pinpointTuner() {
        return new PinpointTuner();
    }

    /** Driving measurements; prints the lambda for Constants.FORESIGHT. */
    @Tuner
    public static Procedure foresightTuner() {
        return new ForesightTuner(Constants::localizer, Constants::drivetrain);
    }

    /** Line, curve and hold tests on the numbers in Constants. */
    @Tuner
    public static Procedure tests() {
        return new Tests(Constants::drivetrain, Constants::localizer, Constants::foresight);
    }
}
