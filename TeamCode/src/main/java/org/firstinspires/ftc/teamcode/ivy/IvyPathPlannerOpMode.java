package org.firstinspires.ftc.teamcode.ivy;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.commands.Commands;

import org.firstinspires.ftc.teamcode.pathplanner.AutoStep;
import org.firstinspires.ftc.teamcode.pathplanner.PathPlannerOpMode;

import java.util.function.BooleanSupplier;

/**
 * PathPlannerOpMode on Ivy's scheduler. A robot's PathPlanner auto extends this (see ExampleIvyAuto):
 * autoFolder() and registerCommands(). Paths require the follower, so a named command that drives the
 * robot should require it too: requiring(follower).
 */
public abstract class IvyPathPlannerOpMode extends PathPlannerOpMode<Command> {

    @Override
    protected void resetCommands() {
        Scheduler.reset();
    }

    @Override
    protected Command build(AutoStep auto) {
        follower.holdEnd.set(true);   // hold each path's end pose until the next move
        return new AutoBuilder(commands, follower, this::onStep).build(auto);
    }

    @Override
    protected Command waitUntil(BooleanSupplier condition) {
        return Commands.waitUntil(condition);
    }

    @Override
    protected void schedule(Command auto) {
        Scheduler.schedule(auto);
    }

    @Override
    protected void runCommands() {
        Scheduler.execute();
    }
}
