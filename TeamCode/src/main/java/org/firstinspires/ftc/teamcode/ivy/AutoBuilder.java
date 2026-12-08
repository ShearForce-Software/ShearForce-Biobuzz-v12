package org.firstinspires.ftc.teamcode.ivy;

import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.pedro.PedroCommands;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.pathplanner.AutoStep;
import org.firstinspires.ftc.teamcode.pathplanner.NamedCommands;
import org.firstinspires.ftc.teamcode.pathplanner.PathPlannerPaths;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.function.BooleanSupplier;
import java.util.function.Consumer;

/**
 * An AutoStep tree (a PathPlanner auto, AutoReader) as ONE Ivy command:
 *
 *   PathPlanner box     Ivy
 *   Sequential Group    sequential   one after another
 *   Parallel Group      parallel     together; done when ALL are done
 *   Deadline Group      deadline     together; done when the FIRST one is done
 *   Race Group          race         together; done when ANY one is done
 *   Wait                waitMs
 *   Named Command       the robot's command by that name (NamedCommands)
 *   Follow Path         PedroCommands.follow, with the path's markers and zones beside it in a deadline
 *
 * A Sequential group whose first box is a condition's name becomes a conditional.
 *
 * Unlike SolversLib, Ivy does not refuse two commands needing the same thing in one group, so an auto
 * with two paths in a Parallel group builds; don't draw one.
 */
public class AutoBuilder {

    private final NamedCommands<Command> commands;
    private final Follower follower;
    private final Consumer<String> onStep;

    /** @param onStep told each path, named command and marker's name as it starts (telemetry) */
    public AutoBuilder(NamedCommands<Command> commands, Follower follower, Consumer<String> onStep) {
        this.commands = commands;
        this.follower = follower;
        this.onStep = onStep;
    }

    public Command build(AutoStep step) {
        switch (step.type) {
            case NAMED:      return announced(step.name, commands.get(step.name));
            case WAIT:       return waitMs(step.waitSeconds * 1000);
            case PATH:       return path(step.path);
            case SEQUENTIAL: return sequentialStep(step);
            case PARALLEL:   return parallel(all(step.children));
            case RACE:       return race(all(step.children));
            default:
                Command[] children = all(step.children);
                return deadline(children[0], Arrays.copyOfRange(children, 1, children.length));
        }
    }

    private Command[] all(List<AutoStep> steps) {
        Command[] built = new Command[steps.size()];
        for (int i = 0; i < built.length; i++) built[i] = build(steps.get(i));
        return built;
    }

    /** If the first box is a condition, the rest of the group runs only if it is true when the group starts. */
    private Command sequentialStep(AutoStep step) {
        AutoStep first = step.children.isEmpty() ? null : step.children.get(0);
        BooleanSupplier condition = first != null && first.type == AutoStep.Type.NAMED ? commands.condition(first.name) : null;
        if (condition == null) return sequential(all(step.children));
        Command rest = sequential(all(step.children.subList(1, step.children.size())));
        return conditional(() -> {
            boolean yes = condition.getAsBoolean();
            onStep.accept(first.name + (yes ? ": yes, runs its group" : ": no, skips its group"));
            return yes;
        }, rest, instant(() -> {}));
    }

    /** Follow Path: set its speed cap and drive it, while its markers and zones run beside it. */
    private Command path(AutoStep.PathStep step) {
        Path path = step.pedroPath;
        Command follow = announced("path " + step.name, sequential(speedCap(step.maxSpeed), follow(path)));
        List<Command> beside = new ArrayList<>();
        for (AutoStep.Marker marker : step.markers) {
            Command action = announced("marker " + marker.name, build(marker.command));
            if (!Double.isNaN(marker.end)) action = race(action, waitUntil(() -> reached(path, marker.end)));
            beside.add(sequential(waitUntil(() -> reached(path, marker.start)), action));
        }
        for (AutoStep.SpeedZone zone : step.zones) {
            beside.add(sequential(
                    waitUntil(() -> reached(path, zone.start)),
                    announced("zone " + zone.name, speedCap(zone.maxSpeed)),
                    waitUntil(() -> reached(path, zone.end)),
                    announced("zone " + zone.name + " ends", speedCap(step.maxSpeed))));
        }
        if (beside.isEmpty()) return follow;
        // the path is the deadline: when it arrives, a marker still waiting or running is stopped
        return deadline(follow, beside.toArray(new Command[0]));
    }

    //================================================================================
    // PEDRO (laptop tests replace these three)
    //================================================================================

    /** Follow the path; the follower requires itself, so two paths never drive at once from the scheduler. */
    protected Command follow(Path path) {
        return PedroCommands.follow(follower, path).requiring(follower);
    }

    protected Command speedCap(double maxInchesPerSecond) {
        return instant(() -> PathPlannerPaths.setSpeedCap(follower, maxInchesPerSecond));
    }

    protected boolean reached(Path path, double position) {
        return PathPlannerPaths.reached(follower, path, position);
    }

    /** The command, telling onStep its name as it starts. */
    private Command announced(String name, Command command) {
        return Command.build()
                .setStart(() -> { onStep.accept(name); command.start(); })
                .setExecute(command::execute)
                .setDone(command::done)
                .setEnd(command::end)
                .requiring(command.requirements())
                .setPriority(command.priority());
    }
}
