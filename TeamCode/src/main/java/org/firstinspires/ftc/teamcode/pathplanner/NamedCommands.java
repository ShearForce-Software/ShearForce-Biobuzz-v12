package org.firstinspires.ftc.teamcode.pathplanner;

import java.util.LinkedHashMap;
import java.util.LinkedHashSet;
import java.util.Map;
import java.util.Set;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleFunction;
import java.util.function.Supplier;

/**
 * The robot actions students can use in PathPlanner, by name: a Named Command box, or the command
 * on an event marker. Each OpMode fills it in, e.g. with SolversLib:
 *
 *   commands.register("intakeIn", () -> new InstantCommand(intake::in, intake));
 *
 * or with Ivy:
 *
 *   commands.register("intakeIn", () -> instant(intake::in).requiring(intake));
 *
 * The name typed in PathPlanner must match exactly (capitals count). A name the robot does not have
 * stops the auto at INIT, and the message lists the names it does have.
 *
 * Each name holds a recipe (the "() ->"), not a command, so an auto that uses a name twice gets a new
 * command each time (SolversLib refuses one command in two groups).
 *
 * Conditions: PathPlanner has no "if" box, so a Sequential group whose FIRST box is a condition's name
 * runs the rest of the group only if the condition is true when the group starts. Anywhere else a
 * condition's name is refused.
 *
 * Numbered names: registerNumbered("waitUntilTimeLeft", seconds -> ...) gives waitUntilTimeLeft5,
 * waitUntilTimeLeft2.5 and so on, the number typed straight after the name in PathPlanner.
 *
 * @param <C> the command library's command type
 */
public class NamedCommands<C> {

    private final Map<String, Supplier<C>> commands = new LinkedHashMap<>();
    private final Map<String, BooleanSupplier> conditions = new LinkedHashMap<>();
    private final Map<String, DoubleFunction<C>> numbered = new LinkedHashMap<>();

    /** Add an action by this name. Returns this list, so registers can chain. */
    public NamedCommands<C> register(String name, Supplier<C> command) {
        commands.put(name, command);
        return this;
    }

    /** Add a family of names: the prefix followed by a number, e.g. waitUntilTimeLeft5. */
    public NamedCommands<C> registerNumbered(String prefix, DoubleFunction<C> command) {
        numbered.put(prefix, command);
        return this;
    }

    /** Add a condition, e.g. condition("ifHaveSample", () -> sensor.sees()). */
    public NamedCommands<C> condition(String name, BooleanSupplier condition) {
        conditions.put(name, condition);
        return this;
    }

    /** A new command for this name, or an error listing the names the robot has. */
    public C get(String name) {
        if (conditions.containsKey(name)) {
            throw new IllegalArgumentException("\"" + name + "\" only works as the first box of a Sequential group");
        }
        Supplier<C> command = commands.get(name);
        if (command != null) return command.get();
        for (Map.Entry<String, DoubleFunction<C>> family : numbered.entrySet()) {
            String number = name.startsWith(family.getKey()) ? name.substring(family.getKey().length()) : "";
            if (number.matches("\\d+(\\.\\d+)?")) return family.getValue().apply(Double.parseDouble(number));
        }
        throw new IllegalArgumentException("this robot has no named command \"" + name + "\". It has: " + String.join(", ", names()));
    }

    /** The condition by this name, or null if it is not one. */
    public BooleanSupplier condition(String name) {
        return conditions.get(name);
    }

    /** Every name, actions then conditions, for INIT telemetry. */
    public Set<String> names() {
        Set<String> names = new LinkedHashSet<>(commands.keySet());
        for (String prefix : numbered.keySet()) names.add(prefix + "<N>");
        names.addAll(conditions.keySet());
        return names;
    }
}
