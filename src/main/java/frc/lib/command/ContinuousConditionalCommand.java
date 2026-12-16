// Copyright (c) 2025-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage

package frc.lib.command;

import static org.wpilib.util.ErrorMessages.requireNonNullParam;

import java.util.HashSet;
import java.util.Set;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.function.BooleanSupplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;

/**
 * A command composition that runs one of two commands, depending on the value of the given
 * condition.
 *
 * <p>Unlike the standard ConditionalCommand, this version evaluates the condition continuously. If
 * the condition changes during execution, the currently running command is interrupted (ended) and
 * the other command is initialized.
 *
 * <p>The rules for command compositions apply: command instances that are passed to it cannot be
 * added to any other composition or scheduled individually, and the composition requires all
 * subsystems its components require.
 */
public class ContinuousConditionalCommand implements Command {
  private final Command onTrue;
  private final Command onFalse;
  private final BooleanSupplier condition;
  private Command selectedCommand;

  private final Set<Mechanism> requirements = new HashSet<>();

  /**
   * Creates a new ContinuousConditionalCommand.
   *
   * @param onTrue The command to run while the condition is true
   * @param onFalse The command to run while the condition is false
   * @param condition The condition to determine which command to run
   */
  public ContinuousConditionalCommand(Command onTrue, Command onFalse, BooleanSupplier condition) {
    this.onTrue = requireNonNullParam(onTrue, "onTrue", "ConditionalCommand");
    this.onFalse = requireNonNullParam(onFalse, "onFalse", "ConditionalCommand");
    this.condition = requireNonNullParam(condition, "condition", "ConditionalCommand");

    requirements.addAll(onTrue.requirements());
    requirements.addAll(onFalse.requirements());
  }

  @Override
  public Set<Mechanism> requirements() {
    return requirements;
  }

  @Override
  public void run(Coroutine coro) {
    boolean conditionState = condition.getAsBoolean();

    selectedCommand = conditionState ? onTrue : onFalse;

    while (true) {
      boolean expectedState = conditionState;
      AtomicBoolean conditionChanged = new AtomicBoolean(false);
      coro.awaitAny(
          selectedCommand,
          Command.noRequirements(
                  watcher -> {
                    watcher.waitUntil(() -> condition.getAsBoolean() != expectedState);
                    conditionChanged.set(true);
                  })
              .named("Condition Watcher"));

      if (!conditionChanged.get()) return;

      Scheduler.getDefault().cancel(selectedCommand);

      conditionState = condition.getAsBoolean();
      selectedCommand = conditionState ? onTrue : onFalse;
    }
  }

  @Override
  public String name() {
    return "Continuous Conditional Command";
  }
}
