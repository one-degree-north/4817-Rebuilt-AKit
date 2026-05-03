package frc.robot.subsystems.hopper;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

public class Hopper extends SubsystemBase {
  private final HopperIO io;
  private final HopperIOInputsAutoLogged hopperIOInputs = new HopperIOInputsAutoLogged();

  private final Timer staticTimer = new Timer();

  private final double EXTEND_VOLTAGE = 3.0;
  private final double RETRACT_VOLTAGE = -1.0;
  private final double STATIC_TIME_SECS = 0.7;
  private final double MIN_VELOCITY_THRESH = 0.5;

  private HopperState goalState = HopperState.RETRACTED;

  @AutoLogOutput(key = "Subsystems/Hopper/AtGoal")
  private boolean atGoal = false;

  public Hopper(HopperIO io) {
    this.io = io;
  }

  public void setGoal(HopperState newGoal) {
    if (goalState != newGoal) {
      goalState = newGoal;
      atGoal = false;
      staticTimer.stop();
      staticTimer.reset();
    }
  }

  @Override
  public void periodic() {
    io.updateInputs(hopperIOInputs);
    Logger.processInputs("Subsystems/Hopper", hopperIOInputs);

    if (DriverStation.isDisabled()) {
      io.stop();
      io.setBrakeMode(false);

      staticTimer.stop();
      staticTimer.reset();

      goalState = HopperState.RETRACTED;
      atGoal = false;
      return;
    }

    boolean shouldMove = goalState != HopperState.STOPPED;

    if (!atGoal && shouldMove) {
      if (Math.abs(hopperIOInputs.masterRPS) <= MIN_VELOCITY_THRESH) {
        if (!staticTimer.isRunning()) {
          staticTimer.restart();
        }
      } else {
        staticTimer.stop();
        staticTimer.reset();
      }

      atGoal = staticTimer.hasElapsed(STATIC_TIME_SECS);
    } else {
      staticTimer.stop();
      staticTimer.reset();
    }

    if (!atGoal) {
      switch (goalState) {
        case RETRACTED:
          io.setVoltage(RETRACT_VOLTAGE);
          break;
        case EXTENDED:
          io.setVoltage(EXTEND_VOLTAGE);
          break;
        case STOPPED:
          io.stop();
          break;
      }
    } else {
      io.stop();
      io.setBrakeMode(true);
    }
  }

  public enum HopperState {
    RETRACTED,
    EXTENDED,
    STOPPED
  }
}
