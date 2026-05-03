package frc.robot.subsystems.shooter;

import org.littletonrobotics.junction.AutoLog;

public interface ShooterIO {
  @AutoLog
  public static class ShooterIOInputs {
    public double masterAppliedVolts = 0.0;
    public double followerAppliedVolts = 0.0;

    public double masterSupplyCurrent = 0.0;
    public double followerSupplyCurrent = 0.0;

    public double masterTorqueCurrent = 0.0;
    public double followerTorqueCurrent = 0.0;

    public double masterTemperature = 0.0;
    public double followerTemperature = 0.0;

    public double masterRPS = 0.0;
    public double followerRPS = 0.0;
  }

  default void setVoltage(double voltage) {}

  default void setRPS(double rotations) {}

  default void updateInputs(ShooterIOInputs inputs) {}

  default void stop() {}

  default void setPID(double kP, double kI, double kD) {}

  default void setFF(double kS, double kV, double kA) {}
}
