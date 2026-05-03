package frc.robot.subsystems.intake;

import org.littletonrobotics.junction.AutoLog;

public interface IntakeIO {

  @AutoLog
  public static class IntakeIOInputs {
    public double frontVoltage = 0.0;
    public double backVoltage = 0.0;

    public double frontSupplyCurrent = 0.0;
    public double backSupplyCurrent = 0.0;

    public double frontTorqueCurrent = 0.0;
    public double backTorqueCurrent = 0.0;

    public double frontTemperature = 0.0;
    public double backTemperature = 0.0;

    public double frontRPS = 0.0;
    public double backRPS = 0.0;
  }

  default void setFrontMotorVoltage(double voltage) {}

  default void setBackMotorVoltage(double voltage) {}

  default void updateInputs(IntakeIOInputs inputs) {}

  default void stop() {}
}
