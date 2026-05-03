package frc.robot.subsystems.intake;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;

public class IntakeIOPhoenix6 implements IntakeIO {
  private final TalonFX frontMotor;
  private final TalonFX backMotor;

  private final VoltageOut voltageRequest = new VoltageOut(0);

  private final StatusSignal<Voltage> frontVoltage;
  private final StatusSignal<Voltage> backVoltage;

  private final StatusSignal<Current> frontSupplyCurrent;
  private final StatusSignal<Current> backSupplyCurrent;

  private final StatusSignal<Current> frontTorqueCurrent;
  private final StatusSignal<Current> backTorqueCurrent;

  private final StatusSignal<Temperature> frontTemperature;
  private final StatusSignal<Temperature> backTemperature;

  private final StatusSignal<AngularVelocity> frontRPS;
  private final StatusSignal<AngularVelocity> backRPS;

  public IntakeIOPhoenix6() {
    frontMotor = new TalonFX(0);
    backMotor = new TalonFX(1);

    var config = new TalonFXConfiguration();
    config.MotorOutput.NeutralMode = NeutralModeValue.Coast;
    config.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
    config.Feedback.SensorToMechanismRatio = 1 / 1;
    config.CurrentLimits.SupplyCurrentLimitEnable = true;
    config.CurrentLimits.StatorCurrentLimitEnable = true;
    config.CurrentLimits.SupplyCurrentLimit = 30.0;
    config.CurrentLimits.StatorCurrentLimit = 100;

    frontMotor.getConfigurator().apply(config);
    backMotor.getConfigurator().apply(config);

    frontVoltage = frontMotor.getMotorVoltage();
    backVoltage = backMotor.getMotorVoltage();

    frontSupplyCurrent = frontMotor.getSupplyCurrent();
    backSupplyCurrent = backMotor.getSupplyCurrent();

    frontTorqueCurrent = frontMotor.getTorqueCurrent();
    backTorqueCurrent = backMotor.getTorqueCurrent();

    frontTemperature = frontMotor.getDeviceTemp();
    backTemperature = backMotor.getDeviceTemp();

    frontRPS = frontMotor.getVelocity();
    backRPS = backMotor.getVelocity();

    BaseStatusSignal.setUpdateFrequencyForAll(
        50,
        frontVoltage,
        backVoltage,
        frontSupplyCurrent,
        backSupplyCurrent,
        frontTorqueCurrent,
        backTorqueCurrent,
        frontTemperature,
        backTemperature,
        frontRPS,
        backRPS);

    frontMotor.optimizeBusUtilization();
    backMotor.optimizeBusUtilization();
  }

  private VoltageOut voltageControl(VoltageOut controller, double voltage) {
    return controller.withOutput(MathUtil.clamp(voltage, -12.0, 12.0));
  }

  @Override
  public void setFrontMotorVoltage(double voltage) {
    frontMotor.setControl(voltageControl(voltageRequest, voltage));
  }

  @Override
  public void setBackMotorVoltage(double voltage) {
    backMotor.setControl(voltageControl(voltageRequest, voltage));
  }

  @Override
  public void stop() {
    setFrontMotorVoltage(0);
    setBackMotorVoltage(0);
  }

  @Override
  public void updateInputs(IntakeIOInputs inputs) {
    inputs.frontVoltage = frontVoltage.getValueAsDouble();
    inputs.frontSupplyCurrent = frontSupplyCurrent.getValueAsDouble();
    inputs.frontTorqueCurrent = frontTorqueCurrent.getValueAsDouble();
    inputs.frontRPS = frontRPS.getValueAsDouble();
    inputs.frontTemperature = frontTemperature.getValueAsDouble();

    inputs.backVoltage = backVoltage.getValueAsDouble();
    inputs.backSupplyCurrent = backSupplyCurrent.getValueAsDouble();
    inputs.backTorqueCurrent = backTorqueCurrent.getValueAsDouble();
    inputs.backRPS = backRPS.getValueAsDouble();
    inputs.backTemperature = backTemperature.getValueAsDouble();
  }
}
