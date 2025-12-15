package frc.robot.Subsystems.Drive;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.simulation.RoboRioSim;
import org.ironmaple.simulation.drivesims.SwerveModuleSimulation;
import org.ironmaple.simulation.motorsims.SimulatedMotorController;
import org.littletonrobotics.junction.Logger;

public class ModuleIOSim implements ModuleIO {
  private SwerveModuleSimulation module;

  private SimulatedMotorController.GenericMotorController driveMotor;
  private int moduleNum;

  private SimulatedMotorController.GenericMotorController turnMotor;

  private double driveRequestedVoltage = 0.0;

  private double turnRequestedVoltage = 0.0;

  public ModuleIOSim(SwerveModuleSimulation module, int moduleNum) {
    if (module.equals(null)) {
      System.out.println("Module is null");
    }

    this.module = module;

    this.moduleNum = moduleNum;
    driveMotor =
        module.useGenericMotorControllerForDrive().withCurrentLimit(Current.ofBaseUnits(100, Amps));

    turnMotor =
        module.useGenericControllerForSteer().withCurrentLimit(Current.ofBaseUnits(120, Amps));
  }

  @Override
  public void setDriveVoltage(double voltage) {
    driveMotor.requestVoltage(Voltage.ofBaseUnits(voltage, Volts));
  }

  @Override
  public void setTurnVoltage(double voltage) {
    turnMotor.requestVoltage(Voltage.ofBaseUnits(voltage, Volts));
  }

  @Override
  public void setDriveSpeed(double speed) {
    // System.out.println("DriveSpeed is being set");

    driveRequestedVoltage = speed * 12;
    RoboRioSim.setVInVoltage(speed);
    Logger.recordOutput("Swerve Module " + moduleNum + " Turn Voltage", driveRequestedVoltage);
  }

  @Override
  public void setTurnSpeed(double speed) {
    turnRequestedVoltage = speed; // turnMotor.requestVoltage(Volts.of(speed));
    Logger.recordOutput("Swerve Module " + moduleNum + " Turn Voltage", turnRequestedVoltage);
  }

  @Override
  public void resetDriveEncoder() {

    // Figure out later
  }

  @Override
  public void resetTurnEncoder() {
    // Figure out later
  }

  @Override
  public void updateInputs(ModuleIOInputs inputs) {
    driveMotor.requestVoltage(Volts.of(driveRequestedVoltage));
    turnMotor.requestVoltage(Volts.of(turnRequestedVoltage));
    inputs.driveVoltage = module.getDriveMotorAppliedVoltage().in(Volts);
    inputs.turnVoltage = module.getSteerMotorAppliedVoltage().in(Volts);

    inputs.driveCurrent = module.getDriveMotorSupplyCurrent().in(Amps);
    inputs.turnCurrent = module.getSteerMotorSupplyCurrent().in(Amps);

    inputs.absEncoderValue = module.getSteerAbsoluteAngle().in(Radians);
    inputs.absEncoderConnected = true;

    inputs.driveEncoderValue =
        module.getDriveEncoderUnGearedPosition().in(Rotations)
            * SwerveConstants.DRIVE_MOTOR_PCONVERSION;

    inputs.turnEncoderValue =
        module.getSteerRelativeEncoderPosition().in(Rotations)
            * SwerveConstants.TURN_MOTOR_PCONVERSION;

    inputs.driveVelocity =
        module.getDriveEncoderUnGearedSpeed().in(RotationsPerSecond)
            * SwerveConstants.DRIVE_MOTOR_VCONVERSION;
    inputs.turnVelocity =
        module.getSteerRelativeEncoderVelocity().in(RotationsPerSecond)
            * SwerveConstants.TURN_MOTOR_VCONVERSION;

    inputs.moduleNumebr = moduleNum;
  }
}
