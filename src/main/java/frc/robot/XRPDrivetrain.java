// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.Encoder;
import edu.wpi.first.wpilibj.drive.DifferentialDrive;
import edu.wpi.first.wpilibj.shuffleboard.Shuffleboard;
import edu.wpi.first.wpilibj.shuffleboard.ShuffleboardTab;
import edu.wpi.first.wpilibj.xrp.XRPGyro;
import edu.wpi.first.wpilibj.xrp.XRPMotor;
import edu.wpi.first.wpilibj.xrp.XRPRangefinder;
import edu.wpi.first.wpilibj.xrp.XRPReflectanceSensor;

public class XRPDrivetrain {
  private static final double kGearRatio =
      (30.0 / 14.0) * (28.0 / 16.0) * (36.0 / 9.0) * (26.0 / 8.0); // 48.75:1
  private static final double kCountsPerMotorShaftRev = 12.0;
  private static final double kCountsPerRevolution = kCountsPerMotorShaftRev * kGearRatio; // 585.0
  private static final double kWheelDiameterInch = 2.3622; // 60 mm

  private ShuffleboardTab tab = Shuffleboard.getTab("Drivebase");

  // The XRP has the left and right motors set to
  // channels 0 and 1 respectively
  private final XRPMotor m_leftMotor = new XRPMotor(0);
  private final XRPMotor m_rightMotor = new XRPMotor(1);



  public void resetGyro() {
    gyro.reset();
  }

  private final XRPGyro gyro = new XRPGyro();
  /**
   * The robot should face upwards when on an incline and then drive itself up
   */
  public void driveUpIncline() {
    double pitch = gyro.getAngleX();
    double roll = gyro.getAngleY();

    double dutyCycle = pitch/10.0;
    if(pitch < 0.0){
      m_diffDrive.tankDrive(1.0, -1.0);
    }    else if(roll < -5.0){
      m_diffDrive.tankDrive(1.0, -1.0);
    } else if(roll > 5.0){
      m_diffDrive.tankDrive(-1.0,1.0);
    } else {
      m_diffDrive.tankDrive(dutyCycle, dutyCycle);
    }

  }

  private final XRPRangefinder rangeFinder = new XRPRangefinder();

  private final XRPReflectanceSensor refSensor = new XRPReflectanceSensor();

  public void stopAt12Inches() {
    System.out.println(rangeFinder.getDistanceInches());
    if(rangeFinder.getDistanceInches() < 12.0){
      // stops the robot
      m_diffDrive.tankDrive(0.0, 0.0);
    } else {
      m_diffDrive.tankDrive(1.0, 1.0);
    }
  }

  // The `XRP has onboard encoders that are hardcoded
  // to use DIO pins 4/5 and 6/7 for the left and right
  private final Encoder m_leftEncoder = new Encoder(4, 5);
  private final Encoder m_rightEncoder = new Encoder(6, 7);

  // Set up the differential drive controller
  private final DifferentialDrive m_diffDrive = new DifferentialDrive(m_leftMotor, m_rightMotor);

  /** Creates a new XRPDrivetrain. */
  public XRPDrivetrain() {
    // Use inches as unit for encoder distances
    m_leftEncoder.setDistancePerPulse((Math.PI * kWheelDiameterInch) / kCountsPerRevolution);
    m_rightEncoder.setDistancePerPulse((Math.PI * kWheelDiameterInch) / kCountsPerRevolution);
    resetEncoders();

    // Invert right side since motor is flipped
    m_rightMotor.setInverted(true);
    setupTab();
  }

  private void setupTab() {
    tab.addDouble("Gyro: Pitch", gyro::getAngleX);
    tab.addDouble("Gyro: Roll", gyro::getAngleY);
    tab.addDouble("Gyro: Yaw", gyro::getAngleZ);

    tab.addDouble("Range Finder: Distance Inches", rangeFinder::getDistanceInches);
    
    tab.addDouble("Reflectance Sensor: Left", refSensor::getLeftReflectanceValue);
    tab.addDouble("Reflectance Sensor: Right", refSensor::getRightReflectanceValue);
    
    tab.addDouble("speed", m_leftEncoder::getRate);
  }

  public void arcadeDrive(double xaxisSpeed, double zaxisRotate) {
    m_diffDrive.arcadeDrive(xaxisSpeed, zaxisRotate);
  }

  public void myArcadeDrive(double forwards, double right) {
    forwards = -forwards;
    forwards = MathUtil.applyDeadband(forwards, 0.1);
    right = MathUtil.applyDeadband(right, 0.1);

    double leftSpeed = 0;
    double rightSpeed = 0;

    leftSpeed = forwards + right;
    rightSpeed = forwards - right; 

    m_leftMotor.set(leftSpeed);
    m_rightMotor.set(rightSpeed);
  }

  public void tankDrive(double rightY, double leftY) {
    // System.out.println("LeftY");
    // System.out.println(leftY);
    m_leftMotor.set(leftY);
    m_rightMotor.set(rightY);
  }

  public void pointUp() {
    double pitch = gyro.getAngleX();
    double roll = gyro.getAngleY();
    // yaw is probably not needed because the yaw is relative to the starting point and not the tilt of the board
    double yaw = gyro.getAngleZ();

    if(roll > 5.0 || roll < -5.0) {
      double output = MathUtil.applyDeadband(
        MathUtil.clamp(roll/22.0, -1.0, 1.0),
        0.1
      );
      m_leftMotor.set(-output);
      m_rightMotor.set(output);
    } else {
      double output = MathUtil.applyDeadband(
        MathUtil.clamp(pitch/22.0, -1.0, 1.0),
        0.1
      );
      m_leftMotor.set(output);
      m_rightMotor.set(output);
    }
  }

  public void fieldRelativeArcade(double xaxisSpeed, double yaxisSpeed, double zaxisRotate) {
    double yawRad = Math.toRadians(gyro.getAngleZ());

    xaxisSpeed = -xaxisSpeed;
    yaxisSpeed = -yaxisSpeed;
    xaxisSpeed = MathUtil.applyDeadband(xaxisSpeed, 0.1);
    yaxisSpeed = MathUtil.applyDeadband(yaxisSpeed, 0.1);
    zaxisRotate = MathUtil.applyDeadband(zaxisRotate, 0.1);

    double leftSpeedNorthSouth = xaxisSpeed * Math.cos(yawRad) + xaxisSpeed * Math.sin(yawRad); 
    double rightSpeedNorthSouth = xaxisSpeed * Math.cos(yawRad) - xaxisSpeed * Math.sin(yawRad);

    double leftSpeedEastWest = yaxisSpeed * Math.sin(yawRad) - yaxisSpeed * Math.cos(yawRad);
    double rightSpeedEastWest = yaxisSpeed * Math.sin(yawRad) + yaxisSpeed * Math.cos(yawRad);

    double leftSpeed = leftSpeedNorthSouth + leftSpeedEastWest  + zaxisRotate;
    double rightSpeed = rightSpeedNorthSouth + rightSpeedEastWest - zaxisRotate; 

    if(leftSpeed > 1.0 || leftSpeed < -1.0 || rightSpeed > 1.0 || rightSpeed < -1.0){
      leftSpeed = leftSpeed / Math.max(Math.abs(leftSpeed), Math.abs(rightSpeed));
      rightSpeed = rightSpeed / Math.max(Math.abs(leftSpeed), Math.abs(rightSpeed));
    }
    
    m_leftMotor.set(leftSpeed);
    m_rightMotor.set(rightSpeed);
  }


  public void driveUntilTableEdge() {
    if(rangeFinder.getDistanceInches() > 5.0){
      m_diffDrive.arcadeDrive(1.0, 0.0);
    } else {
      m_diffDrive.arcadeDrive(-1.0, 1.0);
    }
  }

  public void resetEncoders() {
    m_leftEncoder.reset();
    m_rightEncoder.reset();
  }

  public double getLeftDistanceInch() {
    return m_leftEncoder.getDistance();
  }

  public double getRightDistanceInch() {
    return m_rightEncoder.getDistance();
  }
}
