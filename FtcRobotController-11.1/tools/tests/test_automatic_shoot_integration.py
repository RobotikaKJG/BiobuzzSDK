#!/usr/bin/env python3
"""Exercise production automatic shooting state machines against temporary hardware stubs."""
from pathlib import Path
import tempfile, subprocess
root=Path(__file__).resolve().parents[2]
base=root/'TeamCode/src/main/java/org/firstinspires/ftc/teamcode'
temporary=tempfile.TemporaryDirectory(prefix='auto-shoot-integration-')
work=Path(temporary.name)
pkg='org.firstinspires.ftc.teamcode'
def stub(rel, body):
    path=work/(rel+'.java'); path.parent.mkdir(parents=True, exist_ok=True); path.write_text(body); return str(path)
files=[]
files.append(stub('org/firstinspires/ftc/teamcode/HardwareInterface/Motor/MotorConstants', '''package org.firstinspires.ftc.teamcode.HardwareInterface.Motor;
public final class MotorConstants { public static final double OUTTAKE_TICKS_PER_REVOLUTION=28; public static final int outtake1=6,outtake2=7,outtake=8; }'''))
files.append(stub('org/firstinspires/ftc/teamcode/HardwareInterface/Motor/MotorControl', '''package org.firstinspires.ftc.teamcode.HardwareInterface.Motor;
public final class MotorControl { public double v1=1400,v2=1400; public double getMotorVelocity(int i) { return i==7?v2:v1; } public double getLastCommandedVelocity(int i) { return 1400; } }'''))
files.append(stub('com/qualcomm/robotcore/hardware/Servo', '''package com.qualcomm.robotcore.hardware;
public class Servo { private double position;public int writes;public boolean failNext;public void setPosition(double p){if(failNext){failNext=false;throw new RuntimeException("synthetic servo write failure");}position=p;writes++;}public double getPosition(){return position;} }'''))
files.append(stub('com/qualcomm/robotcore/hardware/HardwareMap', '''package com.qualcomm.robotcore.hardware;
public final class HardwareMap { private final java.util.Map<String,Object> hardware=new java.util.HashMap<>();public <T> T get(Class<T> type,String name){if(!hardware.containsKey(name)){try{hardware.put(name,type.newInstance());}catch(Exception e){throw new RuntimeException(e);}}return type.cast(hardware.get(name));} }'''))
for name in ['AnalogInput','CRServo','DcMotorSimple']:
 files.append(stub('com/qualcomm/robotcore/hardware/'+name,'package com.qualcomm.robotcore.hardware;public class '+name+' {}'))
files.append(stub('org/firstinspires/ftc/teamcode/Main/GlobalVariables', '''package org.firstinspires.ftc.teamcode.Main;
public final class GlobalVariables { public static boolean isAutonomous=false,far=false; public static double outtakeTargetSpeed=1400; public static Alliance alliance=Alliance.Red; }'''))
files.append(stub('org/firstinspires/ftc/teamcode/HardwareInterface/Sensor/SensorControl', '''package org.firstinspires.ftc.teamcode.HardwareInterface.Sensor;
public final class SensorControl {
 public ShotObservation input; public boolean ball=true;public double lastTurretAngle=Double.NaN;public int goalClusterOverride;
 public ShotObservation getShotObservation() { return input; }
 public void setMinimumGoalCalibrationTags(int n) {}
 public void configureCameraForAutomaticShooting(boolean automatic) {}
 public void setGoalClusterOverride(int firstTag) {goalClusterOverride=firstTag;}
 public void recordTurretAngle(long timestampNs,double physicalAngleRadians) {lastTurretAngle=physicalAngleRadians;}
 public boolean isTransferBall() { return ball; } public boolean isIntakeBall() { return false; }
 public double getTurretTargetAngleDegrees() { return 0; }
 public static final class ShotObservation {
 public final long timestampNs,velocityTimestampNs,goalCaptureNs;
 public final double xIn,yIn,headingRad,vxInPerSec,vyInPerSec,omegaRadPerSec,goalXIn,goalYIn,goalHeightIn;
 public ShotObservation(long n,long v,long g,double x,double y,double h,double vx,double vy,double w,double gx,double gy,double gh) { timestampNs=n;velocityTimestampNs=v;goalCaptureNs=g;xIn=x;yIn=y;headingRad=h;vxInPerSec=vx;vyInPerSec=vy;omegaRadPerSec=w;goalXIn=gx;goalYIn=gy;goalHeightIn=gh; }
 }
}'''))
for rel in ['Main/Alliance.java','HardwareInterface/Servo/ServoControl.java','HardwareInterface/Servo/ServoConstants.java','Subsystems/SubsystemState.java','Subsystems/Outtake/OuttakeStates.java','Subsystems/Outtake/OuttakeConstants.java','Subsystems/Intake/IntakeStates.java','Subsystems/Outtake/AutomaticShoot/AutomaticShootController.java','Subsystems/Outtake/AutomaticShoot/AutomaticShootConfig.java','Subsystems/Outtake/AutomaticShoot/ShotSolver.java','Subsystems/Outtake/TurretServo/TurretServoControl.java','Subsystems/Outtake/AutoCycleShoot/AutoCycleShootControl.java','Subsystems/Outtake/AutoCycleShoot/AutoCycleShootLogic.java']:
 files.append(str(base/rel))
for directory in ['Intake/AutoIntakeTransfer','Intake/IntakeMotor','Intake/LockServo','Intake/TransferMotor','Intake/LED','Outtake/AutoCycleShoot','Outtake/AutoOuttakeFarClose','Outtake/AutoResetPos','Outtake/OuttakeMotor','Outtake/TurretServo']:
 files.extend(str(p) for p in (base/'Subsystems'/directory).glob('*States.java'))
files.append(stub('IntegrationHarness', '''
import org.firstinspires.ftc.teamcode.HardwareInterface.Motor.*;
import org.firstinspires.ftc.teamcode.HardwareInterface.Sensor.*;
import org.firstinspires.ftc.teamcode.HardwareInterface.Servo.*;
import org.firstinspires.ftc.teamcode.Subsystems.Outtake.*;
import org.firstinspires.ftc.teamcode.Subsystems.Outtake.AutomaticShoot.*;
import org.firstinspires.ftc.teamcode.Subsystems.Outtake.TurretServo.*;
import org.firstinspires.ftc.teamcode.Subsystems.Outtake.AutoCycleShoot.*;
import org.firstinspires.ftc.teamcode.Subsystems.Intake.*;
import org.firstinspires.ftc.teamcode.Subsystems.Intake.LockServo.*;
import org.firstinspires.ftc.teamcode.Subsystems.Intake.IntakeMotor.*;
import org.firstinspires.ftc.teamcode.Subsystems.Intake.TransferMotor.*;
public final class IntegrationHarness {
 static int passed;
 static void check(boolean b,String s) { if(!b) throw new AssertionError(s); passed++; }
 static void config() {
 AutomaticShootConfig.calibrationConfirmed=true;AutomaticShootConfig.motionAllowed=true;
 AutomaticShootConfig.distanceInches=new double[]{50,150};AutomaticShootConfig.rpm=new double[]{3000,3000};AutomaticShootConfig.flightTimeSec=new double[]{.5,.5};
 AutomaticShootConfig.calibrationGoalHeightInches=40; AutomaticShootConfig.commandLatencySec=.1;AutomaticShootConfig.shooterForwardInches=0;AutomaticShootConfig.shooterLeftInches=0;
 AutomaticShootConfig.maxRobotSpeedInchesPerSec=50;AutomaticShootConfig.maxAngularSpeedRadPerSec=2;AutomaticShootConfig.maxAccelerationInchesPerSec2=100;
 AutomaticShootConfig.maximumRpm=4000;AutomaticShootConfig.turretDegreesPerSec=1e8;AutomaticShootConfig.turretSettleSec=0;AutomaticShootConfig.readyHoldSec=0;
 AutomaticShootConfig.maxPoseAgeSec=.2;AutomaticShootConfig.maxVisionAgeSec=.2;OuttakeConstants.latchOpenSettleSec=0;OuttakeConstants.servoOpenWait=0;OuttakeConstants.oneBallWait=0;OuttakeConstants.shootFeedMaxSec=3.5;OuttakeConstants.turretServo1Mult=1;OuttakeConstants.turretServo2Mult=1;
 }
 static final class Fixture {
 SensorControl s=new SensorControl();MotorControl m=new MotorControl();com.qualcomm.robotcore.hardware.HardwareMap hw=new com.qualcomm.robotcore.hardware.HardwareMap();ServoControl servos=new ServoControl(hw);TurretServoControl t;AutomaticShootController c;AutoCycleShootControl feed;AutoCycleShootLogic logic;
 Fixture() { this(null); }
 Fixture(java.util.function.DoubleSupplier feedback) { t=new TurretServoControl(servos,s,feedback);c=new AutomaticShootController(s,m,t);feed=new AutoCycleShootControl(m,c);logic=new AutoCycleShootLogic(s,m,c);IntakeStates.setInitialStates();OuttakeStates.setInitialStates(); t.setAutomaticShootController(c);c.reset(true);fresh(); }
 void fresh() { fresh(0,100,0); }
 void fresh(double heading,double gx,double gy) { long n=System.nanoTime();s.input=new SensorControl.ShotObservation(n,n,n,0,0,heading,0,0,0,gx,gy,40); }
 void pump() throws Exception { for(int i=0;i<8;i++) { fresh();c.update();t.update();feed.update();logic.update();c.enforceFeedInterlock();Thread.sleep(2); } }
 }
 public static void main(String[] a) throws Exception {
 config();Fixture f=new Fixture();check(f.s.goalClusterOverride==34,"automatic Red selects the confirmed goal cluster 34-37");f.c.reset(false);check(f.s.goalClusterOverride==0,"regular mode restores alliance and field-half goal selection");f.c.reset(true);check(f.s.goalClusterOverride==34,"automatic Red restores its fixed goal cluster on reinitialization");f.pump();check(f.c.isFeedPermitted(),"valid calibrated target permits feeding");check(Double.isFinite(f.s.lastTurretAngle),"quiet settled turret publishes capture-angle history");check(OuttakeStates.getAutoCycleShootState()!=AutoCycleShootStates.idle,"loaded queue starts automatic sequence");OuttakeStates.setAutoCycleShootState(AutoCycleShootStates.turnTransfer);f.feed.update();check(IntakeStates.getTransferMotorState()==TransferMotorStates.forward,"valid shot feeds queue");
 f.m.v2=1000;check(!f.c.isFeedPermitted(),"final guard checks RPM even before controller update");f.fresh();f.c.update();f.feed.update();f.c.enforceFeedInterlock();check(!f.c.isFeedPermitted(),"slower flywheel loss blocks feed");check(IntakeStates.getTransferMotorState()==TransferMotorStates.idle,"RPM loss stops transfer");check(IntakeStates.getLockServoState()==LockServoStates.lock,"RPM loss closes latch");
 f.m.v2=1400;f.pump();check(f.c.isFeedPermitted(),"recovered flywheel permits feeding");
 long n=System.nanoTime();f.s.input=new SensorControl.ShotObservation(n,n,n-1_000_000_000L,0,0,0,0,0,0,100,0,40);check(!f.c.isFeedPermitted(),"stale vision immediately blocks feed");f.c.update();f.feed.update();f.c.enforceFeedInterlock();check(f.c.getCommandedRpm()==0,"stale goal clears wheel command");check(IntakeStates.getLockServoState()==LockServoStates.lock,"stale goal keeps gate locked");
 f.pump();f.c.setArmed(false);f.fresh();f.c.update();f.c.enforceFeedInterlock();check(!f.c.isArmed(),"manual disarm stays latched");f.pump();check(!f.c.isArmed(),"new targets cannot rearm");f.c.setArmed(true);f.pump();check(f.c.isFeedPermitted(),"explicit resume rearms");
 f.fresh(0,-100,0);f.c.update();f.t.update();f.c.update();check(!f.c.isFeedPermitted(),"unreachable clamped turret bearing blocks feed");
 f=new Fixture();AutomaticShootConfig.calibrationConfirmed=false;f.c.update();f.c.enforceFeedInterlock();check(f.c.getCommandedRpm()==0,"uncalibrated shooter commands zero RPM");check(!f.c.isFeedPermitted(),"uncalibrated shooter never feeds");
 config();f=new Fixture();f.pump();Thread.sleep(250);f.fresh();check(!f.c.isFeedPermitted(),"fresh goal with stale turret/aim command cannot feed");
 config();f=new Fixture();f.pump();
 for(AutoCycleShootStates state : new AutoCycleShootStates[]{AutoCycleShootStates.recalibrate,AutoCycleShootStates.activate,AutoCycleShootStates.stop,AutoCycleShootStates.deactivate,AutoCycleShootStates.turnTransferBack}) {
 OuttakeStates.setAutoCycleShootState(state);IntakeStates.setIntakeMotorState(IntakeMotorStates.forward);IntakeStates.setTransferMotorState(TransferMotorStates.forward);IntakeStates.setLockServoState(LockServoStates.unlock);
 f.c.enforceFeedInterlock();check(IntakeStates.getTransferMotorState()==TransferMotorStates.idle,"non-feed state stops transfer: "+state);check(IntakeStates.getLockServoState()==LockServoStates.lock,"non-feed state locks latch: "+state);
 }
 config();f=new Fixture();f.pump();f.s.ball=false;OuttakeConstants.shootFeedMinSec=0;OuttakeConstants.shootClearHoldSec=0;f.logic.update();f.c.enforceFeedInterlock();check(IntakeStates.getTransferMotorState()==TransferMotorStates.idle,"empty-queue burst completion halts transfer immediately");check(IntakeStates.getLockServoState()==LockServoStates.lock,"empty-queue burst completion closes latch");
 config();f=new Fixture();f.pump();IntakeStates.setManualStop(true);f.c.update();f.c.enforceFeedInterlock();check(!f.c.isArmed(),"manual stop latch disarms automatic mode");check(IntakeStates.getTransferMotorState()==TransferMotorStates.idle,"manual stop halts feed");
 config();f=new Fixture();f.pump();AutomaticShootConfig.turretDegreesPerSec=90;f.fresh(0,50,86.6025403784);f.c.update();f.t.update();f.c.update();check(!f.c.isFeedPermitted(),"new turret sweep cannot be treated as instant physical arrival");check(Double.isNaN(f.s.lastTurretAngle),"active sweep marks camera orientation unknown");
 config();AutomaticShootConfig.turretDegreesPerSec=90;f=new Fixture();f.c.update();f.t.update();f.c.update();check(!f.c.isFeedPermitted(),"unknown startup turret position blocks immediate feeding");check(Double.isNaN(f.s.lastTurretAngle),"unknown startup position is excluded from camera history");
 config();f=new Fixture();f.pump();OuttakeConstants.shootFeedMaxSec=0;f.logic.update();f.c.enforceFeedInterlock();check(!f.c.isArmed(),"feed timeout disarms before legacy sequence can restart");check(f.c.getStatus().contains("timeout"),"jam reason is shown");f.pump();check(!f.c.isArmed(),"ball still present cannot restart after jam");check(f.c.getStatus().contains("timeout"),"jam reason persists while paused");check(IntakeStates.getTransferMotorState()==TransferMotorStates.idle,"jam holds transfer stopped");
 config();f=new Fixture();f.servos.setTurretServosPos(.7,true);check(Math.abs(f.servos.getServoPos(1)-.7)<1e-10,"automatic tracking bypasses legacy fixed-forward lock");check(Math.abs(f.servos.getServoPos(2)-.7)<1e-10,"automatic servo pair receives both commands");f.servos.setTurretServosPos(.8);check(Math.abs(f.servos.getServoPos(1)-OuttakeConstants.getTurretStartPos())<1e-10,"legacy callers retain fixed-forward lock");
 f.servos.setTurretServosPos(2,true);check(Math.abs(f.servos.getServoPos(1)-OuttakeConstants.turretServoMax)<1e-10,"automatic bypass retains upper mechanical clamp");f.servos.setTurretServosPos(-1,true);check(Math.abs(f.servos.getServoPos(2)-OuttakeConstants.turretServoMin)<1e-10,"automatic bypass retains lower mechanical clamp");
 OuttakeConstants.turretServo1Mult=.9;OuttakeConstants.turretServo2Mult=.8;f.servos.setTurretServosPos(.65,true);check(Math.abs(f.servos.getServoPos(1)-.585)<1e-10,"automatic pair preserves servo1 multiplier");check(Math.abs(f.servos.getServoPos(2)-.52)<1e-10,"automatic pair preserves servo2 multiplier");
 com.qualcomm.robotcore.hardware.Servo pair1=f.hw.get(com.qualcomm.robotcore.hardware.Servo.class,"turretServo1");com.qualcomm.robotcore.hardware.Servo pair2=f.hw.get(com.qualcomm.robotcore.hardware.Servo.class,"turretServo2");int writesBefore=pair1.writes;pair2.failNext=true;try{f.servos.setTurretServosPos(.6,true);}catch(RuntimeException expected){}f.servos.setTurretServosPos(.6,true);check(pair1.writes==writesBefore+2,"failed pair command retries both servo writes");check(Math.abs(pair2.getPosition()-.48)<1e-10,"failed pair command eventually writes servo2");
 config();AutomaticShootConfig.turretDegreesPerSec=Double.NaN;final double[] measuredDegrees={0};f=new Fixture(()->measuredDegrees[0]);f.pump();check(f.t.hasAngleFeedback(),"connected measurement reports feedback capability");check(f.c.isFeedPermitted(),"measured physical angle permits readiness without modeled travel rate");check(Math.abs(f.s.lastTurretAngle)<1e-10,"camera receives physical measured zero without servo trim");
 measuredDegrees[0]=20;f.fresh();f.t.update();f.c.update();check(Math.abs(f.s.lastTurretAngle-Math.toRadians(20))<1e-10,"physical angle change reaches capture history during motion");check(!f.c.isFeedPermitted(),"physical bearing mismatch blocks feeding despite commanded alignment");check(!f.t.isSettledForAutomaticShot(0,System.nanoTime()),"measured angle overrides commanded angle for readiness");
 measuredDegrees[0]=60;f.fresh(0,50,86.6025403784);f.c.update();f.t.update();f.c.update();check(Math.abs(f.s.lastTurretAngle-Math.toRadians(60))<1e-10,"capture history follows changing measured angle without a quiet command window");check(f.c.isFeedPermitted(),"matching measured bearing restores readiness at the new target");
 measuredDegrees[0]=Double.NaN;f.fresh(0,50,86.6025403784);f.t.update();f.c.update();f.c.enforceFeedInterlock();check(Double.isNaN(f.s.lastTurretAngle),"invalid feedback excludes camera angle history");check(!f.c.isFeedPermitted(),"invalid feedback blocks readiness");check(IntakeStates.getTransferMotorState()==TransferMotorStates.idle,"invalid feedback stops queue feed");
 measuredDegrees[0]=0;f.pump();check(f.c.isFeedPermitted(),"valid feedback recovery restores readiness");
 System.out.println("Passed "+passed+" integration assertions");
 }
}
'''))
classes=work/'classes'; classes.mkdir()
subprocess.run(['javac','--release','8','-Xlint:-options','-d',str(classes),*files],check=True)
subprocess.run(['java','-cp',str(classes),'IntegrationHarness'],check=True)
temporary.cleanup()
