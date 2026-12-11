package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.*;
import static org.mockito.ArgumentMatchers.anyBoolean;
import static org.mockito.ArgumentMatchers.anyDouble;
import static org.mockito.Mockito.doAnswer;
import static org.mockito.Mockito.doReturn;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.never;
import static org.mockito.Mockito.spy;
import static org.mockito.Mockito.verify;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import java.lang.reflect.Proxy;
import java.util.HashMap;
import java.util.HashSet;
import java.util.Map;
import java.util.Set;

import org.firstinspires.ftc.teamcode.actions.Action;
import org.firstinspires.ftc.teamcode.actions.CollectAction;
import org.firstinspires.ftc.teamcode.actions.ShootAction;
import org.firstinspires.ftc.teamcode.autonomous.framework.Alliance;
import org.firstinspires.ftc.teamcode.autonomous.paths.FieldPoses;
import org.firstinspires.ftc.teamcode.control.outtake.OuttakeControl;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.intake.Spinner;
import org.firstinspires.ftc.teamcode.subsystems.outtake.Outtake;
import org.firstinspires.ftc.teamcode.subsystems.outtake.Shooter;
import org.firstinspires.ftc.teamcode.utility.shooterUtility.TurretAim;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

/** Critical motor shutdown/restart checks with simulated hardware. */
public class MechanismLifecycleTest {
    private final Map<String, Double> powers = new HashMap<>();
    private final Map<String, Double> servoPositions = new HashMap<>();
    private final Set<String> blockedBeams = new HashSet<>();
    private double flywheelVelocity;
    private double batteryVoltage;
    private String failingMotor;
    private final HardwareMap map = new HardwareMap(null, null) {
        @Override public <T> T get(Class<? extends T> type, String name) {
            if (type == AnalogInput.class) return type.cast(new AnalogInput(null, 0));
            Class<?>[] interfaces = type == Servo.class
                    ? new Class<?>[]{Servo.class, PwmControl.class} : new Class<?>[]{type};
            return type.cast(Proxy.newProxyInstance(type.getClassLoader(), interfaces,
                    (proxy, method, args) -> {
                        if (method.getName().equals("setPower")) {
                            if (name.equals(failingMotor)) throw new IllegalStateException("Motor failure");
                            powers.put(name, (Double) args[0]);
                        }
                        if (method.getName().equals("setPosition")) {
                            servoPositions.put(name, (Double) args[0]);
                        }
                        if (method.getName().equals("getVelocity") && name.equals("flywheel")) {
                            return flywheelVelocity;
                        }
                        if (method.getName().equals("getVoltage") && type == VoltageSensor.class) {
                            return batteryVoltage;
                        }
                        if (method.getName().equals("getState") && type == DigitalChannel.class) {
                            return blockedBeams.contains(name);
                        }
                        if (method.getName().equals("hashCode")) return System.identityHashCode(proxy);
                        if (method.getName().equals("equals")) return proxy == args[0];
                        if (method.getReturnType() == boolean.class) return false;
                        if (method.getReturnType() == int.class) return 0;
                        if (method.getReturnType() == double.class) return 0.0;
                        return null;
                    }));
        }
    };

    private double previousShotSettleTimeMs;
    private double previousMinSampleMs;
    private double previousVoltageRefreshMs;
    private boolean previousRecoveryBoostEnabled;

    @Before public void bypassShotSettleDelay() {
        previousShotSettleTimeMs = Shooter.shotSettleTimeMs;
        Shooter.shotSettleTimeMs = 0;
        // Tests call update() microseconds apart: take a speed sample and read the voltage on every update
        previousMinSampleMs = Shooter.minSampleMs;
        Shooter.minSampleMs = 0;
        previousVoltageRefreshMs = Shooter.voltageRefreshMs;
        Shooter.voltageRefreshMs = 0;
        previousRecoveryBoostEnabled = Shooter.recoveryBoostEnabled;
    }

    @After public void resetShooterSettings() {
        Shooter.flywheelTargetRPM = 0;
        Shooter.shotSettleTimeMs = previousShotSettleTimeMs;
        Shooter.minSampleMs = previousMinSampleMs;
        Shooter.voltageRefreshMs = previousVoltageRefreshMs;
        Shooter.recoveryBoostEnabled = previousRecoveryBoostEnabled;
    }

    @Test public void intakeStopImmediatelyZerosBothMotorsAndClearsCommands() {
        Intake intake = new Intake(map);
        intake.init();
        double closedPosition = servoPositions.get("blocker");
        intake.transfer.openBlocker();
        intake.intakeIn(0.8);
        intake.update();
        assertEquals(0.8, powers.get("spinner"), 0);
        assertEquals(0.8, powers.get("transfer"), 0);
        assertNotEquals(closedPosition, servoPositions.get("blocker"), 0);

        intake.stop();
        assertIntakeStopped(); // No update is required to stop physical output.
        assertEquals(closedPosition, servoPositions.get("blocker"), 0);
        assertFalse(intake.transfer.isBlockerOpen());
        intake.update();
        assertIntakeStopped(); // An old command cannot restart the motors.
    }

    @Test public void outtakeStopZerosFlywheelsAndCancelsTurretMotion() {
        Outtake outtake = new Outtake(map);
        outtake.init();
        outtake.shooter.setTargetRPM(2000);
        outtake.turret.turnTurretLeft();
        outtake.update(); // First update only starts the speed window; the PID waits for a sample
        outtake.update();
        assertTrue(powers.get("flywheel") > 0);
        assertFalse(outtake.turret.isTurretAtTarget());

        outtake.stop();
        assertShooterStopped(outtake.shooter);
        assertTrue(outtake.turret.isTurretAtTarget());
        outtake.update();
        assertShooterStopped(outtake.shooter);
    }

    @Test public void shooterConstructionAndInitDiscardOldTunerTarget() {
        Shooter.flywheelTargetRPM = 2500; // Previous OpMode exited with a live static target.
        Shooter shooter = new Shooter(map);
        assertShooterStopped(shooter);
        shooter.setTargetRPM(2000);
        shooter.update();
        shooter.init();
        assertShooterStopped(shooter);
        shooter.update();
        assertShooterStopped(shooter);
    }

    @Test public void intakeStillStopsTransferWhenSpinnerStopFails() {
        Intake intake = new Intake(map);
        intake.intakeIn(0.8);
        intake.update();
        failingMotor = "spinner";
        assertThrows(IllegalStateException.class, intake::stop);
        assertEquals(0, powers.get("transfer"), 0);
    }

    @Test public void outtakeStillStopsTurretWhenFlywheelMotorFails() {
        Outtake outtake = new Outtake(map);
        outtake.init();
        outtake.shooter.setTargetRPM(2000);
        outtake.turret.turnTurretLeft();
        outtake.update();
        failingMotor = "flywheel";
        assertThrows(IllegalStateException.class, outtake::stop);
        assertEquals(0, outtake.shooter.getTargetRPM(), 0);
        assertTrue(outtake.turret.isTurretAtTarget());
    }

    @Test public void flywheelCompensatesForBatteryVoltageAndClampsPower() {
        map.voltageSensor.put("battery", map.get(VoltageSensor.class, "battery"));
        Shooter.recoveryBoostEnabled = false; // Target 100 from rest would otherwise get the boost power
        Shooter shooter = new Shooter(map);
        // Keep the encoder stationary and choose a target that leaves power headroom.
        shooter.setTargetRPM(100);

        batteryVoltage = 12;
        shooter.update();
        shooter.update();
        double nominalPower = powers.get("flywheel");
        assertEquals((Shooter.p + Shooter.f) * 100, nominalPower, 1e-9);

        // Below 12 V (a dip or brownout) is treated as 12 V: compensation never boosts above nominal
        batteryVoltage = 10;
        shooter.update();
        assertEquals(nominalPower, powers.get("flywheel"), 1e-9);

        batteryVoltage = 14;
        shooter.update();
        assertEquals(nominalPower * 12.0 / 14.0, powers.get("flywheel"), 1e-9);

        // The highest recent reading is the battery level, so a lower reading (a dip) doesn't add power
        batteryVoltage = 13;
        shooter.update();
        assertEquals(nominalPower * 12.0 / 14.0, powers.get("flywheel"), 1e-9);

        // An invalid reading is ignored; the recent level stays
        batteryVoltage = Double.NaN;
        shooter.update();
        assertEquals(nominalPower * 12.0 / 14.0, powers.get("flywheel"), 1e-9);

        batteryVoltage = 10;
        shooter.setTargetRPM(2000);
        shooter.update();
        assertEquals(1.0, powers.get("flywheel"), 0);
    }

    @Test public void flywheelPowerIsCappedNearTarget() {
        double previousBoostPower = Shooter.recoveryBoostPower;
        Shooter.recoveryBoostEnabled = true; // Restored in @After
        Shooter.recoveryBoostPower = 1.0; // Above the cap, so the cap is what limits the power
        try {
            Shooter shooter = new Shooter(map);
            // Encoder stays still (0 RPM). Target 100 is within the 150 RPM band, so the cap applies.
            shooter.setTargetRPM(100);
            shooter.update();
            shooter.update();
            assertEquals(Shooter.nearTargetMaxPower, powers.get("flywheel"), 0);

            // 2000 RPM away: no cap, full power
            shooter.setTargetRPM(2000);
            shooter.update();
            assertEquals(1.0, powers.get("flywheel"), 0);
        } finally {
            Shooter.recoveryBoostPower = previousBoostPower;
        }
    }

    @Test public void shootingWaitsForPermissionAndReadinessThenFeedsThroughRpmDip() {
        Intake intake = new Intake(map);
        intake.init();
        double closedPosition = servoPositions.get("blocker");
        Outtake outtake = preparedOuttake();
        boolean[] settled = {false};
        ShootAction shot = new ShootAction(outtake, intake, () -> settled[0], 5);
        shot.start();

        shot.update();
        outtake.updateShooting(1);
        assertTrue(outtake.shooter.getTargetRPM() > 0);
        assertFalse(outtake.isFiring());

        settled[0] = true;
        shot.update();
        outtake.updateShooting(1);
        assertFalse(outtake.isFiring()); // Flywheel is still at zero measured RPM.

        Shooter.shotSettleTimeMs = 150;
        flywheelVelocity = outtake.shooter.RPMToVel(outtake.shooter.getTargetRPM());
        outtake.shooter.update();
        outtake.updateShooting(1);
        assertFalse(outtake.isFiring());

        Shooter.shotSettleTimeMs = 0;
        outtake.updateShooting(1);
        assertTrue(outtake.isFiring());
        intake.updateCommands(outtake.isFiring());
        intake.update();
        assertNotEquals(closedPosition, servoPositions.get("blocker"), 0);

        flywheelVelocity = 0;
        outtake.shooter.update();
        outtake.updateShooting(1);
        assertTrue(outtake.isFiring());
        shot.stop();
        assertEquals(Action.Result.CANCELLED, shot.result());
        assertFalse(outtake.isFiring());
        assertIntakeStopped();
        assertEquals(closedPosition, servoPositions.get("blocker"), 0);
    }

    @Test public void shotTimeoutStopsTheFeedWithoutAnotherHardwareUpdate() throws InterruptedException {
        Intake intake = new Intake(map);
        intake.init();
        double closedPosition = servoPositions.get("blocker");
        intake.updateCommands(true);
        intake.update();
        ShootAction shot = new ShootAction(preparedOuttake(), intake, () -> false, 0.001);
        shot.start();
        Thread.sleep(10);
        shot.update();

        assertEquals(Action.Result.TIMED_OUT, shot.result());
        assertIntakeStopped();
        assertEquals(closedPosition, servoPositions.get("blocker"), 0);
    }

    @Test public void optionalEmptyShotFinishesWithoutStartingTheFeed() throws InterruptedException {
        Intake intake = new Intake(map);
        intake.init();
        Outtake outtake = preparedOuttake();
        outtake.setZoneRequired(false);
        outtake.shooter = spy(outtake.shooter);
        doReturn(true).when(outtake.shooter).isAtRPM(anyDouble());
        ShootAction shot = new ShootAction(outtake, intake, () -> true, 5, true);
        shot.start();
        shot.update();
        assertEquals(Action.Result.RUNNING, shot.result());
        outtake.updateShooting(0);
        assertTrue(outtake.isReadyToFire());
        assertFalse(outtake.isAutomaticFiring());

        Thread.sleep(225);
        shot.update();
        assertEquals(Action.Result.SUCCEEDED, shot.result());
        assertFalse(outtake.isFiring());
        assertTrue(outtake.isFlywheelEnabled());
    }

    @Test public void preloadAndPostPathShotsWaitTheSameTimeBeforeRequestingFeed() throws InterruptedException {
        Intake intake = new Intake(map);
        Outtake outtake = mock(Outtake.class);
        double previousDelay = ShootAction.postPathDelaySeconds;
        try {
            ShootAction.postPathDelaySeconds = 0.5;
            ShootAction afterPath = ShootAction.afterPath(outtake, intake, 5, false);
            ShootAction preload = ShootAction.preload(outtake, intake, () -> true, 5);
            afterPath.start();
            preload.start();
            afterPath.update();
            preload.update();
            verify(outtake, never()).requestFire();
            verify(outtake, never()).requestFireAtSettledSpeed();

            Thread.sleep(550);
            afterPath.update();
            preload.update();
            verify(outtake).requestFire();
            verify(outtake).requestFireAtSettledSpeed();
        } finally {
            ShootAction.postPathDelaySeconds = previousDelay;
        }
    }

    @Test public void afterPathShotCanUseThePreloadAimOffset() {
        Intake intake = new Intake(map);
        Outtake outtake = mock(Outtake.class);
        ShootAction plain = ShootAction.afterPath(outtake, intake, 5, false);
        plain.start();
        plain.stop();
        verify(outtake, never()).setPreloadAimOffset(anyBoolean());

        ShootAction startSide = ShootAction.afterPath(outtake, intake, 5, false, () -> true, () -> true);
        startSide.start();
        verify(outtake).setPreloadAimOffset(true);
        verify(outtake, never()).setPreloadAimOffset(false);
        startSide.stop();
        verify(outtake).setPreloadAimOffset(false);
    }

    @Test public void preloadRequiresContinuousTimeInRangeAndLatchesTheFeed() throws InterruptedException {
        Outtake outtake = preparedOuttake();
        outtake.setZoneRequired(false);
        outtake.shooter = spy(outtake.shooter);
        double[] rpmError = {50};
        doAnswer(call -> rpmError[0] <= call.<Double>getArgument(0)).when(outtake.shooter).isAtRPM(anyDouble());
        Shooter.shotSettleTimeMs = 150;
        double previousReadyDelay = Shooter.preloadReadyDelayMs;
        Shooter.preloadReadyDelayMs = 200;
        try {
            outtake.requestFireAtSettledSpeed();
            outtake.updateShooting(2);
            assertTrue(outtake.isReadyToFire());
            assertFalse(outtake.isAutomaticFiring());

            rpmError[0] = 51;
            outtake.updateShooting(2);
            Thread.sleep(170);
            rpmError[0] = 50;
            outtake.updateShooting(2);
            assertFalse(outtake.isAutomaticFiring());

            // Settled after 150 ms, then the preload's extra 200 ms before it feeds
            Thread.sleep(170);
            outtake.updateShooting(2);
            assertFalse(outtake.isAutomaticFiring());

            Thread.sleep(200);
            outtake.updateShooting(2);
            assertTrue(outtake.isAutomaticFiring());

            rpmError[0] = 51;
            outtake.updateShooting(1);
            assertTrue(outtake.isAutomaticFiring());
        } finally {
            Shooter.preloadReadyDelayMs = previousReadyDelay;
        }
    }

    @Test public void preloadTimeoutAllowsFeedingAtUnsettledSpeedForABoundedTime() throws InterruptedException {
        Intake intake = new Intake(map);
        intake.init();
        intake.spinner.setBallCount(2);
        Outtake outtake = preparedOuttake();
        outtake.setZoneRequired(false);
        double previousDelay = ShootAction.postPathDelaySeconds;
        try {
            ShootAction.postPathDelaySeconds = 0;
            ShootAction shot = ShootAction.preload(outtake, intake, () -> true, 0.2);
            shot.start();
            shot.update();
            outtake.updateShooting(2);
            assertFalse(outtake.isAutomaticFiring());

            Thread.sleep(220);
            shot.update();
            outtake.setTargetCell(TurretAim.Cell.FAR);
            outtake.updateShooting(2);
            assertFalse(outtake.isAutomaticFiring());

            outtake.setTargetCell(TurretAim.Cell.CLOSE);
            outtake.updateShooting(2);
            assertEquals(Action.Result.RUNNING, shot.result());
            assertFalse(outtake.isAtShotSpeed());
            assertTrue(outtake.isAutomaticFiring());

            Thread.sleep(1000);
            shot.update();
            assertEquals(Action.Result.TIMED_OUT, shot.result());
            assertFalse(outtake.isAutomaticFiring());
            assertIntakeStopped();
        } finally {
            ShootAction.postPathDelaySeconds = previousDelay;
        }
    }

    @Test public void shootingFeedsThroughBlindSlotThenFinishesAfterConfirmedEmpty() throws InterruptedException {
        Intake intake = new Intake(map);
        intake.init();
        Outtake outtake = preparedOuttake();
        outtake.setZoneRequired(false);
        outtake.shooter = spy(outtake.shooter);
        doReturn(true).when(outtake.shooter).isAtRPM(anyDouble());
        ShootAction shot = new ShootAction(outtake, intake, () -> true, 5);
        shot.start();
        shot.update();
        assertFalse(shot.isFinished()); // Empty before feeding is not a completed shot.
        intake.spinner.setBallCount(1);
        outtake.updateShooting(1);
        shot.update();
        assertTrue(outtake.isFiring());

        intake.spinner.setBallCount(0);
        shot.update();
        outtake.updateShooting(intake.spinner.getBallCount());
        intake.updateCommands(outtake.isFiring());
        intake.update();
        assertEquals(Intake.Mode.FIRING, intake.getMode());
        assertTrue(powers.get("spinner") > 0);
        assertFalse(shot.isFinished());

        // The ball reaches the next beam before empty confirmation finishes.
        intake.spinner.setBallCount(1);
        shot.update();
        outtake.updateShooting(intake.spinner.getBallCount());
        assertTrue(outtake.isAutomaticFiring());

        intake.spinner.setBallCount(0);
        shot.update();
        Thread.sleep(225);
        shot.update();

        assertEquals(Action.Result.SUCCEEDED, shot.result());
        assertFalse(outtake.isFiring());
        assertIntakeStopped();
        assertTrue(outtake.isFlywheelEnabled());
    }

    @Test public void collectionKeepsRunningIfTheBallCountDropsDuringConfirmation() throws InterruptedException {
        Intake intake = new Intake(map);
        intake.init();
        CollectAction collect = new CollectAction(intake, Spinner.MAX_BALLS, 5, 0.15);
        collect.start();

        intake.spinner.setBallCount(Spinner.MAX_BALLS);
        collect.update();
        intake.spinner.setBallCount(Spinner.MAX_BALLS - 1);
        Thread.sleep(175);
        collect.update();
        intake.updateCommands(false);
        assertEquals(Action.Result.RUNNING, collect.result());
        assertEquals(Intake.Mode.INTAKING, intake.getMode());

        intake.spinner.setBallCount(Spinner.MAX_BALLS);
        collect.update();
        assertEquals(Action.Result.RUNNING, collect.result());
        Thread.sleep(175);
        collect.update();
        assertEquals(Action.Result.SUCCEEDED, collect.result());
    }

    @Test public void collectionUsesTheSharedIntakeAndStopsAtItsRequestedCount() {
        Intake intake = new Intake(map);
        intake.init();
        CollectAction collect = new CollectAction(intake, 2, 5);
        collect.start();
        intake.updateCommands(false);
        intake.update();
        assertTrue(powers.get("spinner") > 0);
        intake.spinner.setBallCount(2);
        collect.update();
        intake.updateCommands(false);
        intake.update();
        assertEquals(Action.Result.SUCCEEDED, collect.result());
        assertIntakeStopped();
    }

    @Test public void gardenCollectionFinishesAsSoonAsFull() {
        Intake intake = new Intake(map);
        intake.init();
        CollectAction collect = CollectAction.forGarden(intake, 5, 0.0);
        collect.start();
        intake.spinner.setBallCount(2);
        collect.update();
        intake.updateCommands(false);
        assertEquals(Action.Result.RUNNING, collect.result());

        intake.spinner.setBallCount(3);
        collect.update();
        intake.updateCommands(false);
        intake.update();
        assertEquals(Action.Result.SUCCEEDED, collect.result());
        assertIntakeStopped();
    }

    @Test public void flowerCollectionPausesForAFullLoadAndResumesIfABeamClears() throws InterruptedException {
        Intake intake = new Intake(map);
        intake.init();
        CollectAction collect = CollectAction.forFlower(intake, 5, 0.15);
        collect.start();
        intake.updateCommands(false);
        blockedBeams.add("distance_1");
        blockedBeams.add("distance_3");
        blockedBeams.add("distance_4");
        // A ball just reaching beam 1 doesn't count yet (Spinner.beam1HoldSeconds): it may be rolling past
        for (int sample = 0; sample < 7; sample++) intake.update();
        assertEquals(2, intake.spinner.getBallCount());
        collect.update();
        intake.updateCommands(false);
        assertEquals(Intake.Mode.INTAKING, intake.getMode());

        Thread.sleep(275);
        for (int sample = 0; sample < 7; sample++) intake.update();
        // One ball per blocked beam, even with the spinner running (it read 2 before the 2026-12-09 fix)
        assertEquals(3, intake.spinner.getBallCount());

        collect.update();
        intake.updateCommands(false);
        intake.update();
        assertIntakeStopped();
        assertEquals(Action.Result.RUNNING, collect.result());

        blockedBeams.remove("distance_1");
        intake.update();
        collect.update();
        intake.updateCommands(false);
        intake.update();
        assertEquals(Intake.Mode.INTAKING, intake.getMode());
        assertTrue(powers.get("spinner") > 0);

        blockedBeams.add("distance_1");
        Thread.sleep(275);
        intake.update();
        collect.update();
        intake.updateCommands(false);
        for (int sample = 0; sample < 7; sample++) intake.update();
        assertEquals(3, intake.spinner.getBallCount());
        Thread.sleep(175);
        collect.update();
        assertEquals(Action.Result.SUCCEEDED, collect.result());
        assertIntakeStopped();
    }

    @Test public void teleopManualShotFeedsOnlyWhileHeldAndEjectTakesPriority() {
        Intake intake = new Intake(map);
        intake.init();
        Outtake outtake = preparedOuttake();
        outtake.setFlywheelEnabled(false);
        Gamepad driver = new Gamepad();
        OuttakeControl control = new OuttakeControl(outtake, intake.spinner, driver, new Gamepad());

        driver.y = true;
        control.update();
        outtake.updateShooting(0);
        assertTrue(outtake.isFlywheelEnabled());
        assertFalse(outtake.isFiring());

        flywheelVelocity = outtake.shooter.RPMToVel(outtake.shooter.getTargetRPM());
        outtake.shooter.update();
        outtake.updateShooting(0);
        assertTrue(outtake.isManualFiring()); // Manual feed ignores the ball-count gate.
        intake.eject();
        intake.updateCommands(outtake.isFiring());
        intake.update();
        assertTrue(powers.get("spinner") < 0);
        assertFalse(intake.transfer.isBlockerOpen());

        driver.y = false;
        control.update();
        outtake.updateShooting(0);
        assertFalse(outtake.isFiring());
        assertTrue(outtake.isFlywheelEnabled());
    }

    private Outtake preparedOuttake() {
        Outtake outtake = new Outtake(map);
        outtake.init();
        Pose corner = FieldPoses.AUDIENCE_LEFT_CORNER_START;
        double angleToCell = Math.atan2(TurretAim.redCloseCellY - corner.y(),
                TurretAim.redCloseCellX - corner.x());
        // The turret starts pointed backward. Give the simulated robot a heading already aligned.
        Pose aligned = new Pose(corner.x(), corner.y(), angleToCell + Math.PI);
        outtake.setMotionSource(() -> aligned, Velocity::zero);
        outtake.enableShooting(Alliance.RED, TurretAim.Cell.CLOSE);
        outtake.updateShooting(1);
        assertTrue(outtake.turret.isTurretNearTarget(Outtake.turretToleranceDeg));
        return outtake;
    }

    private void assertIntakeStopped() {
        assertEquals(0, powers.get("spinner"), 0);
        assertEquals(0, powers.get("transfer"), 0);
    }

    private void assertShooterStopped(Shooter shooter) {
        assertEquals(0, powers.get("flywheel"), 0);
        assertEquals(0, shooter.getTargetRPM(), 0);
        assertFalse(shooter.isShooting());
    }
}
