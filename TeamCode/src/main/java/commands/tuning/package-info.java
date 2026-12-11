/**
 * Tuning OpModes: one small program per thing that has to be measured or checked on the real robot.
 * They all appear on the Driver Station under TeleOp, group "Tuning", numbered in the order to run them.
 *
 * <pre>
 *   Tune 01: Drive Wheel Directions          DrivetrainTunables   wheel names and directions (robot on blocks)
 *   Tune 02: Intake + Transfer Direction     IntakeTunables / TransferTunables   both motors spin the same way
 *   Tune 03: Flywheel Direction + Encoders   FlywheelTunables     MOTOR_REVERSED, MOTOR_B_REVERSED, encoder check
 *   Tune 04: Flywheel Feedforward (kS kV)    FlywheelTunables     kS, kV measured by an automatic sweep
 *   Tune 05: Flywheel PIDF                   FlywheelTunables     kP (kI, kD) live, step response, ball-feed dip
 *   Tune 06: Gate Zero + Positions           GateTunables         zero the servo, find CLOSED_DEG / OPEN_DEG
 *   Tune 07: Gate Rotation Test              GateTunables         toggle, endurance cycle, slow sweep, stall check
 *   Tune 08: Pinpoint Odometry Check         OdometryTunables     pod directions by pushing the robot by hand
 *   Tuning  (group "Pedro Pathing")          pedroPathing.Constants   the stock Pedro tuner: localization offsets,
 *                                            forward / lateral velocity, zero-power acceleration, the PIDFs, then
 *                                            the Line / Triangle / Circle tests
 *   Tune 09: Aim Assist                      ShooterTunables      AIM_KP, AIM_MIN_POWER, ... (chassis turns to the shot)
 *   Tune 10: Shot Table (distance vs rpm)    ShooterTunables      TABLE_DISTANCE_IN / TABLE_RPM, measured shots
 *   Tune 11: Physics Shot Calibration        ShooterTunables      RPM_SCALE, LATENCY_S (PHYSICS mode)
 *   Tune 12: Pose Recorder                   RouteTunables        route poses and the TeleOp fallback pose
 * </pre>
 * The numbers are the order to run them (the Pedro tuner goes between 08 and 09). Tune 10 comes late because the
 * shot-table tuner drives the robot, uses the aim assist to point it at the hive, and spins the flywheel.
 *
 * Every tuning OpMode is standalone ({@link commands.tuning.TuningOpMode}): it looks up only its own devices,
 * names any that are missing instead of crashing, and moves nothing until PLAY and a button press. None of them
 * saves anything: the screen shows "SET ..." lines to type into the Tunables file, then rebuild and redeploy.
 */
package commands.tuning;
