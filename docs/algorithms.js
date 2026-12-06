/* Tab 7: one chapter per algorithm. Current values come from DATA (the real Tunables files). */

/* ---- ports of the Java math (checked against the Java output by docs/check_guide.js) ---- */
const G = 386.0886;
// ShotSolver, HOOD_ANGLE mode, for motion straight toward (+vr) or away from (-vr) the target.
// Along that line the quartic reduces to: g/2 T^2 + tan(e) vr T + h - tan(e) d = 0
function solveShot(d, h, elevDeg, vr, allowRising) {
  const t = Math.tan(elevDeg * Math.PI / 180), disc = (t * vr) * (t * vr) - 2 * G * (h - t * d);
  if (disc < 0) return {ok: false, why: 'the angle can never reach the target height from here'};
  const T = (-t * vr + Math.sqrt(disc)) / G, uh = d / T - vr;
  if (!(T > 0) || !(uh > 0)) return {ok: false, why: 'the angle can never reach the target height from here'};
  if (!allowRising && !(0.5 * G * T * T > h)) return {ok: false, why: 'the ball would still be RISING when it arrives'};
  return {ok: true, T, v: uh / Math.cos(elevDeg * Math.PI / 180), uh, vr};
}
// Standing-still shot from (px,py) at the raised opening (tx,ty): solver plus TurretAiming's from-behind test.
function shotFrom(px, py, tx, ty, farUp, h, elevDeg, allowRising) {
  const d = Math.hypot(tx - px, ty - py), r = solveShot(d, h, elevDeg, 0, allowRising);
  if (!r.ok) return {d, ok: false, why: r.why};
  const vy = r.uh * (ty - py) / d, vz = r.v * Math.sin(elevDeg * Math.PI / 180) - G * r.T;
  const behind = (farUp ? 1 : -1) * Math.cos(Math.PI / 6) * vy + Math.sin(Math.PI / 6) * vz >= 0;
  return {d, v: r.v, ok: !behind, why: behind ? 'the ball would arrive from behind the opening' : ''};
}
// Fraction of a 1 inch grid over the field with a scoreable shot (red hive, far cell up).
function coverage(h, elevDeg, allowRising, rpmOk) {
  let n = 0, good = 0;
  for (let x = 1; x < 144; x++) for (let y = 1; y < 144; y++) {
    n++;
    const s = shotFrom(x, y, 59.25, 72 + 16.483, true, h, elevDeg, allowRising);
    if (s.ok && rpmOk(s.v)) good++;
  }
  return 100 * good / n;
}
// ProfilePlanner: list of [duration, startAccel, jerk]
function accelDistance(vp, a, j) { return 0.5 * vp * (vp * j >= a * a ? vp / a + a / j : 2 * Math.sqrt(vp / j)); }
function trapezoidPlan(D, vmax, a) {
  let vp = vmax, da = vp * vp / (2 * a);
  if (2 * da > D) { vp = Math.sqrt(a * D); da = D / 2; }
  return {vp, segs: [[vp / a, a, 0], [(D - 2 * da) / vp, 0, 0], [vp / a, -a, 0]]};
}
function sCurvePlan(D, vmax, a, j) {
  let vp = vmax;
  if (2 * accelDistance(vp, a, j) > D) {
    let lo = 0, hi = vmax;
    for (let i = 0; i < 200; i++) { const m = (lo + hi) / 2; if (2 * accelDistance(m, a, j) > D) hi = m; else lo = m; }
    vp = (lo + hi) / 2;
  }
  let tj, ta, ap;
  if (vp * j >= a * a) { tj = a / j; ta = vp / a - a / j; ap = a; } else { tj = Math.sqrt(vp / j); ta = 0; ap = tj * j; }
  const tc = Math.max(0, (D - 2 * accelDistance(vp, a, j)) / vp);
  return {vp, segs: [[tj, 0, j], [ta, ap, 0], [tj, ap, -j], [tc, 0, 0], [tj, 0, -j], [ta, -ap, 0], [tj, -ap, j]]};
}
const planTime = p => p.segs.reduce((s, x) => s + Math.max(0, x[0]), 0);
function planVelocity(p, t) {
  let v = 0, left = t;
  for (const [dur, a0, j] of p.segs) {
    if (dur <= 0) continue;
    const u = Math.min(left, dur);
    v += a0 * u + 0.5 * j * u * u;
    left -= u;
    if (left <= 0) return v;
  }
  return 0;
}
// fit used by the flywheel calculator: V = kS + kV * speed through two measured points
function fitFeedforward(kS, kV, r1, m1, r2, m2) {
  const nkV = ((kS + kV * r1) - (kS + kV * r2)) / (m1 - m2);
  return {kV: nkV, kS: kS + kV * r1 - nkV * m1};
}

function renderAlgo() {
  const S = (n) => num('ShooterTunables', n), F = (n) => num('FlywheelTunables', n), T = (n) => num('TurretTunables', n);
  const v = (cls, n) => `<code>${n} = ${esc(tun(cls, n).value)}</code>`;
  const rpmOf = speed => S('RPM_SCALE') * 60 * speed / (2 * Math.PI * S('WHEEL_RADIUS_IN') * S('TRANSFER_EFFICIENCY'));
  const aimZ = 58.313, h = aimZ - S('EXIT_HEIGHT_IN');
  const minDist = e => 2 * h / Math.tan(e * Math.PI / 180);
  const steps = list => `<ol>${list.map(x => `<li>${x}</li>`).join('')}</ol>`;
  const tune = (title, rows) => `<h3>${title}</h3><table><tr><th>If you see</th><th>Change</th></tr>${rows.map(r => `<tr><td>${r[0]}</td><td>${r[1]}</td></tr>`).join('')}</table>`;
  const states = list => `<div class="layer" style="justify-content:flex-start;align-items:center">${list.map(s => `<div class="node" style="cursor:default">${s[0]}<small>${s[1]}</small></div>`).join('<span class="dim">▶</span>')}</div>`;

  const rising = tun('ShooterTunables', 'ALLOW_RISING_ARRIVAL').value === 'true';
  const rpmOk = speed => rpmOf(speed) <= S('MAX_RPM') && rpmOf(speed) >= F('MIN_RPM');
  const nowElev = S('FIXED_LAUNCH_ELEVATION_DEG');
  const covRows = [...new Set([nowElev, 45, 50, 55, 60, 65])].sort((p, q) => p - q).map(e => [e, coverage(h, e, rising, rpmOk)]);
  const covNow = covRows.find(r => r[0] === nowElev)[1];
  const covTable = `<table style="max-width:420px"><tr><th>Launch angle</th><th>Field positions that can score</th></tr>${covRows.map(r => `<tr><td>${r[0]}°${r[0] === nowElev ? ' (current setting)' : ''}</td><td>${r[1].toFixed(1)}%</td></tr>`).join('')}</table>
    <p class="dim">Standing still, current exit height and RPM limits, red hive with the far cell up; turret limits and places the robot cannot stand are ignored.</p>`;
  const src = (cls, name) => {
    const f = DATA.files.find(x => x.path.endsWith('/' + cls + '.java'));
    const m = f && f.src.match(new RegExp('static[^;=]*\\b' + name + '\\s*=\\s*([0-9.]+)'));
    return m ? +m[1] : NaN;
  };
  const CH = [];
  const add = (id, title, html) => CH.push([id, title, html]);

  add('order', 'Start here: tuning order and warnings', `
    <p class="warn"><b>Check this first.</b> With the current values (${v('ShooterTunables','FIXED_LAUNCH_ELEVATION_DEG')}, ${v('ShooterTunables','EXIT_HEIGHT_IN')}, ${v('ShooterTunables','ALLOW_RISING_ARRIVAL')}), PHYSICS mode has <b>no shot closer than about ${minDist(S('FIXED_LAUNCH_ELEVATION_DEG')).toFixed(0)} in</b> from the aim point (robot standing still), and the opening only accepts balls from its own side. Together, only <b>${covNow.toFixed(1)}%</b> of field positions can score. Elsewhere telemetry shows NO SOLUTION or from-behind and nothing feeds. Measure the real launch angle and exit height before anything else on the shooter.</p>
    ${covTable}
    <p>The gate is automatic: it opens only while feeding, which needs the flywheel up to speed, the shot aimed and the robot steady.</p>
    <p>Tune in this order, because each step depends on the ones above it. Turn on one subsystem at a time.</p>
    ${steps(['Drive motor names and directions (Drivetrain Test).','Odometry directions and pod offsets (Pinpoint Dashboard, then Pedro Offsets Tuner).','Pedro velocities, braking and PIDFs (Tuning OpMode).','Intake and transfer direction and power.','Gate and flower angles.','Flywheel feedforward and kP (Demo: Flywheel Spin).','Turret directions, centre, limits and speed (Demo: Turret Sweep).','Shot geometry, then RPM_SCALE or the shot table.','Latency, shoot on the move, camera trim.','autoAim timeouts and motion profile.'])}
    <p class="dim">Every change needs a rebuild and redeploy. Change one value at a time and write down what it was.</p>`);

  add('drive', 'Mecanum mixing and stick curve', `
    <p><code>FL = f + s + t</code>, <code>FR = f - s - t</code>, <code>BL = f - s + t</code>, <code>BR = f + s - t</code>, then all divided by the largest if above 1.</p>
    <p>Stick curve: <code>sign(x) · ln(1 + k|x|) / ln(1 + k)</code>. The dashed line is a straight stick.</p>
    ${slider('al_k','LOG_STRENGTH',0.1,30,0.1,num('DrivetrainTunables','LOG_STRENGTH'))}<div id="al_curve"></div>
    <p><b>First:</b> run <b>Drivetrain Test</b>. Hold gamepad1 A, B, X, Y to spin only front-left, front-right, back-left, back-right. Each must be the wheel named, turning forward.</p>
    ${tune('Tuning', [['Robot is twitchy at small stick movements','LOWER LOG_STRENGTH. A bigger value makes small movements stronger.'],['Robot feels sluggish near centre','Raise LOG_STRENGTH.'],['One wheel turns the wrong way','Flip that wheel\'s DIRECTION in DrivetrainTunables.'],['Strafing makes it rotate','Check each wheel in Drivetrain Test; also mechanical (rollers, weight).']])}`);

  add('odo', 'Odometry (Pinpoint)', `
    <p>Two unpowered wheels (pods) plus the Pinpoint's IMU give x, y and heading. Pedro reads it every loop; aiming uses that pose.</p>
    <svg width="330" height="190"><rect x="90" y="40" width="110" height="110" fill="none" stroke="var(--line)" stroke-width="2"/><line x1="145" y1="95" x2="145" y2="10" stroke="var(--on)" stroke-width="3"/><text x="152" y="18">+x forward</text><line x1="145" y1="95" x2="30" y2="95" stroke="var(--acc)" stroke-width="3"/><text x="5" y="86">+y left</text><path d="M 185 95 A 40 40 0 0 0 145 55" fill="none" stroke="var(--warn)" stroke-width="3"/><text x="190" y="62">+heading (CCW)</text></svg>
    <h3>Tuning</h3>${steps(['Run <b>Demo: Pinpoint Dashboard</b>. STATUS must read READY. (gamepad1: A zeroes the position, Y recalibrates the IMU while still, B zeroes the distance counter.)','Push 24 in forward: x ≈ +24, y ≈ 0. If x goes negative, flip PARALLEL_POD_DIRECTION.','Push left: y goes positive. Otherwise flip PERPENDICULAR_POD_DIRECTION.','Turn 90° counter-clockwise by hand: heading ≈ +90.','Pod offsets: set both to 0, run <b>Tuning ▸ Localization ▸ Offsets Tuner</b>, turn 180°. Put the printed forwardY into PARALLEL_POD_OFFSET_IN and strafeX into PERPENDICULAR_POD_OFFSET_IN.','Check: spin in place several times; x and y should stay near where they started.','Distance off by a steady percentage: check POD_TYPE matches your pods. The Forward/Lateral/Turn tuners print multipliers; this project has no tunable wired for them, so they would need adding to localizerConstants.'])}`);

  add('pedro', 'Pedro path following', `
    <p>Pedro adds several corrections: <b>drive</b> (along the path), <b>translational</b> (sideways off the path), <b>heading</b> and <b>centripetal</b> (cornering). Right now they are all library defaults.</p>
    <p>Menu: the <b>Tuning</b> OpMode (group Pedro Pathing). Printed values are only temporary until you type them into <code>pedroPathing/Constants.java</code>.</p>
    <table><tr><th>Run, in this order</th><th>Put the result here (method on the builder)</th></tr>
    <tr><td>Weigh the robot (kg)</td><td><code>followerConstants</code> → <code>.mass(…)</code></td></tr>
    <tr><td>Forward / Lateral Velocity Tuner</td><td><code>driveConstants</code> → <code>.xVelocity(…)</code> / <code>.yVelocity(…)</code></td></tr>
    <tr><td>Forward / Lateral Zero Power Acceleration</td><td><code>followerConstants</code> → <code>.forwardZeroPowerAcceleration(…)</code> / <code>.lateralZeroPowerAcceleration(…)</code></td></tr>
    <tr><td>Translational Tuner (push it sideways)</td><td><code>.translationalPIDFCoefficients(…)</code></td></tr>
    <tr><td>Heading Tuner (twist it)</td><td><code>.headingPIDFCoefficients(…)</code></td></tr>
    <tr><td>Drive Tuner (line back and forth)</td><td><code>.drivePIDFCoefficients(…)</code></td></tr>
    <tr><td>Centripetal Tuner (curve)</td><td><code>.centripetalScaling(…)</code></td></tr>
    <tr><td>Predictive Braking Tuner (optional alternative)</td><td><code>.predictiveBrakingCoefficients(…)</code></td></tr>
    <tr><td>Line, Triangle, Circle</td><td>Verification only</td></tr></table>
    ${tune('PIDF symptoms', [['Slow to return, stops short','Raise P.'],['Wobbles around the target','Lower P, or raise D.'],['Small steady error remains','Raise F slightly (friction).'],['Overshoots the end of a path','Check zero-power acceleration; then BRAKING_STRENGTH / BRAKING_START in PathFollowingTunables.'],['Corners cut wide','Raise centripetal scaling; if it cuts inward, lower it.']])}`);

  add('fw', 'Flywheel PIDF', `
    <p><code>volts = kS + kV·target + kA·targetRate + kP·error + kI·∫error + kD·errorRate</code>, then <code>power = volts / battery</code>. Speeds are in ticks/s: <code>ticks/s = RPM × TICKS_PER_REV / 60</code>.</p>
    <p>Try it: see how much each term contributes (one instant, using your current gains).</p>
    ${slider('al_tr','target RPM',2500,5000,50,3500)} ${slider('al_me','measured RPM',0,5200,50,3000)} ${slider('al_bv','battery V',10,14,0.1,12.5)}<div id="al_terms"></div>
    <h3>Tuning</h3>${steps(['Flywheel on, run <b>Demo: Flywheel Spin</b> (gamepad1: A spin, B stop, D-pad up/down ±100 rpm, right/left ±500 rpm). Confirm both "motor A rpm" and "motor B rpm" have the same sign.','Confirm TICKS_PER_REV for your motor and gearing, or every RPM shown is wrong.','Set kP = kI = kD = 0 (feedforward only).','Spin at a low target (about 2800), wait until steady, write down "effective target" and "controller rpm".','Repeat at a high target (about 4200).','Enter all four in the calculator below. Put the new kS and kV in FlywheelTunables, redeploy, and check that measured is close to target.','Now raise kP in small steps until the speed recovers quickly after a ball, but does not oscillate.','Leave kI and kD at 0 unless a steady error remains. kA only matters while the target is changing.'])}
    <h3>Run-away guard</h3><p>If power is at least <b>${src('Flywheel','STALL_POWER')}</b> while the wheel is below <b>${Math.round(100 * src('Flywheel','STALL_SPEED_FRACTION'))}%</b> of target for <b>${src('Flywheel','STALL_CUT_S')} s</b>, power is cut (dead or reversed encoder, or a jam). Stopping the flywheel clears it. These three are fixed in Flywheel.java, not in a Tunables file.</p>
    <h3>kS / kV calculator</h3>
    <p class="dim">The code has no automatic characterisation tool; this is the same line fit done by hand. Valid only if kP, kI, kD were 0 and the motor was not at full power.</p>
    ${['al_r1:target 1 (rpm)','al_m1:measured 1 (rpm)','al_r2:target 2 (rpm)','al_m2:measured 2 (rpm)'].map(x => { const [i, l] = x.split(':'); return `<span class="ctl">${l} <input id="${i}" type="number" style="width:90px"></span>`; }).join('')}<p id="al_fit" class="dim">Fill in all four.</p>
    <p>"At target" means within ${v('FlywheelTunables','AT_TARGET_TOLERANCE')} ticks/s, which is about <b>${(F('AT_TARGET_TOLERANCE') * 60 / F('TICKS_PER_REV')).toFixed(0)} RPM</b>. Smaller = more consistent shots, longer waits.</p>
    ${tune('Symptoms', [['Settles below target','Raise kV (or redo the calculator); or raise kP.'],['Settles above target','Lower kV.'],['Speed swings up and down','Lower kP.'],['RUN-AWAY GUARD message','Encoder cable, motor direction, or a jam. Press B to clear.'],['Never says at target','Raise AT_TARGET_TOLERANCE slightly, or reduce noise (VELOCITY_FROM_BOTH).']])}`);

  add('turret', 'Turret: limits, angle choice and estimate', `
    <p>Two directions that differ by 360° are the same, so the code tries <code>phi + k·360</code> and keeps the one inside the limits closest to the current angle. Behind the robot there is a dead zone: it parks at the nearer limit and refuses to fire.</p>
    ${slider('al_phi','direction of target (deg)',-180,180,1,150)}<div id="al_tp"></div>
    <p>With no encoder, the angle shown is a guess that moves at ${v('TurretTunables','ASSUMED_SPEED_DEG_PER_S')}. If the real turret is slower or jammed, the code will not know and may fire early.</p>
    <h3>Tuning (Demo: Turret Sweep)</h3><p>gamepad1: A sweep, B hold, X centre, D-pad up/down changes the span, left/right changes the sweep speed (10 to 60 deg/s).</p>${steps(['First time, check the two servos turn the same way with them not meshed to the gear. If they fight (buzzing, heat), flip SERVO_A_REVERSED or SERVO_B_REVERSED.','X (centre): adjust CENTER_SERVO_DEG until the shooter points exactly straight ahead.','Positive angle must turn counter-clockwise seen from above. Otherwise flip TURRET_REVERSED.','Widen the span slowly with D-pad up; set MIN_ANGLE_DEG and MAX_ANGLE_DEG a few degrees inside anything it could hit or any cable limit.','Speed: the demo only sweeps slowly, so it cannot measure top speed. Film a large jump in slow motion (or use the servo datasheet) and set ASSUMED_SPEED_DEG_PER_S a bit LOWER.','AT_TARGET_TOLERANCE_DEG: tighter = more accurate, slower to fire.'])}`);

  add('servo', 'Axon servo feedback and stall detection', `
    <p>Each Axon has an analog wire reporting its angle. <code>degrees = (volts − FEEDBACK_V_MIN) / (FEEDBACK_V_MAX − FEEDBACK_V_MIN) × full-scale degrees</code>. Until ${v('AxonServoTunables','FEEDBACK_CALIBRATED')} is true, the code trusts only what it commanded and stall detection is off.</p>
    <h3>Tuning</h3>${steps(['Plug in the feedback wire and name it as in TurretTunables.','In Demo: Turret Sweep, watch "raw analog feedback (deg)" at several commanded angles.','It should change one degree per commanded degree. Wrong slope: fix FEEDBACK_V_MIN / V_MAX. With default 0 to 3.3 V, volts = raw ÷ 360 × 3.3.','It must increase when the command increases (the code marks this assumption UNVERIFIED).','FEEDBACK_CALIBRATE = true records an offset once, after command and reading hold still for CALIBRATE_SETTLE_MS. It is kept only until the OpMode ends, and any real position error at that moment becomes part of the offset.','Only then set FEEDBACK_CALIBRATED = true. Check "source" reads calibrated and the error is small.','Stall: STALL_TOLERANCE_DEG above normal error, STALL_TIMEOUT_MS long enough not to trip during normal moves.'])}
    <p class="warn">These settings are shared by turret, flower and gate. Different mechanisms may need different values; the code has only one set.</p>`);

  add('shot', 'Ballistic solver (PHYSICS mode)', `
    <p>No hood, so the launch angle is fixed and only speed changes. The ball follows a parabola and must pass through the centre of the raised opening: <code>(h + g·T²/2)² = tan²(e)·|D − v·T|²</code>, a quartic in the flight time T. Only shots that are <b>falling</b> on arrival are kept (<code>g·T²/2 &gt; h</code>), which standing still means <code>distance &gt; 2h / tan(e)</code>.</p>
    ${slider('al_d','distance (in)',20,200,1,120)} ${slider('al_e','launch angle (deg)',30,75,1,S('FIXED_LAUNCH_ELEVATION_DEG'))} ${slider('al_vr','driving toward target (in/s)',-40,40,1,0)}
    <div id="al_traj"></div>
    <p>Speed to RPM: <code>RPM = RPM_SCALE × 60 × speed / (2π × WHEEL_RADIUS_IN × TRANSFER_EFFICIENCY)</code>. Air drag is ignored. This side view does not test which side of the opening you are on; the field map below does.</p>
    <h3>How much of the field works</h3>${covTable}
    <h3>Tuning</h3>${steps(['Measure FIXED_LAUNCH_ELEVATION_DEG with a phone inclinometer, EXIT_HEIGHT_IN, WHEEL_RADIUS_IN, PIVOT_OFFSET_X_IN, PIVOT_OFFSET_Y_IN.','Stand still at a mid distance that has a solution. Shoot several balls.','All short: raise RPM_SCALE a few percent (or lower TRANSFER_EFFICIENCY). All long: the reverse.','Check a near and a far distance. If one RPM_SCALE cannot fit all distances (drag, slip), switch SHOT_SOURCE to TABLE.','The shot log (FIRST/shotlog CSV) records distance, target RPM and measured RPM for each feed.'])}`);

  add('table', 'Shot table (TABLE mode)', `
    <p>Straight lines between measured (distance, RPM) rows; flat beyond the ends. TABLE mode measures distance from the robot centre, ignores the pivot offset and does not compensate for driving (latency prediction still applies).</p>
    <h3>Tuning</h3>${steps(['Set SHOT_SOURCE = ShotSource.TABLE.','At 4 to 6 distances, find the RPM that scores 10 of 10 (read distance from the shot log or tape).','Type them into TABLE_DISTANCE_IN (nearest first) and TABLE_RPM, same length.','Test a distance in between.'])}<p class="dim">The slider demo is in tab 4 ▸ Shot aiming.</p>`);

  add('field', 'Field map: where can it shoot from?', `
    <p>Click anywhere on the field. Uses the standing-still physics and the current settings, turret pivot at the robot centre.</p>
    <p><select id="al_al"><option>RED</option><option>BLUE</option></select> <select id="al_cell"><option value="far">far cell up</option><option value="aud">audience cell up</option></select> ${slider('al_hd','robot heading (deg, 90 = toward far wall)',-180,180,5,90)}</p>
    <div class="row"><div><svg id="al_map" width="432" height="432" style="border:2px solid var(--line);cursor:crosshair"></svg></div><div class="grow" id="al_mapinfo"></div></div>
    <p class="dim">Green dots have a valid shot (ignoring turret limits); grey do not.</p>`);

  add('move', 'Latency compensation, shooting on the move, camera trim', `
    <p><b>Latency:</b> the pose is advanced by <code>velocity × LATENCY_S</code> (heading too). <b>Moving:</b> the ball inherits the robot's velocity, so the solver aims for <code>D/T − robot velocity</code>. Below MIN_MOVE_SPEED_IN_S it is treated as still. <b>Camera:</b> <code>trim = SIGN × KP × tx</code>, limited to ±MAX_VISION_TRIM_DEG.</p>
    <h3>Tuning (only after standing shots are accurate)</h3>
    <table><tr><th>Test</th><th>Result</th><th>Change</th></tr>
    <tr><td>Drive sideways past the target while feeding</td><td>Misses trail behind your direction of travel</td><td>Raise LATENCY_S in steps of 0.01</td></tr>
    <tr><td>Same</td><td>Misses lead ahead</td><td>Lower LATENCY_S</td></tr>
    <tr><td>Still, target visible</td><td>Turret moves AWAY from the target</td><td>Flip VISION_TX_SIGN</td></tr>
    <tr><td>Same</td><td>Turret jitters or hunts</td><td>Lower VISION_KP</td></tr>
    <tr><td>Same</td><td>Camera pulls to a wrong spot</td><td>USE_VISION_TRIM = false until the camera is aligned with the shooter</td></tr></table>
    <p class="dim">The trim assumes the camera is mounted on the turret and aligned with the barrel. Latency compensation and camera trim apply in both PHYSICS and TABLE mode; compensation for the robot's own motion applies only in PHYSICS mode.</p>`);

  add('gate', 'Fire permission and acceleration filter', `
    ${states([['spinning','operator pressed A'],['reachable','solver found a shot'],['flywheel at target','within tolerance'],['aim at target','turret or heading'],['steady','filtered accel low'],['FEED','intake + transfer']])}
    <p><code>filtered = filtered + alpha × (new − filtered)</code>. Try it: the robot jolts, then settles.</p>
    ${slider('al_al2','ACCEL_FILTER_ALPHA',0.02,1,0.02,num('RobotTunables','ACCEL_FILTER_ALPHA'))} ${slider('al_lim','FIRE_MAX_ACCEL_IN_S2',5,100,1,num('RobotTunables','FIRE_MAX_ACCEL_IN_S2'))}<div id="al_acc"></div>
    ${tune('Tuning', [['Will not feed although aimed','Read "reachable / ready / fire-ok". If only fire-ok is false, raise FIRE_MAX_ACCEL_IN_S2.'],['Misses right after braking or turning','Lower the limit.'],['Fire permission flickers','Lower ACCEL_FILTER_ALPHA (smoother, slower).']])}`);

  add('flower', 'Flower arm and autoAim state machines', `
    <h3>Flower arm</h3>${states([['STOWED','X'],['DEPLOYING','slew'],['DWELL','wait DWELL_MS'],['STOWING','slew'],['STOWED','done']])}<p>Stall or two-servo disagreement while moving (trusted feedback only) → FAULTED; X clears it.</p>
    ${tune('Tuning', [['Arm does not reach far enough','A_DEPLOY_DEG, a few degrees at a time.'],['Leaves before the flower empties','Raise DWELL_MS.'],['Slams','Lower SLEW_DEG_PER_S.'],['False faults','Raise SYNC_TOL_DEG / SYNC_FAULT_MS, or the Axon stall values.']])}
    <h3>autoAim (autonomous only)</h3>${states([['aligning','spin + aim'],['aimed or timed out','TIMEOUT_S'],['shooting','up to SHOOT_AFTER_MAX_S'],['done','intake stopped']])}
    ${tune('Tuning', [['Times out before ready','Raise TIMEOUT_S, or fix why it is not ready.'],['Not all preloads leave','Raise SHOOT_AFTER_MAX_S.'],['Balls feed too early','Keep TRANSFER_ON_START = false.']])}
    <p class="dim">The project has no @Autonomous OpMode yet, so nothing runs autoAim today.</p>`);

  add('profile', 'Motion profiles (optional, currently off)', `
    <p>A profile only ever LOWERS Pedro's forward power. Choose one on the "CHOOSE THE PROFILE" line in AutoDrivebase. Their settings are static fields in each profile class.</p>
    ${slider('al_L','move length (in)',4,100,1,48)} ${slider('al_V','V_MAX_IN_S',20,80,1,60)} ${slider('al_A','A_MAX_IN_S2',30,200,5,90)} ${slider('al_J','J_MAX_IN_S3',200,3000,50,900)}<div id="al_prof"></div>
    <table><tr><th>Profile</th><th>Idea</th><th>Tune</th></tr>
    <tr><td>NoProfile</td><td>Stock Pedro</td><td>Baseline. Tune Pedro with this one.</td></tr>
    <tr><td>PowerRamp</td><td>cap = START_POWER + RAMP_PER_S × time</td><td>Wheels slip at launch: lower both.</td></tr>
    <tr><td>SlewLimit</td><td>Power rises at most RISE_PER_S</td><td>Jerky: lower RISE_PER_S.</td></tr>
    <tr><td>Trapezoid</td><td>Planned speed curve + feedforward</td><td>1) V_MAX_IN_S ≈ 0.8 × top speed, A_MAX_IN_S2 below wheel slip. 2) K_V so actual speed matches "profile ref" speed. 3) K_A for the start. 4) K_P for position lag. K_S = power to just move.</td></tr>
    <tr><td>S-curve</td><td>Trapezoid with limited jerk</td><td>Same, then lower J_MAX_IN_S3 for smoothness.</td></tr></table>
    <h3>Trapezoid / S-curve gains (static fields in PlannedProfile)</h3><table><tr><th>Gain</th><th>Now</th><th>What it does</th></tr>
    <tr><td>FREE_SPEED_IN_S</td><td>${src('PlannedProfile','FREE_SPEED_IN_S')}</td><td>Top speed used when K_V is 0. At 0, Pedro's xVelocity is used.</td></tr>
    <tr><td>K_S</td><td>${src('PlannedProfile','K_S')}</td><td>Power just to overcome friction.</td></tr>
    <tr><td>K_V</td><td>${src('PlannedProfile','K_V')}</td><td>Power per in/s of planned speed. 0 = worked out from the free speed.</td></tr>
    <tr><td>K_A</td><td>${src('PlannedProfile','K_A')}</td><td>Extra power per in/s² of planned acceleration.</td></tr>
    <tr><td>K_P</td><td>${src('PlannedProfile','K_P')}</td><td>Power per inch behind the plan.</td></tr></table>
    <p>PowerRamp now: START_POWER ${src('PowerRampProfile','START_POWER')}, RAMP_PER_S ${src('PowerRampProfile','RAMP_PER_S')}. SlewLimit now: START_POWER ${src('SlewLimitProfile','START_POWER')}, RISE_PER_S ${src('SlewLimitProfile','RISE_PER_S')}.</p>
    <p class="dim">Telemetry "profile ref pos / vel / acc" shows the plan; compare with "speed (in/s)".</p>`);

  $('#s-algo').innerHTML = `<div class="card"><b>Chapters:</b> ${CH.map(c => `<button data-c="${c[0]}">${c[1]}</button> `).join('')}</div>` +
    CH.map(c => `<div class="card" id="ch-${c[0]}" style="scroll-margin-top:130px"><h2>${c[1]}</h2>${c[2]}</div>`).join('');
  $('#s-algo').querySelectorAll('[data-c]').forEach(b => b.onclick = () => $('#ch-' + b.dataset.c).scrollIntoView());

  const poly = (pts, color, w = 2.5, dash = '') => `<polyline points="${pts.map(p => p.join(',')).join(' ')}" fill="none" stroke="${color}" stroke-width="${w}" stroke-dasharray="${dash}"/>`;

  bind(['al_k'], x => {
    const k = x.al_k, f = u => Math.log(1 + k * u) / Math.log(1 + k), X = u => 30 + u * 240, Y = u => 210 - u * 190;
    const pts = []; for (let u = 0; u <= 1.001; u += 0.02) pts.push([X(u), Y(f(u))]);
    $('#al_curve').innerHTML = `<svg width="300" height="240">${poly([[X(0), Y(0)], [X(1), Y(1)]], 'var(--off)', 1, '4 4')}${poly(pts, 'var(--acc)')}<text x="120" y="232">stick</text><text x="2" y="14">power</text></svg><p>Stick 0.10 gives <b>${f(0.1).toFixed(2)}</b> power; stick 0.50 gives <b>${f(0.5).toFixed(2)}</b>.</p>`;
  });

  bind(['al_tr', 'al_me', 'al_bv'], x => {
    const tpr = F('TICKS_PER_REV'), r = x.al_tr * tpr / 60, e = r - x.al_me * tpr / 60;
    const terms = [['kS', F('kS')], ['kV × target', F('kV') * r], ['kP × error', F('kP') * e]];
    const volts = terms.reduce((s, t) => s + t[1], 0), power = clamp(volts / x.al_bv, -1, 1);
    $('#al_terms').innerHTML = `<table style="max-width:520px">${terms.map(t => `<tr><td>${t[0]}</td><td>${t[1].toFixed(2)} V</td><td><div style="height:10px;width:${Math.min(200, Math.abs(t[1]) * 14)}px;background:${t[1] >= 0 ? 'var(--on)' : 'var(--warn)'}"></div></td></tr>`).join('')}</table><p>Total ${volts.toFixed(2)} V ÷ ${x.al_bv} V = power <b>${power.toFixed(2)}</b></p>`;
  });

  ['al_r1', 'al_m1', 'al_r2', 'al_m2'].forEach(i => $('#' + i).oninput = () => {
    const [r1, m1, r2, m2] = ['al_r1', 'al_m1', 'al_r2', 'al_m2'].map(j => +$('#' + j).value * F('TICKS_PER_REV') / 60);
    if (!(r1 > 0 && m1 > 0 && r2 > 0 && m2 > 0)) return;
    const fit = fitFeedforward(F('kS'), F('kV'), r1, m1, r2, m2);
    $('#al_fit').innerHTML = Number.isFinite(fit.kV) && fit.kV > 0 && fit.kS >= 0
      ? `New values: <b>kS = ${fit.kS.toFixed(3)}</b>, <b>kV = ${fit.kV.toFixed(5)}</b>`
      : 'These readings do not make sense (check they are two clearly different speeds, with kP = 0).';
  });

  bind(['al_phi'], x => {
    const lo = T('MIN_ANGLE_DEG'), hi = T('MAX_ANGLE_DEG');
    let best = null; for (let k = -2; k <= 2; k++) { const c = x.al_phi + 360 * k; if (c >= lo && c <= hi && (best === null || Math.abs(c) < Math.abs(best))) best = c; }
    const short = (a, b) => { let d = (a - b) % 360; if (d > 180) d -= 360; if (d <= -180) d += 360; return Math.abs(d); };
    const ok = best !== null; if (!ok) best = short(x.al_phi, lo) < short(x.al_phi, hi) ? lo : hi;
    const pt = (d, r) => [110 - r * Math.sin(d * Math.PI / 180), 110 - r * Math.cos(d * Math.PI / 180)];
    const arc = []; for (let a = lo; a <= hi; a += 5) arc.push(pt(a, 90));
    $('#al_tp').innerHTML = `<svg width="220" height="215">${poly(arc, 'var(--on)', 6)}<text x="92" y="12">front</text>${poly([[110, 110], pt(x.al_phi, 80)], 'var(--warn)', 2, '5 4')}${poly([[110, 110], pt(best, 80)], 'var(--acc)', 5)}</svg><p>${ok ? 'Reachable: turret goes to' : 'DEAD ZONE: parks at'} <b>${best}°</b></p>`;
  });

  bind(['al_d', 'al_e', 'al_vr'], x => {
    const r = solveShot(x.al_d, h, x.al_e, x.al_vr, tun('ShooterTunables', 'ALLOW_RISING_ARRIVAL').value === 'true');
    const X = d => 20 + d * 2.7, Y = z => 250 - z * 2.4;
    let path = '', info = `<p class="warn"><b>NO SHOT:</b> ${r.why}. At ${x.al_e}° the closest standing shot is about ${minDist(x.al_e).toFixed(0)} in.</p>`;
    if (r.ok) {
      const pts = []; const vz = r.v * Math.sin(x.al_e * Math.PI / 180), vg = r.uh + r.vr;
      for (let i = 0; i <= 40; i++) { const t = r.T * i / 40; pts.push([X(vg * t), Y(S('EXIT_HEIGHT_IN') + vz * t - 0.5 * G * t * t)]); }
      path = poly(pts, 'var(--acc)');
      const rpm = rpmOf(r.v), bad = rpm > S('MAX_RPM') ? ' above MAX_RPM: will not fire' : rpm < F('MIN_RPM') ? ' below MIN_RPM: will not fire' : '';
      info = `<p>Launch speed <b>${r.v.toFixed(0)} in/s</b>, flight ${r.T.toFixed(2)} s, flywheel <b>${rpm.toFixed(0)} RPM</b><span class="warn">${bad}</span></p>`;
    }
    $('#al_traj').innerHTML = `<svg width="590" height="265" style="max-width:100%">${poly([[X(0), Y(0)], [X(205), Y(0)]], 'var(--line)', 2)}<rect x="${X(x.al_d) - 4}" y="${Y(65.6)}" width="8" height="${Y(53.5) - Y(65.6)}" fill="var(--on)"/><text x="${X(x.al_d) - 24}" y="${Y(65.6) - 6}">opening</text><circle cx="${X(0)}" cy="${Y(S('EXIT_HEIGHT_IN'))}" r="5" fill="var(--warn)"/>${path}<text x="20" y="263">robot</text></svg>${info}`;
  });

  /* field map */
  let bot = [72, 24];
  const drawMap = () => {
    const red = $('#al_al').value === 'RED', far = $('#al_cell').value === 'far', heading = +$('#al_hd').value;
    $('#al_hdv').textContent = heading;
    const tx = 72 + (red ? -12.75 : 12.75), ty = 72 + (far ? 16.483 : -16.483);
    const X = x => x * 3, Y = y => 432 - y * 3;
    const shotAt = (px, py) => {
      const s = shotFrom(px, py, tx, ty, far, h, nowElev, rising);
      if (!s.v) return s;
      const rpm = rpmOf(s.v);
      return {d: s.d, rpm, ok: s.ok && rpmOk(s.v), why: !s.ok ? s.why : rpm > S('MAX_RPM') ? 'RPM too high' : rpm < F('MIN_RPM') ? 'RPM below MIN_RPM' : ''};
    };
    let svg = '';
    for (let i = 1; i < 6; i++) svg += poly([[X(i * 24), 0], [X(i * 24), 432]], 'var(--line)', 1) + poly([[0, Y(i * 24)], [432, Y(i * 24)]], 'var(--line)', 1);
    for (let px = 6; px < 144; px += 6) for (let py = 6; py < 144; py += 6) svg += `<circle cx="${X(px)}" cy="${Y(py)}" r="2.5" fill="${shotAt(px, py).ok ? 'var(--on)' : 'var(--off)'}"/>`;
    for (const hx of [59.25, 84.75]) svg += `<rect x="${X(hx) - 15}" y="${Y(72 + 21.5)}" width="30" height="129" fill="none" stroke="${hx < 72 ? '#e5484d' : '#3b82f6'}" stroke-width="2"/>`;
    const a = Math.atan2(ty - bot[1], tx - bot[0]), turret = ((a * 180 / Math.PI - heading + 540) % 360) - 180;
    const hr = heading * Math.PI / 180;
    svg += poly([[X(bot[0]), Y(bot[1])], [X(tx), Y(ty)]], 'var(--warn)', 2, '5 4') + `<circle cx="${X(tx)}" cy="${Y(ty)}" r="6" fill="var(--warn)"/><circle cx="${X(bot[0])}" cy="${Y(bot[1])}" r="11" fill="var(--acc)"/>` +
      poly([[X(bot[0]), Y(bot[1])], [X(bot[0] + 9 * Math.cos(hr)), Y(bot[1] + 9 * Math.sin(hr))]], 'var(--ink)', 3) + `<text x="6" y="14">far wall (y = 144)</text><text x="6" y="426">audience (y = 0)</text>`;
    $('#al_map').innerHTML = svg;
    const s = shotAt(bot[0], bot[1]), inLimits = turret >= T('MIN_ANGLE_DEG') && turret <= T('MAX_ANGLE_DEG');
    $('#al_mapinfo').innerHTML = `<p>Robot (${bot[0].toFixed(0)}, ${bot[1].toFixed(0)}), target (${tx.toFixed(1)}, ${ty.toFixed(1)})<br>Distance <b>${s.d.toFixed(0)} in</b><br>Turret angle <b>${turret.toFixed(0)}°</b>${inLimits ? '' : ' <span class="warn">outside turret limits</span>'}${s.rpm ? `<br>RPM <b>${s.rpm.toFixed(0)}</b>` : ''}</p><p class="${s.ok && inLimits ? '' : 'warn'}"><b>${s.ok && inLimits ? 'CAN SHOOT' : 'CANNOT SHOOT: ' + (s.why || 'turret cannot turn that far')}</b></p>`;
  };
  $('#al_al').onchange = $('#al_cell').onchange = $('#al_hd').oninput = drawMap;
  $('#al_map').onclick = e => { const b = $('#al_map').getBoundingClientRect(); bot = [clamp((e.clientX - b.left - 2) / 3, 0, 144), clamp(144 - (e.clientY - b.top - 2) / 3, 0, 144)]; drawMap(); };
  drawMap();

  bind(['al_al2', 'al_lim'], x => {
    let f = 0; const raw = [], flt = [], Y = a => 140 - a, lim = x.al_lim;
    for (let i = 0; i < 100; i++) { const a = i >= 10 && i < 35 ? 80 : 0; f += x.al_al2 * (a - f); raw.push([20 + i * 5, Y(a)]); flt.push([20 + i * 5, Y(f)]); }
    $('#al_acc').innerHTML = `<svg width="540" height="160" style="max-width:100%">${poly(raw, 'var(--off)', 1.5)}${poly(flt, 'var(--acc)')}${poly([[20, Y(lim)], [515, Y(lim)]], 'var(--warn)', 1.5, '5 4')}<text x="430" y="${Y(lim) - 4}">fire limit</text><text x="200" y="156">time (loops); grey = raw, blue = filtered</text></svg>`;
  });

  bind(['al_L', 'al_V', 'al_A', 'al_J'], x => {
    const a = trapezoidPlan(x.al_L, x.al_V, x.al_A), b = sCurvePlan(x.al_L, x.al_V, x.al_A, x.al_J), end = Math.max(planTime(a), planTime(b));
    const line = p => { const pts = []; for (let i = 0; i <= 100; i++) { const t = end * i / 100; pts.push([20 + i * 5, 170 - planVelocity(p, t) * 2]); } return pts; };
    $('#al_prof').innerHTML = `<svg width="540" height="190" style="max-width:100%">${poly(line(a), 'var(--acc)')}${poly(line(b), 'var(--warn)')}<text x="24" y="14">speed</text><text x="250" y="186">time</text></svg><p><span style="color:var(--acc)">Trapezoid</span>: ${planTime(a).toFixed(2)} s, peak ${a.vp.toFixed(0)} in/s. <span style="color:var(--warn)">S-curve</span>: ${planTime(b).toFixed(2)} s, peak ${b.vp.toFixed(0)} in/s.</p>`;
  });
}
