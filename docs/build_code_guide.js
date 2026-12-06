// Rebuilds docs/code_guide.html from the current Java sources.  Run from anywhere:  node docs/build_code_guide.js
const fs = require('fs');
const path = require('path');
const root = path.join(__dirname, '..', 'TeamCode', 'src', 'main', 'java');

// Plain-English one-liners. A file without one still appears, with a generic note.
const DESC = {
  'Robot.java': 'The hub. Builds the enabled subsystems, updates them every loop, decides when it is safe to feed, prints telemetry.',
  'Lineup.java': 'Reads the ENABLED switches and applies the dependencies (odometry needs drivetrain; flywheel and turret need odometry).',
  'HardwareCheck.java': 'Lists the devices the enabled subsystems need and reports all missing ones at once.',
  'AllianceTeleOp.java': 'Startup and run loop shared by every match program.',
  'TwoPlayerTeleOp.java': 'Two-driver buttons. Button map is in the comment at the top.',
  'SoloTeleOp.java': 'One-driver buttons: intake always on, right trigger shoots.',
  'RedSoloTeleOp.java': 'One driver, RED.',
  'BlueSoloTeleOp.java': 'One driver, BLUE.',
  'RedTeleOp.java': 'The program you pick when you are RED.',
  'BlueTeleOp.java': 'The program you pick when you are BLUE.',
  'DrivetrainTest.java': 'Spins one wheel at a time to check motor names and directions.',
  'Drivebase.java': 'Mecanum mixing and the stick curve.',
  'AutoDrivebase.java': 'Wraps the Pedro follower: follow paths, hold a point, report pose and velocity. Currently uses NoProfile.',
  'AutoAim.java': 'Blocking "aim and shoot" call for autonomous code.',
  'AutoAimStep.java': 'The same aim and shoot, one tick at a time, for command-style autonomous code.',
  'AutoAimLogic.java': 'Hardware-free state machine used by the two above.',
  'AutoAimTunables.java': 'autoAim timeouts and behaviour.',
  'PathFollowingTunables.java': 'Pedro path constraints and the loop time guard.',
  'IntakeTransfer.java': 'Runs intake and transfer together; either can be switched off.',
  'Intake.java': 'One motor: forward, backward, stop.',
  'Transfer.java': 'One motor: forward, backward, stop.',
  'Shooter.java': 'Owns the flywheel and turret: solve the shot, command them, report ready().',
  'ShotSolver.java': 'Ballistics math (no air drag). No hardware.',
  'ShotTable.java': 'Distance to RPM by interpolating measured rows.',
  'TurretAiming.java': 'Turns pose and motion into turret angle and RPM.',
  'Flywheel.java': 'Two motors held at a target speed, with a 5000 RPM ceiling and a stall guard.',
  'FlywheelPIDF.java': 'The velocity controller formula.',
  'FlywheelController.java': 'Interface for a flywheel controller.',
  'Turret.java': 'Two servos moved to an angle, with limits and an angle estimate.',
  'TurretLimits.java': 'Reads the soft limits.',
  'AxonServo.java': 'Servo helper with optional analog feedback and stall detection.',
  'AxonServoMath.java': 'Hardware-free math for AxonServo.',
  'FlowerMech.java': 'Moves the flower arm servo(s).',
  'FlowerMechLogic.java': 'Deploy, dwell, stow and fault state machine.',
  'Gate.java': 'Open or close one servo.',
  'GateLogic.java': 'Small time-step helper.',
  'Limelight.java': 'Reads tx from the camera.',
  'OdomPods.java': 'Empty leftover; settings are in OdometryTunables.',
  'TurretServoLimits.java': 'Empty leftover; limits are in TurretTunables.',
  'FieldConstants.java': 'Field geometry and the points to aim at.',
  'Alliance.java': 'BLUE or RED.',
  'Constants.java': 'Pedro follower setup. Pedro tuning results are pasted here.',
  'Tuning.java': 'Pedro Pathing tuning OpMode (library code). Ignores the ENABLED switches.'
};

const walk = d => fs.readdirSync(d, { withFileTypes: true })
  .flatMap(e => e.isDirectory() ? walk(path.join(d, e.name)) : e.name.endsWith('.java') ? [path.join(d, e.name)] : []);

const files = [], tunables = {};
for (const f of walk(root).sort()) {
  const rel = path.relative(root, f).split(path.sep).join('/');
  const name = path.basename(f);
  const src = fs.readFileSync(f, 'utf8').replace(/\r\n/g, '\n');
  let desc = DESC[name];
  if (!desc) {
    if (name.endsWith('Tunables.java')) desc = 'Adjustable values. See tab 4.';
    else if (rel.includes('motion_profiling')) desc = 'Optional drive acceleration shaping (only used if chosen in AutoDrivebase).';
    else if (rel.includes('teleop/demo')) desc = 'Demo OpMode or demo helper. The comment at the top explains its controls.';
    else desc = 'See the comment at the top of the file.';
  }
  files.push({ path: rel, desc, src });
  if (name.endsWith('Tunables.java')) {
    const fields = [];
    const re = /(?:\/\*\*((?:(?!\*\/)[\s\S])*)\*\/\s*)?public static (?!final\b)[\w.\[\]]+ (\w+) =\s*([^;]+);([^\n]*)/g;
    for (let m; (m = re.exec(src));) {
      const doc = (m[1] || '').replace(/^\s*\* ?/gm, '').replace(/\s+/g, ' ').trim();
      fields.push({ name: m[2], value: m[3].trim().replace(/\s+/g, ' '), doc, placeholder: /PLACEHOLDER/.test(doc + m[4]) });
    }
    tunables[name.slice(0, -5)] = fields;
  }
}
// folder by folder, so the list groups cleanly
const dirOf = p => p.slice(0, p.lastIndexOf('/'));
files.sort((a, b) => dirOf(a.path).localeCompare(dirOf(b.path)) || a.path.localeCompare(b.path));

// Line-by-line notes: docs/notes/<ClassName>.txt, each line "start of a code line ::: explanation".
// A note covers from its anchor line down to the next anchor. Anchors are searched in order; a miss fails the build.
const notesDir = path.join(__dirname, 'notes');
let problems = 0, covered = 0, codeTotal = 0;
const isCode = l => l.trim() && !/^\s*(import|package) /.test(l) && !/^[\s{}();]*$/.test(l);
for (const f of files) {
  const cls = f.path.slice(f.path.lastIndexOf('/') + 1, -5);
  const lines = f.src.split('\n');
  codeTotal += lines.filter(isCode).length;
  const np = path.join(notesDir, cls + '.txt');
  if (!fs.existsSync(np)) {
    if (!cls.endsWith('Tunables')) continue;
    // Tunables files: each setting's own source comment is its explanation, so it cannot drift from the code.
    const auto = [];
    lines.forEach((l, i) => {
      const m = l.match(/public static (?!final\b)[\w.\[\]]+ (\w+) =/);
      if (!m) return;
      let s = i;
      if (i && lines[i - 1].trim().endsWith('*/')) { s = i - 1; while (s && !lines[s].includes('/**')) s--; }
      const d = (tunables[cls] || []).find(x => x.name === m[1]);
      auto.push([s, '`' + m[1] + '`: ' + ((d && d.doc) || 'see the comment in the code.') + (d && d.placeholder ? ' MEASURE THIS ON THE ROBOT.' : '')]);
    });
    f.notes = auto;
    if (auto.length) covered += lines.slice(auto[0][0]).filter(isCode).length;
    continue;
  }
  const notes = [];
  let from = 0;
  for (const raw of fs.readFileSync(np, 'utf8').split(/\r?\n/)) {
    if (!raw.trim()) continue;
    const k = raw.indexOf(' ::: ');
    if (k < 0) { console.error('BAD NOTE', cls, raw); problems++; continue; }
    const anchor = raw.slice(0, k).trim();
    let i = from;
    while (i < lines.length && !lines[i].trim().startsWith(anchor)) i++;
    if (i === lines.length) { console.error('UNMATCHED', cls, JSON.stringify(anchor)); problems++; continue; }
    notes.push([i, raw.slice(k + 5)]);
    from = i + 1;
  }
  f.notes = notes;
  if (notes.length) {
    covered += lines.slice(notes[0][0]).filter(isCode).length;
    notes.forEach((n, j) => {
      const size = lines.slice(n[0], j + 1 < notes.length ? notes[j + 1][0] : lines.length).filter(isCode).length;
      if (size > 14) console.log('  long block', cls, 'line', n[0] + 1, size, 'lines');
    });
    const before = lines.slice(0, notes[0][0]).filter(isCode).length;
    if (before) console.log('  ', cls, before, 'lines before first note');
  }
}
console.log('notes cover', covered, 'of', codeTotal, 'code lines');
if (problems) process.exitCode = 1;

const data = JSON.stringify({ built: new Date().toISOString().slice(0, 10), files, tunables }).replace(/</g, '\\u003c');
const template = fs.readFileSync(path.join(__dirname, 'code_guide_template.html'), 'utf8');
const out = path.join(__dirname, 'code_guide.html');
const algo = fs.readFileSync(path.join(__dirname, 'algorithms.js'), 'utf8');
fs.writeFileSync(out, template.replace('/*DATA*/null', () => data).replace('/*ALGO*/', () => algo));
console.log('wrote', out, '-', files.length, 'files,', Object.keys(tunables).length, 'tunables classes');
