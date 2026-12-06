// Self-check: node docs/check_guide.js <output-test-page.html>  then open that page headless; it writes a RESULT line.
const fs = require('fs');
const path = require('path');
const html = fs.readFileSync(path.join(__dirname, 'code_guide.html'), 'utf8');
const probe = `<script>window.__e=[];window.onerror=(m,s,l)=>__e.push(m+' @'+l);</script>`;
function inPage() {
  const fail = [];
  const near = (what, got, want) => { if (!(Math.abs(got - want) < 1e-6)) fail.push(what + ' got ' + got + ' want ' + want); };
  try {
    for (const k of Object.keys(SUB)) selectSub(k);
    for (let i = 0; i < DATA.files.length; i++) selectFile(i);
    for (let i = 0; i < NOTED.length; i++) selectLine(i);
    selectSub('flower'); document.querySelector('#go').click();
    SWITCHES.forEach(k => state[k] = true); renderSwitch(); renderMap();
    document.querySelectorAll('#s-map .node').forEach(n => n.click());
    flow = 'shot'; renderLoop();
    document.querySelectorAll('input[type=range]').forEach(r => [r.min, r.max].forEach(v => { r.value = v; r.dispatchEvent(new Event('input')); }));
    // field map clicks and both selects, then the calculator
    const map = document.querySelector('#al_map');
    for (const id of ['#al_al', '#al_cell']) for (const o of [...document.querySelector(id).options]) { document.querySelector(id).value = o.value; document.querySelector(id).dispatchEvent(new Event('change')); }
    for (const [x, y] of [[10, 10], [200, 200], [420, 5]]) map.dispatchEvent(new MouseEvent('click', {clientX: x, clientY: y, bubbles: true}));
    for (const [id, val] of [['al_r1', 2800], ['al_m1', 2600], ['al_r2', 4200], ['al_m2', 4000]]) { const e = document.querySelector('#' + id); e.value = val; e.dispatchEvent(new Event('input')); }
    if (!document.querySelector('#al_fit').textContent.startsWith('New values')) fail.push('calculator: ' + document.querySelector('#al_fit').textContent);
    const text = document.querySelector('#s-algo').innerHTML.replace(/<[^>]*>/g, ' ');
    const bad = text.match(/.{0,40}(NaN|undefined|Infinity).{0,20}/);
    if (bad) fail.push('bad text: ' + bad[0]);
    // every ALL_CAPS name written in the chapters must exist in the sources
    const java = DATA.files.map(f => f.src).join('\n');
    const unknown = [...new Set(text.match(/[A-Z][A-Z0-9]*(_[A-Z0-9]+)+/g))].filter(n => !java.includes(n));
    if (unknown.length) fail.push('unknown names: ' + unknown);
    // expected values below were printed by the real Java classes (ShotSolver, ProfilePlanner)
    const h = 58.313 - 12;
    for (const d of [45, 80, 92]) if (solveShot(d, h, 45, 0, false).ok) fail.push('shot ' + d + ' should fail');
    near('T93', solveShot(93, h, 45, 0, false).T, 0.49177844868629217);
    near('v100', solveShot(100, h, 45, 0, false).v, 268.1692151612743);
    near('v120', solveShot(120, h, 45, 0, false).v, 274.6814286144913);
    near('v120+30', solveShot(120, h, 45, 30, false).v, 268.96477875056);
    near('T120-30', solveShot(120, h, 45, -30, false).T, 0.7003964948428416);
    // field coverage, from the real ShotSolver run over a 1 inch grid
    for (const [e, want] of [[45, 0.4], [50, 3.8], [55, 9.8], [65, 34.2]]) {
      const got = coverage(h, e, false, v => 60 * v / (2 * Math.PI * 1.89 * 0.45) <= 5000);
      if (Math.abs(got - want) > 0.051) fail.push('coverage ' + e + ' got ' + got + ' want ' + want);
    }
    const a = trapezoidPlan(48, 60, 90), b = sCurvePlan(48, 60, 90, 900), c = sCurvePlan(6, 60, 90, 900);
    near('trap time', planTime(a), 1.4666666666666666);
    near('s time', planTime(b), 1.5666666666666667);
    near('s short time', planTime(c), 0.6259911279353166);
    near('s short peak', c.vp, 19.16960075708925);
    const fit = fitFeedforward(0.1, 0.004, 1000, (0.1 + 0.004 * 1000 - 0.2) / 0.005, 2000, (0.1 + 0.004 * 2000 - 0.2) / 0.005);
    near('fit kV', fit.kV, 0.005); near('fit kS', fit.kS, 0.2);
    const missing = SWITCHES.concat('shooter', 'servo').filter(k => !DATA.files.some(f => f.path.endsWith('/' + SUB[k].file)));
    if (missing.length) fail.push('missing files ' + missing);
  } catch (e) { fail.push('THREW ' + e.stack); }
  document.body.prepend(Object.assign(document.createElement('div'), {id: 'RESULT',
    textContent: 'errors=' + JSON.stringify(window.__e) + ' failures=' + JSON.stringify(fail) + ' lineFiles=' + NOTED.length + ' chapters=' + document.querySelectorAll('#s-algo .card h2').length}));
}
fs.writeFileSync(process.argv[2], html.replace('<head>', '<head>' + probe).replace('</body>', () => '<script>(' + inPage + ')()</script></body>'));
