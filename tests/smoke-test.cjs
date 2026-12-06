// Isolated callback tests; these do not simulate the vehicle dynamics.
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');
const root = path.join(__dirname, '..', 'controllers');
const scenarios = {
  'block-on-slope': [{x:-2,dx:0,T:0.02},{x:0,dx:0,T:0.04},{x:0.2,dx:-0.1,T:0.06}],
  'airplane-takeoff': [{x:0,y:1.5,vx:0,vy:0,pitch:0,pitch_rate:0,T:0.02},{x:100,y:100,vx:40,vy:2,pitch:0.1,pitch_rate:0.01,T:0.04},{x:1000,y:600,vx:50,vy:0,pitch:0,pitch_rate:0,T:0.06}],
  'airplane-landing': [{x:0,y:350,vx:50,vy:0,pitch:0,pitch_rate:0,T:0.02},{x:500,y:80,vx:20,vy:-2,pitch:-0.05,pitch_rate:0.01,T:0.04},{x:1000,y:1.5,vx:2,vy:0,pitch:0,pitch_rate:0,T:0.06}]
};
let count = 0;
for (const [scenario, states] of Object.entries(scenarios)) {
  for (const filename of fs.readdirSync(path.join(root, scenario)).filter(f=>f.endsWith('.js'))) {
    const code = fs.readFileSync(path.join(root, scenario, filename), 'utf8');
    const ctx = vm.createContext({console:{log(){}},monitor(){},document:{querySelector(){return {innerText:''}}}});
    vm.runInContext(code, ctx, {filename,timeout:1000});
    assert.equal(typeof ctx.controlFunction, 'function');
    for (const state of states) {
      ctx.state = state;
      const output = vm.runInContext('controlFunction(state)', ctx, {timeout:1000});
      if (scenario === 'block-on-slope') assert.ok(Number.isFinite(output));
      else for (const key of ['throttle','elevator','brake']) assert.ok(Number.isFinite(output[key]), `${key} must be finite`);
    }
    count++;
    console.log(`PASS ${scenario}/${filename}`);
  }
}
console.log(`${count} controllers passed callback smoke tests.`);
