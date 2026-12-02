const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const ECU = require('./model.js');
const result = ECU.optimize(ECU.defaults);

// Compare the nested search spaces and verify the basic numerical checks.
assert.equal(result.all.length, 6561);
assert.ok(ECU.compare(result.best, result.fixed[0]) <= 0);
assert.ok(ECU.compare(result.best3, result.best) <= 0);
assert.ok(result.heat.every(row => Math.abs(row[2].delta) < 1e-10));
assert.ok(result.best3.feasible);
assert.ok(Math.abs(result.best3.net - result.best3.draw + result.best3.rec) < 1e-9);
assert.equal(ECU.sim(ECU.defaults, result.best.path).score, result.best.score);

// Ensure the downloadable HTML contains the same model as the source edition.
const html = fs.readFileSync(path.join(__dirname, 'standalone.html'), 'utf8');
const model = fs.readFileSync(path.join(__dirname, 'model.js'), 'utf8');
assert.ok(html.includes(model));
console.log('8 assertions passed.');
