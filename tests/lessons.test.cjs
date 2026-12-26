// Run with node --test tests/lessons.test.cjs. No network, browser or npm packages needed.
const test = require("node:test");
const assert = require("node:assert/strict");
const guides = require("../assets/lessons/guide.js");
const katex = require("../assets/katex/katex.min.js");

function values(key, input) {
  return guides[key].compute(input).bars.map(row => row[1]);
}
function near(a,b) {
  assert.ok(Math.abs(a-b) < 1e-10, a + " != " + b);
}

test("every slider position stays finite and all formulas compile with the book's KaTeX", () => {
  assert.equal(Object.keys(guides).length, 8);
  for (const {range,compute} of Object.values(guides)) {
    const [lo,hi,step] = range;
    for (let i=0; i<=Math.round((hi-lo)/step); i++) {
      const {bars,steps} = compute(Number((lo+i*step).toFixed(6)));
      for (const [,v,limit] of bars) assert.ok(Number.isFinite(v) && Math.abs(v)<=limit);
      assert.equal(steps.length,3);
      for (const [,tex,text] of steps) {
        assert.doesNotMatch(text,/NaN|Infinity|undefined/);
        if (i===0) katex.renderToString(tex,{throwOnError:true});
      }
    }
  }
});
test("01 SE(2) straight limit and reflected turn", () => {
  assert.deepEqual(values("arc",0),[.48,0]);
  const [x,y] = values("arc",.9);
  near(x,values("arc",-.9)[0]);
  near(y,-values("arc",-.9)[1]);
  near(Math.hypot(x,y-1.6/.9),1.6/.9);
});
test("02 determinant, straight and folded singularities", () => {
  for (let angle=-180; angle<=180; angle++) {
    const [a,b] = values("arm",angle);
    near(a*b,Math.abs(1.1*.9*Math.sin(angle*Math.PI/180)));
    assert.ok(a>=b && b>=0);
  }
  for (const angle of [-180,0,180]) assert.equal(values("arm",angle)[1],0);
});
test("03 pure delay phase loss in degrees", () => {
  const [before,after] = values("delay",.1);
  near(before-after,90/Math.PI);
  near(before,90-Math.atan(.25)*180/Math.PI);
});
test("04 Gibbs weights sum to 100 percent and have the expected ratio", () => {
  for (const temperature of [.2,1.6,10]) {
    const [a,b,c] = values("mppi",temperature);
    near(a+b+c,100);
    near(b/a,Math.exp(-2/temperature));
    near(c/a,Math.exp(-6/temperature));
  }
});
test("05 larger measurement variance pulls the mean toward the prior", () => {
  near(values("kf",1)[1],8);
  near(values("kf",16)[1],2);
  assert.match(guides.kf.compute(1).steps[2][2],/0\.8 m²/);
});
test("06 Huber derivative saturates at the live lab cutoff", () => {
  for (const e of [0,.11,.22,.44,2.2]) near(values("huber",e)[1], Math.min(e,.22));
});
test("07 byte distances agree with the rendered cell locations", () => {
  for (let n=2;n<=10;n++) {
    const {bars,cells} = guides.layout.compute(n);
    cells.forEach((row,i)=>assert.equal((row.indexOf("y1")-row.indexOf("x1"))*8,bars[i][1]));
  }
});
test("08 corridor filtering precedes the TTC trigger", () => {
  assert.match(guides.ttc.compute(0).steps[2][2],/0\.5 s, the trigger/);
  assert.match(guides.ttc.compute(7).steps[2][2],/the trigger/);
  for (const angle of [-8,8,45]) assert.match(guides.ttc.compute(angle).steps[2][2],/Exclude/);
});
