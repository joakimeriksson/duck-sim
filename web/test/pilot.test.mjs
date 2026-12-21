// The JavaScript pilot (pilot.js) flying Pollen's policies over the JavaScript world, in lockstep:
// the same checks as tests/test_pilot.py. A walking biped amplifies the last bits two runtimes'
// float32 maths differ in, so these check what the duck does, not the numbers; the networks
// themselves are checked against Python's onnxruntime on one input (run/web-ref-policy.json).
import { test } from "node:test";
import assert from "node:assert/strict";
import { readFileSync, existsSync } from "node:fs";
import { gunzipSync } from "node:zlib";
import loadMujoco from "@mujoco/mujoco";
import * as ort from "onnxruntime-web";
import { World, Bus } from "../world.js";
import { LoopbackHost, Brain, Pilot } from "../pilot.js";

const ROOT = new URL("../../", import.meta.url).pathname;
const MJB = ROOT + "web/assets/world.mjb.gz", POL = ROOT + "upstream/policies/";
const ready = existsSync(MJB) && existsSync(POL + "velstand.onnx");
ort.env.wasm.numThreads = 1;

let mj, model, walk, sitstand;
async function load() {
  if (model) return;
  mj = await loadMujoco();
  mj.FS.writeFile("/world.mjb", gunzipSync(readFileSync(MJB)));
  model = mj.MjModel.from_binary_path("/world.mjb", new mj.MjVFS());
  walk = await ort.InferenceSession.create(readFileSync(POL + "velstand.onnx"));
  sitstand = await ort.InferenceSession.create(readFileSync(POL + "alpha_sitstand.onnx"));
}
function duck(keyframe, seated) {
  const world = new World(mj, model, { keyframe, imuMount: "zero3" });
  const pilot = new Pilot(new LoopbackHost(new Bus(world.devices)), new Brain({ ort, walk, sitstand, seated, now: () => world.time }));
  pilot.bringUp();
  return { world, pilot };
}
async function run({ world, pilot }, seconds, twist = null) {
  for (let k = 0; k < Math.round(seconds / 0.02); k++) {
    if (twist) pilot.brain.twist = twist;
    await pilot.tick();
    for (let i = 0; i < 4; i++) world.step();
  }
}

test("the networks give Python's onnxruntime's actions", { skip: !(ready && existsSync(ROOT + "run/web-ref-policy.json")) && "run scripts/web-assets.py --reference" }, async () => {
  await load();
  const ref = JSON.parse(readFileSync(ROOT + "run/web-ref-policy.json", "utf8"));
  for (const [name, net] of [["velstand", walk], ["alpha_sitstand", sitstand]]) {
    const out = await net.run({ [net.inputNames[0]]: new ort.Tensor("float32", Float32Array.from(ref.obs), [1, ref.obs.length]) });
    const got = out[net.outputNames[0]].data, want = ref[name];
    const d = Math.max(...want.map((v, i) => Math.abs(v - got[i])));
    assert.ok(d < 1e-5, `${name}: actions differ by ${d}`);
  }
});

test("rises from the seat, then walks", { skip: !ready && "no policies or world: scripts/fetch-upstream.sh, scripts/web-assets.py" }, async () => {
  await load();
  const d = duck("SIT", true);
  await run(d, 4.0);
  assert.equal(d.pilot.brain.mode, "walk");
  assert.ok(d.world.truth().trunk[2] > 0.10, `standing: trunk at ${d.world.truth().trunk[2]}`);
  const x0 = d.world.truth().trunk[0];
  await run(d, 6.0, [0.3, 0, 0]);
  const t = d.world.truth();
  assert.ok(t.trunk[2] > 0.10 && t.gravity[2] < -0.95, `upright: z ${t.trunk[2]}, gravity ${t.gravity[2]}`);
  assert.ok(t.trunk[0] - x0 > 0.4, `walked ${t.trunk[0] - x0} m`);
  d.world.data.delete();
});

test("sits down and stands up again", { skip: !ready }, async () => {
  await load();
  const d = duck("STAND", false);
  await run(d, 1.0);
  d.pilot.brain.sitToggle();
  await run(d, 3.0);
  assert.ok(d.world.truth().trunk[2] < 0.08, `seated: ${d.world.truth().trunk[2]}`);
  d.pilot.brain.sitToggle();
  await run(d, 2.0);
  assert.ok(d.world.truth().trunk[2] > 0.10, `standing: ${d.world.truth().trunk[2]}`);
  d.world.data.delete();
});
