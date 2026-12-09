const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const test = require("node:test");
const vm = require("node:vm");

const html = fs.readFileSync(path.join(__dirname, "../console/m4e.html"), "utf8");
const benchCode = html.slice(html.indexOf("function speechWave"), html.indexOf('$("record").onclick'));

async function listen() {
  const elements = new Map();
  const uploads = [];
  const previews = [];
  let actions = 0;
  let feedFrame;
  const rate = 16000;
  const context = vm.createContext({
    AbortController, Blob, performance,
    audioFramesPerSecond: 40,
    maxRecordingSeconds: 30,
    sdk: {bench_voice_ready: true, flight_state: "ground"},
    $: id => {
      if (!elements.has(id)) elements.set(id, {});
      return elements.get(id);
    },
    clearPlan() {}, message() {}, showPlan() {}, update() {},
    showTranscript: result => { elements.get("text").rawText = result.raw_text; },
    openMicrophone: async () => ({rate}),
    readMicrophone: (_, onFrame) => {
      feedFrame = onFrame;
      return new Promise(() => {});
    },
    post: async (route, wav) => {
      assert.equal(route, "/api/transcribe");
      const seconds = (wav.size - 44) / (rate * 4);
      uploads.push(seconds);
      return {text: "起飞", raw_text: "起飞"};
    },
    showVoicePreview: async text => { previews.push(text); },
    classifyIntent: async () => ({
      model_plan: {action: "takeoff"}, plan: {action: "bench_motor_start"}, plan_id: "mock",
    }),
    submitPlan: async () => { actions += 1; },
  });
  await vm.runInContext(benchCode + "\nlistenForBench()", context);
  const frame = loud => new Float32Array(rate / 40).fill(loud ? 0.2 : 0);
  return {
    feed(seconds, loud = true) {
      const samples = frame(loud);
      for (let i = 0; i < seconds * 40; ++i) feedFrame(samples);
    },
    stop(discard = false) { vm.runInContext(`stopRecording?.(${discard})`, context); },
    async settled() { await new Promise(resolve => setImmediate(resolve)); },
    uploads, previews, elements,
    get actions() { return actions; },
  };
}

test("long speech with a natural pause reaches Paraformer in one clip and only previews", async () => {
  const bench = await listen();
  bench.feed(4);
  bench.feed(0.8, false);
  bench.feed(4);
  bench.feed(1.2, false);
  await bench.settled();
  assert.deepEqual(bench.uploads, [8.95]);
  assert.deepEqual(bench.previews, ["起飞"]);
  assert.equal(bench.elements.get("text").rawText, "起飞");
  assert.equal(bench.actions, 0);
});

test("stopping the microphone flushes unfinished speech for preview", async () => {
  const bench = await listen();
  bench.feed(12);
  bench.stop();
  await bench.settled();
  assert.deepEqual(bench.uploads, [12]);
  assert.deepEqual(bench.previews, ["起飞"]);
  assert.equal(bench.actions, 0);
});

test("speech beyond one recognition window is sent in bounded clips", async () => {
  const bench = await listen();
  bench.feed(32);
  bench.feed(1.2, false);
  await bench.settled();
  assert.deepEqual(bench.uploads, [30, 2.15]);
  assert.equal(bench.actions, 0);
});

test("the short-command flow and immediate cancellation retain their behavior", async () => {
  const bench = await listen();
  bench.feed(1);
  bench.feed(0.6, false);
  await bench.settled();
  assert.deepEqual(bench.uploads, [1.15]);
  assert.equal(bench.actions, 1);
  bench.feed(8);
  bench.stop(true);
  await bench.settled();
  assert.deepEqual(bench.uploads, [1.15]);
});
