import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";
import vm from "node:vm";

const read = (path) => readFileSync(new URL(`../${path}`, import.meta.url), "utf8");
const context = vm.createContext({ window: {} });
vm.runInContext(read("js/realtime/simple_drive_hud.js"), context);
const hud = context.window.CarrotSimpleDriveHud;
const resolve = (data, state, metric) => JSON.parse(JSON.stringify(hud.resolve(data, state, metric)));

const driving = { carState: { vEgo: 12 }, selfdriveState: { enabled: true } };

test("driving shows speed, set speed, gap and gear", () => {
  const view = resolve({ speed: 43, setSpeed: 50, gap: 2, gear: "3" }, driving);
  assert.deepEqual([view.speed, view.setSpeed, view.gap, view.gear], ["43", "50", 2, "D3"]);
  assert.deepEqual([view.hold, view.reason, view.stopped], [null, null, false]);
});

test("no set speed while cruise is off", () => {
  const view = resolve({ speed: 43, setSpeed: 50 }, { carState: { vEgo: 12 }, selfdriveState: { enabled: false } });
  assert.deepEqual([view.setSpeed, view.stopped, view.reason], [null, false, null]);
});

test("the slowdown reason names its source and distance", () => {
  const state = { ...driving, carrotMan: { desiredSource: "cam", xSpdDist: 320 } };
  const data = { speed: 62, setSpeed: 70, cruiseOverride: { kph: 50, label: "cam", mode: 4 } };
  assert.deepEqual(resolve(data, state).reason, { text: "과속카메라", icon: "camera", distance: "320m", speed: "50" });
  assert.equal(resolve(data, { ...state, carrotMan: { desiredSource: "hda", xSpdDist: 320 } }).reason.distance, "감속 중");
  assert.equal(resolve({ ...data, cruiseOverride: { kph: 50, label: "VTURN", mode: 2 } }, driving).reason.text, "커브");
  assert.equal(resolve({ ...data, cruiseOverride: { kph: 75, label: "eco", mode: 1 } }, driving).reason, null);
  assert.equal(resolve(data, state, false).reason.distance, "0.2mi");
});

test("the hold lamp is lit only while the car is held", () => {
  const held = (softHoldActive, enabled) => resolve(
    { speed: 0, setSpeed: 50, cruiseOverride: { kph: 30, label: "road", mode: 4 } },
    { carState: { vEgo: 0, softHoldActive }, selfdriveState: { enabled } },
  );
  assert.deepEqual(held(2, true).hold, { text: "HOLD", lamp: true, lit: true });
  assert.deepEqual([held(2, true).setSpeed, held(2, true).stopped, held(2, true).reason], [null, true, null]);
  assert.equal(held(1, false).hold.lit, false);
  assert.equal(held(2, false).hold.lit, false);
  const cruise = held(0, true);
  assert.deepEqual([cruise.hold.text, cruise.setSpeed], ["정차 유지", "50"]);
});

test("the page loads the screen before the code that draws it", () => {
  const page = read("index.html");
  const at = page.indexOf("/js/realtime/simple_drive_hud.js");
  assert.ok(at > 0 && at < page.indexOf("/js/realtime/home_drive.js"));
  assert.match(read("js/realtime/home_drive.js"), /DriveScreenStyle: finiteParamNumber/);
  assert.match(readFileSync(new URL("../../server/live_runtime/broker.py", import.meta.url), "utf8"), /"DriveScreenStyle"/);
});
