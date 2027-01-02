"use strict";

// The simple C4 driving screen (DriveScreenStyle=1, ui/mici/onroad/simple_hud.py) for Carrot Vision.
// It lives inside the Carrot HUD overlay, so the overlay still owns when and where the HUD shows.
// Plain script on purpose: nothing in js/generated has to be rebuilt for it.
window.CarrotSimpleDriveHud = (() => {
  // Same words as carrot/drive_screen.py REASONS.
  const REASONS = {
    cam: "과속카메라", section: "구간단속", bump: "과속방지턱", police: "이동식 단속", waze: "단속 제보",
    road: "도로 제한", school: "보호구역", gas: "가속 페달", hda_toll: "톨게이트", ramp: "램프",
    turn: "회전", fork: "분기", uturn: "유턴", atc: "경로 안내", atc2: "경로 안내", route: "경로 커브",
    curve: "커브", vturn: "커브", model: "커브",
  };
  const ICONS = {
    bump: "bump", road: "road", school: "road", hda_toll: "road", gas: "road",
    ramp: "curve", turn: "curve", fork: "curve", uturn: "curve", atc: "curve", atc2: "curve", route: "curve",
    curve: "curve", vturn: "curve", model: "curve",
  };
  const ICON_PATHS = {
    bump: "M2 19H6L9 14L13 11L17 14L20 19H24",
    curve: "M7 24V19L10 15L16 12L19 8V3",
    road: "M13 4.5a9.5 9.5 0 1 0 .01 0Z",
    camera: "M6 8H20a2 2 0 0 1 2 2V18a2 2 0 0 1-2 2H6a2 2 0 0 1-2-2V10a2 2 0 0 1 2-2ZM13 11.5a2.5 2.5 0 1 0 .01 0Z",
  };
  const ECO = 1;  // override mode above the set speed, not a slowdown
  const STANDSTILL = 0.1;  // m/s

  const number = (value) => {
    const n = value == null || value === "" ? NaN : Number(value);
    return Number.isFinite(n) ? n : 0;
  };

  function reasonDistance(carrotMan) {
    const source = String(carrotMan?.desiredSource || "").trim().toLowerCase();
    if (["cam", "section", "bump", "police", "waze"].includes(source)) return Math.max(0, number(carrotMan.xSpdDist));
    if (source === "atc") return Math.max(0, number(carrotMan.xDistToTurn));
    return 0;  // the live stream carries no distance for the other sources
  }

  function distanceText(metres, metric) {
    if (metres < 1) return "감속 중";
    if (!metric) {
      const feet = metres * 3.28084;
      return feet < 1000 ? `${Math.round(feet)}ft` : `${(metres / 1609.344).toFixed(1)}mi`;
    }
    return metres < 1000 ? `${Math.round(metres)}m` : `${(metres / 1000).toFixed(1)}km`;
  }

  // data: what the HUD overlay last showed (display units); state: the raw live or replay state.
  function resolve(data = {}, state = {}, metric = true) {
    const car = state?.carState || {};
    const engaged = Boolean(state?.selfdriveState?.enabled ?? state?.controlsState?.enabled);
    const softHold = number(car.softHoldActive);
    let hold = null;
    if (car.brakeHoldActive) hold = { text: "HOLD", lamp: true, lit: true };
    else if (softHold > 0) hold = { text: "HOLD", lamp: true, lit: engaged && softHold >= 2 };
    else if (engaged && Math.abs(number(car.vEgo)) < STANDSTILL) hold = { text: "정차 유지", lamp: false, lit: false };

    const setSpeed = engaged && data.setSpeed != null && !hold?.lit ? data.setSpeed : null;
    const override = engaged ? data.cruiseOverride : null;
    const slowing = Boolean(override) && override.mode !== ECO;
    const label = String(override?.label || "").toLowerCase();
    return {
      speed: data.speed == null ? "0" : String(Math.max(0, data.speed)),
      setSpeed: setSpeed == null ? null : String(setSpeed),
      stopped: setSpeed == null && hold != null,
      slowing,
      carrot: !hold?.lamp && number(car.carrotCruise) > 0,
      gap: number(data.gap),
      gear: data.gear == null ? "" : (/^\d+$/.test(data.gear) ? `D${data.gear}` : String(data.gear)),
      traffic: data.trafficState === 1 ? "red" : data.trafficState === 2 ? "green" : "",
      hold,
      reason: !hold && slowing ? {
        text: REASONS[label] || "감속",
        icon: ICONS[label] || "camera",
        distance: distanceText(reasonDistance(state?.carrotMan), metric),
        speed: String(override.kph),
      } : null,
    };
  }

  function create(root) {
    const doc = root.ownerDocument;
    const node = (className, parent, text = "") => {
      const item = doc.createElement("div");
      item.className = className;
      item.textContent = text;
      parent.appendChild(item);
      return item;
    };
    const box = node("simple-hud", root);
    const chip = node("simple-hud__chip", box);
    const clock = node("simple-hud__clock", chip);
    const gear = node("simple-hud__gear", chip);
    const light = node("simple-hud__light", chip);
    const panel = node("simple-hud__speed", box);
    const speed = node("simple-hud__value", panel);
    const line = node("simple-hud__line", panel);
    const label = node("simple-hud__label", line);
    const setSpeed = node("simple-hud__set", line);
    const gap = node("simple-hud__gap", line);
    for (let i = 0; i < 4; i += 1) node("simple-hud__bar", gap);
    const stopped = node("simple-hud__stopped", panel, "정차 중");
    const hold = node("simple-hud__hold", box);
    const reason = node("simple-hud__reason", box);
    const icon = doc.createElementNS("http://www.w3.org/2000/svg", "svg");
    icon.setAttribute("viewBox", "0 0 26 28");
    icon.setAttribute("class", "simple-hud__icon");
    const iconPath = doc.createElementNS("http://www.w3.org/2000/svg", "path");
    icon.appendChild(iconPath);
    reason.appendChild(icon);
    const words = node("simple-hud__words", reason);
    const reasonText = node("simple-hud__reasonText", words);
    const distance = node("simple-hud__distance", words);
    const target = node("simple-hud__target", reason);
    let signature = "";

    function show(view, time) {
      const next = JSON.stringify([view, time]);
      if (next === signature) return;
      signature = next;
      clock.textContent = time;
      gear.textContent = view.gear;
      gear.hidden = !view.gear;
      light.hidden = !view.traffic;
      light.dataset.state = view.traffic;
      speed.textContent = view.speed;
      line.hidden = view.stopped;
      stopped.hidden = !view.stopped;
      label.textContent = view.carrot ? "당근" : "설정";
      label.classList.toggle("is-carrot", view.carrot);
      setSpeed.textContent = view.setSpeed ?? "--";
      setSpeed.classList.toggle("is-on", view.setSpeed != null && !view.slowing);
      Array.from(gap.children).forEach((bar, i) => bar.classList.toggle("is-on", i < view.gap));
      hold.hidden = !view.hold;
      hold.textContent = view.hold?.text || "";
      hold.classList.toggle("is-lamp", Boolean(view.hold?.lamp));
      hold.classList.toggle("is-lit", Boolean(view.hold?.lit));
      reason.hidden = !view.reason;
      if (view.reason) {
        iconPath.setAttribute("d", ICON_PATHS[view.reason.icon]);
        reasonText.textContent = view.reason.text;
        distance.textContent = view.reason.distance;
        target.textContent = view.reason.speed;
      }
    }
    return { box, show };
  }

  let mounted = null;
  let mountedRoot = null;

  // Called once per drawn frame.
  function update(enabled, state, metric = true) {
    const overlay = window.CarrotHudOverlay;
    const root = overlay?.root;
    if (!root) return false;
    root.classList.toggle("is-simple", Boolean(enabled));
    if (!enabled) return false;
    if (mountedRoot !== root) {
      mounted = create(root);
      mountedRoot = root;
    }
    const now = new Date();
    const time = `${String(now.getHours()).padStart(2, "0")}:${String(now.getMinutes()).padStart(2, "0")}`;
    mounted.show(resolve(overlay.status?.().data || {}, state, metric), time);
    return true;
  }

  return Object.freeze({ resolve, update });
})();
