const commandList = [
  ["REQ_SENSOR", "REQ SENSOR"],
  ["QR_SCAN", "QR SCAN"],
  ["DRIVE_TEST", "DRIVE TEST"],
  ["TURN_LEFT", "TURN LEFT"],
  ["TURN_RIGHT", "TURN RIGHT"],
  ["LIFT_UP", "LIFT UP"],
  ["LIFT_DOWN", "LIFT DOWN"],
  ["BUZZER", "BUZZER"]
];

const riskyCommands = new Set([
  "QR_SCAN",
  "DRIVE_TEST",
  "TURN_LEFT",
  "TURN_RIGHT",
  "LIFT_UP",
  "LIFT_DOWN",
  "BUZZER"
]);
const lidarKeys = ["F", "FL", "FR", "L", "R", "B", "MIN", "C", "OK"];
const binKeys = ["0", "30", "60", "90", "120", "150", "180", "210", "240", "270", "300", "330"];
let latestState = null;
let latestConfig = null;
let latestFieldMap = null;
let latestFieldState = null;
let configDirty = false;

function byId(id) {
  return document.getElementById(id);
}

function isNumber(value) {
  return typeof value === "number" && Number.isFinite(value);
}

async function getJson(url) {
  const response = await fetch(url);
  if (!response.ok) {
    throw new Error(`${url} ${response.status}`);
  }
  return response.json();
}

async function postJson(url, body) {
  const response = await fetch(url, {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify(body)
  });
  const payload = await response.json().catch(() => ({}));
  if (!response.ok) {
    const detail = payload.errors
      ? payload.errors.join("; ")
      : (payload.detail ? `${payload.error}: ${payload.detail}` : payload.error);
    throw new Error(detail || `${url} ${response.status}`);
  }
  return payload;
}

async function refresh() {
  try {
    const [state, config, fieldState] = await Promise.all([
      getJson("/api/state"),
      getJson("/api/config"),
      getJson("/api/field/state").catch(() => null)
    ]);
    latestState = state;
    latestConfig = config;
    latestFieldState = fieldState;
    renderState(state);
    renderConfig(config, state);
    if (!latestFieldMap) {
      latestFieldMap = await getJson("/api/field/map").catch(() => null);
    }
    if (latestFieldMap) {
      renderField(latestFieldMap, fieldState);
    }
    byId("status-line").textContent = `Updated ${new Date(state.timestamp_ms).toLocaleTimeString()}`;
  } catch (error) {
    byId("status-line").textContent = `Dashboard error: ${error.message}`;
  }
}

function renderState(state) {
  const safety = state.safety || {};
  const sensors = state.prizm_sensor || {};
  const command = state.command || {};
  byId("mode-value").textContent = state.mode || "-";
  byId("serial-value").textContent = safety.serial_ok ? "READY" : "NOT READY";
  byId("serial-port-value").textContent = safety.serial_connected ? "OPEN" : "DISCONNECTED";
  byId("ready-probe-value").textContent = safety.ready_probe_status || "-";
  byId("last-probe-value").textContent = safety.last_ready_probe_ms
    ? new Date(safety.last_ready_probe_ms).toLocaleTimeString()
    : "-";
  byId("last-rx-value").textContent = safety.last_prizm_rx_line || "-";
  byId("active-command-value").textContent = command.active || "-";
  byId("collision-value").textContent = safety.collision_risk ? "RISK" : "CLEAR";
  byId("collision-value").className = safety.collision_risk ? "bad" : "good";
  byId("stop-reason-value").textContent = safety.last_stop_reason || "-";
  byId("tcrt-value").textContent = sensors.tcrt || "000";
  byId("sonic-front-value").textContent = `${sensors.front_cm ?? 999} cm`;
  byId("sonic-back-value").textContent = `${sensors.back_cm ?? 999} cm`;
  byId("sonic-left-value").textContent = `${sensors.left_cm ?? 999} cm`;
  byId("sonic-right-value").textContent = `${sensors.right_cm ?? 999} cm`;
  renderLidar(state.lidar || {});
  renderLidarDebug(state.lidar || {}, latestConfig || {});
  renderLogs(state.logs || {});
  updateButtonState(state);
}

function renderLidar(lidar) {
  const grid = byId("lidar-grid");
  grid.innerHTML = "";
  lidarKeys.forEach((key) => {
    const item = document.createElement("div");
    item.className = "metric";
    const label = document.createElement("span");
    label.textContent = key;
    const value = document.createElement("strong");
    const raw = lidar[key];
    value.textContent = key === "OK" ? (raw ? "true" : "false") : String(raw ?? 999);
    if (key === "MIN" && isNumber(raw) && raw < 20) {
      value.className = "bad";
    }
    item.append(label, value);
    grid.appendChild(item);
  });
}

function renderLidarDebug(lidar, config) {
  const warning = byId("lidar-warning");
  const debug = lidar.debug || {};
  if (lidar.OK) {
    warning.textContent = "";
  } else {
    warning.textContent = `Lidar OK=false (${debug.reason || "unknown"}). RPLIDAR motor may still spin even when serial scan data is invalid. Check USB noise, power, dmesg, min_quality, min_distance_cm.`;
  }

  const lidarConfig = (config && config.lidar) || {};
  const configView = byId("lidar-config-view");
  configView.innerHTML = "";
  [
    ["angle_offset_deg", lidarConfig.angle_offset_deg],
    ["min_quality", lidarConfig.min_quality],
    ["min_distance_cm", lidarConfig.min_distance_cm],
    ["max_distance_cm", lidarConfig.max_distance_cm],
    ["sector_deg", JSON.stringify(lidarConfig.sector_deg || {})],
    ["raw_points", debug.raw_points ?? 0],
    ["valid_points", debug.valid_points ?? 0],
    ["quality_filtered", debug.quality_filtered ?? 0],
    ["distance_filtered", debug.distance_filtered ?? 0]
  ].forEach(([label, value]) => {
    configView.appendChild(smallMetric(label, value ?? "-"));
  });

  const binGrid = byId("angle-bin-grid");
  binGrid.innerHTML = "";
  const bins = lidar.angle_bins || {};
  binKeys.forEach((key) => {
    binGrid.appendChild(smallMetric(`${key} deg`, bins[key] ?? 999));
  });
}

function smallMetric(labelText, valueText) {
  const item = document.createElement("div");
  item.className = "small-metric";
  const label = document.createElement("span");
  label.textContent = labelText;
  const value = document.createElement("strong");
  value.textContent = String(valueText);
  item.append(label, value);
  return item;
}

function renderLogs(logs) {
  byId("prizm-log").textContent = formatLogs(logs.prizm_recent || []);
  byId("pi-log").textContent = formatLogs(logs.pi_recent || []);
}

function formatLogs(items) {
  return items
    .slice(-60)
    .map((item) => {
      const time = new Date(item.timestamp_ms).toLocaleTimeString();
      return `${time} ${item.line}`;
    })
    .join("\n");
}

function renderConfig(config, state) {
  const button = byId("save-config-button");
  const editable = state.mode === "IDLE";
  button.disabled = !editable;
  if (!configDirty) {
    byId("config-editor").value = JSON.stringify(config, null, 2);
  }
}

function renderField(map, fieldState) {
  const svg = byId("field-map");
  const field = map.field || {};
  const W = isNumber(field.size_x_mm) ? field.size_x_mm : 3400;
  const H = isNumber(field.size_y_mm) ? field.size_y_mm : 1400;
  const sy = (y) => H - y; // world y-up -> svg y-down

  svg.setAttribute("viewBox", `0 0 ${W} ${H}`);
  svg.setAttribute("preserveAspectRatio", "xMidYMid meet");
  svg.innerHTML = "";

  // Arena floor (gray) with a solid dark border = the outer boundary walls.
  appendRect(svg, 0, 0, W, H, "field-bg");

  // Physical wall blocks (blue) -- what makes it read as a floor plan, not zone cards.
  (map.structures || []).forEach((s) => {
    if (!isNumber(s.x_mm)) {
      return;
    }
    appendRect(svg, s.x_mm, sy(s.y_mm + s.h_mm), s.w_mm, s.h_mm, "structure");
  });

  // Line-tracer floor lines: multiple short SOLID black segments.
  (map.floor_lines || map.lines || []).forEach((ln) => {
    const el = appendLine(svg, ln.x1_mm, sy(ln.y1_mm), ln.x2_mm, sy(ln.y2_mm), "floor-line");
    if (isNumber(ln.w_mm)) {
      el.setAttribute("stroke-width", ln.w_mm);
    }
  });

  // START/FINISH: black-bordered box (not a filled area).
  const sf = map.start_finish;
  if (sf && isNumber(sf.x_mm)) {
    appendRect(svg, sf.x_mm, sy(sf.y_mm + sf.h_mm), sf.w_mm, sf.h_mm, "start-box");
    appendText(svg, sf.x_mm + sf.w_mm / 2, sy(sf.y_mm + sf.h_mm / 2), sf.label || "START/FINISH", "start-label");
  }

  // Zones: text labels only (no filled rectangle), centered in their display area.
  (map.zones || []).forEach((z) => {
    if (!isNumber(z.x_mm)) {
      return;
    }
    appendText(svg, z.x_mm + z.w_mm / 2, sy(z.y_mm + z.h_mm / 2), z.label || `Z${z.id}`, "zone-label");
  });

  renderRobotAndScan(svg, H, fieldState);
  renderFieldStatus(fieldState);
}

function renderRobotAndScan(svg, H, fieldState) {
  if (!fieldState) {
    return;
  }
  const pose = fieldState.pose || {};
  const scan = fieldState.scan || {};
  const stale = Boolean(scan.stale);

  (scan.points || []).forEach((p) => {
    appendCircle(svg, p[0], H - p[1], 16, stale ? "scan-point stale" : "scan-point");
  });

  if (!isNumber(pose.x_mm) || !isNumber(pose.y_mm)) {
    return;
  }
  const px = pose.x_mm;
  const py = pose.y_mm;
  const th = (isNumber(pose.theta_deg) ? pose.theta_deg : 0) * Math.PI / 180;
  const fwd = [Math.cos(th), Math.sin(th)];
  const left = [-Math.sin(th), Math.cos(th)];

  const robot = (latestConfig && latestConfig.robot) || {};
  const length = (isNumber(robot.length_cm) ? robot.length_cm : 38) * 10; // along forward
  const width = (isNumber(robot.width_cm) ? robot.width_cm : 32) * 10;    // lateral

  const corners = [[length / 2, width / 2], [length / 2, -width / 2], [-length / 2, -width / 2], [-length / 2, width / 2]];
  const poly = corners.map(([f, l]) => {
    const wx = px + f * fwd[0] + l * left[0];
    const wy = py + f * fwd[1] + l * left[1];
    return [wx, H - wy];
  });
  appendPolygon(svg, poly, "robot-body");

  const noseX = px + (length / 2 + 120) * fwd[0];
  const noseY = py + (length / 2 + 120) * fwd[1];
  appendLine(svg, px, H - py, noseX, H - noseY, "robot-heading");

  const lidar = (latestConfig && latestConfig.lidar) || {};
  const ox = (isNumber(lidar.offset_x_cm) ? lidar.offset_x_cm : 0) * 10;
  const oy = (isNumber(lidar.offset_y_cm) ? lidar.offset_y_cm : 0) * 10;
  const lx = px + ox * fwd[0] + oy * left[0];
  const ly = py + ox * fwd[1] + oy * left[1];
  appendCircle(svg, lx, H - ly, 18, "lidar-dot");
}

function renderFieldStatus(fieldState) {
  const el = byId("field-status");
  if (!el) {
    return;
  }
  if (!fieldState) {
    el.textContent = "";
    el.className = "field-status";
    return;
  }
  const pose = fieldState.pose || {};
  const scan = fieldState.scan || {};
  const conf = pose.confidence || "-";
  const count = isNumber(scan.count) ? scan.count : 0;
  el.textContent = `pose ${conf} · ${count} pts · ${scan.stale ? "STALE" : "fresh"}`;
  el.className = scan.stale ? "field-status stale" : "field-status";
}

function appendPolygon(svg, points, className) {
  const poly = document.createElementNS("http://www.w3.org/2000/svg", "polygon");
  poly.setAttribute("points", points.map((p) => `${p[0]},${p[1]}`).join(" "));
  poly.setAttribute("class", className);
  svg.appendChild(poly);
  return poly;
}

async function loadFieldMap() {
  try {
    latestFieldMap = await getJson("/api/field/map");
    renderField(latestFieldMap, latestFieldState);
  } catch (error) {
    // Non-fatal: refresh() retries the fetch on its next tick.
  }
}

function appendRect(svg, x, y, width, height, className) {
  const rect = document.createElementNS("http://www.w3.org/2000/svg", "rect");
  rect.setAttribute("x", x);
  rect.setAttribute("y", y);
  rect.setAttribute("width", width);
  rect.setAttribute("height", height);
  rect.setAttribute("class", className);
  svg.appendChild(rect);
  return rect;
}

function appendLine(svg, x1, y1, x2, y2, className) {
  const line = document.createElementNS("http://www.w3.org/2000/svg", "line");
  line.setAttribute("x1", x1);
  line.setAttribute("y1", y1);
  line.setAttribute("x2", x2);
  line.setAttribute("y2", y2);
  line.setAttribute("class", className);
  svg.appendChild(line);
  return line;
}

function appendCircle(svg, cx, cy, r, className) {
  const circle = document.createElementNS("http://www.w3.org/2000/svg", "circle");
  circle.setAttribute("cx", cx);
  circle.setAttribute("cy", cy);
  circle.setAttribute("r", r);
  circle.setAttribute("class", className);
  svg.appendChild(circle);
  return circle;
}

function appendText(svg, x, y, textValue, className) {
  const text = document.createElementNS("http://www.w3.org/2000/svg", "text");
  text.setAttribute("x", x);
  text.setAttribute("y", y);
  if (className) {
    text.setAttribute("class", className);
  }
  text.textContent = textValue;
  svg.appendChild(text);
  return text;
}

function buildCommandButtons() {
  const wrapper = byId("command-buttons");
  commandList.forEach(([command, label]) => {
    const button = document.createElement("button");
    button.dataset.command = command;
    button.textContent = label;
    button.addEventListener("click", () => sendCommand(command));
    wrapper.appendChild(button);
  });
}

function updateButtonState(state) {
  const safety = state.safety || {};
  const command = state.command || {};
  const serialConnected = Boolean(safety.serial_connected);
  const ready = Boolean(safety.serial_ok);
  const mode = state.mode || "UNKNOWN";
  const allowReqSensor = serialConnected && mode === "IDLE";
  const allowRisky = mode === "IDLE" && ready;
  byId("stop-button").disabled = !serialConnected;
  byId("busy-message").textContent = command.active
    ? `PRIZM is busy: ${command.active}`
    : "";
  renderDisabledReasons(mode, serialConnected, ready, command.active);
  document.querySelectorAll("#command-buttons button").forEach((button) => {
    const commandName = button.dataset.command;
    if (commandName === "REQ_SENSOR") {
      button.disabled = !allowReqSensor;
    } else if (riskyCommands.has(commandName)) {
      button.disabled = !allowRisky;
    } else {
      button.disabled = true;
    }
  });
}

function renderDisabledReasons(mode, serialConnected, ready, activeCommand) {
  const reasons = [];
  if (!serialConnected) {
    reasons.push("Serial port is not connected");
  }
  if (!ready) {
    reasons.push("PRIZM is not ready");
  }
  if (mode !== "IDLE") {
    reasons.push(`Current mode is ${mode}`);
  }
  if (activeCommand) {
    reasons.push(`PRIZM is busy: ${activeCommand}`);
  }
  const wrapper = byId("disabled-reasons");
  if (!reasons.length) {
    wrapper.textContent = "";
    return;
  }
  wrapper.innerHTML = "<strong>Manual commands disabled:</strong>";
  const list = document.createElement("ul");
  reasons.forEach((reason) => {
    const item = document.createElement("li");
    item.textContent = reason;
    list.appendChild(item);
  });
  wrapper.appendChild(list);
}

async function sendCommand(command) {
  byId("command-result").textContent = "";
  try {
    const result = await postJson("/api/command", { command });
    byId("command-result").textContent = result.ok ? `${command} sent` : JSON.stringify(result);
    await refresh();
  } catch (error) {
    byId("command-result").textContent = error.message;
  }
}

async function saveConfig() {
  try {
    const config = JSON.parse(byId("config-editor").value);
    const result = await postJson("/api/config", { config });
    latestConfig = result.config;
    configDirty = false;
    const message = result.restart_required
      ? `${result.message || "Config saved"} Restart required.`
      : "Config saved";
    byId("config-result").textContent = message;
    await refresh();
  } catch (error) {
    byId("config-result").textContent = error.message;
  }
}

byId("stop-button").addEventListener("click", () => sendCommand("STOP"));
byId("save-config-button").addEventListener("click", saveConfig);
byId("config-editor").addEventListener("input", () => {
  configDirty = true;
});

buildCommandButtons();
loadFieldMap();
refresh();
setInterval(refresh, 700);
