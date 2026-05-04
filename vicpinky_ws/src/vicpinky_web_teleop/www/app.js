/* global ROSLIB */

const STORAGE_KEY = "vicpinky_web_teleop.v1";
const DRIVE_MODE_TOPIC = "/drive_mode";
const DRIVE_MODE_DRIVE = "DRIVE";
const DRIVE_MODE_MANUAL = "MANUAL";

/** Default MJPEG port (must match `web_teleop.launch.xml` `web_port`). */
const DEFAULT_WEB_STREAM_PORT = "8080";

const DEFAULTS = {
  wsUrl: "ws://localhost:9090",
  cmdVelTopic: "/cmd_vel",
  streamUrl: "/stream.mjpg",
  maxLinear: 0.2,
  maxAngular: 0.5,
  pubHz: 15,
  keys: {
    forward: "w",
    back: "s",
    left: "a",
    right: "d",
    rotLeft: "q",
    rotRight: "e",
    estop: " ",
  },
};

function isLocalHostname(h) {
  if (h == null || h === "") return true;
  const x = String(h).toLowerCase();
  return x === "localhost" || x === "127.0.0.1" || x === "[::1]";
}

/** @param {string} wsUrl */
function robotHostFromWsUrl(wsUrl) {
  const m = String(wsUrl).trim().match(/^wss?:\/\/([^/:?#]+)/i);
  return m ? m[1] : null;
}

/**
 * If stream is still the generic relative path, point MJPEG at the same host as rosbridge
 * when that host is not loopback. Same-origin page on the robot keeps `/stream.mjpg`.
 * @param {{ wsUrl: string, streamUrl: string }} s */
function alignStreamUrlWithWsIfDefaultRel(s) {
  if (s.streamUrl !== "/stream.mjpg") return;
  const host = robotHostFromWsUrl(s.wsUrl);
  if (!host || isLocalHostname(host)) {
    s.streamUrl = "/stream.mjpg";
    return;
  }
  const pageHost = typeof window !== "undefined" ? window.location.hostname : "";
  if (!isLocalHostname(pageHost) && pageHost === host) {
    s.streamUrl = "/stream.mjpg";
  } else {
    s.streamUrl = `http://${host}:${DEFAULT_WEB_STREAM_PORT}/stream.mjpg`;
  }
}

function loadSettings() {
  try {
    const raw = localStorage.getItem(STORAGE_KEY);
    if (!raw) {
      const d = structuredClone(DEFAULTS);
      const h = typeof window !== "undefined" ? window.location.hostname : "";
      if (h && !isLocalHostname(h)) {
        d.wsUrl = `ws://${h}:9090`;
        d.streamUrl = "/stream.mjpg";
      }
      return d;
    }
    const obj = JSON.parse(raw);
    return {
      ...structuredClone(DEFAULTS),
      ...obj,
      keys: { ...structuredClone(DEFAULTS.keys), ...(obj.keys || {}) },
    };
  } catch {
    return structuredClone(DEFAULTS);
  }
}

function saveSettings(s) {
  localStorage.setItem(STORAGE_KEY, JSON.stringify(s));
}

function normalizeKey(s) {
  if (s == null) return "";
  const k = String(s);
  if (k === "Space") return " ";
  return k.length === 1 ? k : k;
}

function keyToLabel(k) {
  return k === " " ? "Space" : k;
}

const el = (id) => document.getElementById(id);

const PINK = "#ff4fa3";

// Visual-only transforms for the map preview (does not change ROS TF math).
// Defaults are tuned so the `/map` raster matches typical PGM viewers (KolourPaint-like),
// while still keeping the pink marker transforms consistent.
function getMapViewRotDegFromUrl() {
  try {
    const raw = new URLSearchParams(window.location.search).get("mapRot");
    if (raw === null || raw === "") return 0;
    const n = Number(raw);
    return Number.isFinite(n) ? n : 0;
  } catch {
    return 0;
  }
}

function getMapFlipYFromUrl() {
  try {
    const raw = new URLSearchParams(window.location.search).get("mapFlipY");
    if (raw === null || raw === "") return 0;
    const v = String(raw).toLowerCase();
    if (v === "1" || v === "true" || v === "yes") return 1;
    if (v === "0" || v === "false" || v === "no") return 0;
    const n = Number(raw);
    return n ? 1 : 0;
  } catch {
    return 0;
  }
}

function getMapFlipXFromUrl() {
  try {
    const raw = new URLSearchParams(window.location.search).get("mapFlipX");
    if (raw === null || raw === "") return 0;
    const v = String(raw).toLowerCase();
    if (v === "1" || v === "true" || v === "yes") return 1;
    if (v === "0" || v === "false" || v === "no") return 0;
    const n = Number(raw);
    return n ? 1 : 0;
  } catch {
    return 0;
  }
}

const MAP_VIEW_ROT_RAD = (getMapViewRotDegFromUrl() * Math.PI) / 180;
const MAP_VIEW_FLIP_X = getMapFlipXFromUrl() ? -1 : 1;
const MAP_VIEW_FLIP_Y = getMapFlipYFromUrl() ? -1 : 1;

/** ROS 2 frame ids: trim and strip a single leading slash so TF keys match /map header + tf2. */
function normalizeRosFrame(raw) {
  if (raw == null) return "";
  let s = String(raw).trim();
  if (s.startsWith("/")) s = s.slice(1);
  return s;
}

function getBaseFrameFromUrl() {
  try {
    const raw = new URLSearchParams(window.location.search).get("baseFrame");
    return normalizeRosFrame(raw || "base_footprint") || "base_footprint";
  } catch {
    return "base_footprint";
  }
}

const BASE_FRAME = getBaseFrameFromUrl();

const state = {
  settings: loadSettings(),
  ros: null,
  cmdVel: null,
  driveModePub: null,
  driveMode: DRIVE_MODE_DRIVE,
  mapSub: null,
  mapMsg: null,
  mapFrameId: "map", // from OccupancyGrid.header.frame_id (normalized), used as TF BFS root
  mapRasterFingerprint: "",
  amclSub: null,
  odomSub: null,
  tfSub: null,
  tfStaticSub: null,
  tfEdges: new Map(), // key: `${parent}>${child}` -> { t:{x,y,z}, q:{x,y,z,w} } (child pose in parent frame)
  poseFallbackTimer: null,
  poseSource: "none", // "tf" | "amcl" | "odom" | "none"
  pose: null, // { x, y, yaw }
  lastPoseAtMs: 0,
  poseEver: false,
  mapWatchTimer: null,
  poseWatchTimer: null,
  mapRaster: null, // { canvas, ctx, w, h }
  view: null, // { dw, dh, dx, dy, scale }
  raf: null,
  resizeObserver: null,
  pressed: new Set(),
  timer: null,
  lastFrameAt: 0,
  connected: false,
};

function applySettingsToUI() {
  el("wsUrl").value = state.settings.wsUrl;
  el("cmdVelTopic").value = state.settings.cmdVelTopic;
  el("streamUrl").value = state.settings.streamUrl;
  el("maxLinear").value = state.settings.maxLinear;
  el("maxAngular").value = state.settings.maxAngular;
  el("pubHz").value = state.settings.pubHz;

  el("keyForward").value = keyToLabel(state.settings.keys.forward);
  el("keyBack").value = keyToLabel(state.settings.keys.back);
  el("keyLeft").value = keyToLabel(state.settings.keys.left);
  el("keyRight").value = keyToLabel(state.settings.keys.right);
  el("keyRotLeft").value = keyToLabel(state.settings.keys.rotLeft);
  el("keyRotRight").value = keyToLabel(state.settings.keys.rotRight);
}

function pullSettingsFromUI() {
  const s = structuredClone(state.settings);
  s.wsUrl = el("wsUrl").value.trim();
  s.cmdVelTopic = el("cmdVelTopic").value.trim() || "/cmd_vel";
  s.streamUrl = el("streamUrl").value.trim() || "/stream.mjpg";
  s.maxLinear = Number(el("maxLinear").value || DEFAULTS.maxLinear);
  s.maxAngular = Number(el("maxAngular").value || DEFAULTS.maxAngular);
  s.pubHz = Math.max(1, Math.min(50, Number(el("pubHz").value || DEFAULTS.pubHz)));

  s.keys.forward = normalizeKey(el("keyForward").value.trim().toLowerCase()) || "w";
  s.keys.back = normalizeKey(el("keyBack").value.trim().toLowerCase()) || "s";
  s.keys.left = normalizeKey(el("keyLeft").value.trim().toLowerCase()) || "a";
  s.keys.right = normalizeKey(el("keyRight").value.trim().toLowerCase()) || "d";
  s.keys.rotLeft = normalizeKey(el("keyRotLeft").value.trim().toLowerCase()) || "q";
  s.keys.rotRight = normalizeKey(el("keyRotRight").value.trim().toLowerCase()) || "e";
  s.keys.estop = " ";

  alignStreamUrlWithWsIfDefaultRel(s);
  state.settings = s;
  el("streamUrl").value = s.streamUrl;
}

/** @param {"ok"|"err"|"neutral"} tone */
function setPill(id, text, tone) {
  const p = el(id);
  if (!p) return;
  p.textContent = text;
  p.classList.remove("pill-ok", "pill-err", "pill-neutral");
  p.classList.add(tone === "ok" ? "pill-ok" : tone === "err" ? "pill-err" : "pill-neutral");
}

function setMapStatus(text) {
  const mapStatus = el("mapStatusText");
  if (!mapStatus) return;
  mapStatus.textContent = text;
}

function setPoseStatus(text) {
  const poseStatus = el("poseStatusText");
  if (!poseStatus) return;
  poseStatus.textContent = text;
}

function setDriveModeText(mode) {
  const modeText = el("driveModeText");
  if (!modeText) return;
  modeText.textContent = `MODE: ${mode}`;
}

function publishDriveMode(mode) {
  if (!state.connected || !state.driveModePub) return false;
  try {
    state.driveModePub.publish(new ROSLIB.Message({ data: mode }));
    state.driveMode = mode;
    setDriveModeText(mode);
    return true;
  } catch {
    return false;
  }
}

function yawFromQuat(q) {
  if (!q) return 0;
  const x = q.x ?? 0;
  const y = q.y ?? 0;
  const z = q.z ?? 0;
  const w = q.w ?? 1;
  const siny_cosp = 2 * (w * z + x * y);
  const cosy_cosp = 1 - 2 * (y * y + z * z);
  return Math.atan2(siny_cosp, cosy_cosp);
}

function quatNorm(q) {
  const x = q.x ?? 0;
  const y = q.y ?? 0;
  const z = q.z ?? 0;
  const w = q.w ?? 0;
  return Math.hypot(x, y, z, w);
}

function quatNormalize(q) {
  const n = quatNorm(q);
  if (n < 1e-12) return { x: 0, y: 0, z: 0, w: 1 };
  return { x: (q.x ?? 0) / n, y: (q.y ?? 0) / n, z: (q.z ?? 0) / n, w: (q.w ?? 0) / n };
}

function quatMul(a, b) {
  const ax = a.x ?? 0;
  const ay = a.y ?? 0;
  const az = a.z ?? 0;
  const aw = a.w ?? 0;
  const bx = b.x ?? 0;
  const by = b.y ?? 0;
  const bz = b.z ?? 0;
  const bw = b.w ?? 0;
  return quatNormalize({
    x: aw * bx + ax * bw + ay * bz - az * by,
    y: aw * by - ax * bz + ay * bw + az * bx,
    z: aw * bz + ax * by - ay * bx + az * bw,
    w: aw * bw - ax * bx - ay * by - az * bz,
  });
}

function quatRotateVec(q, v) {
  const vx = v.x ?? 0;
  const vy = v.y ?? 0;
  const vz = v.z ?? 0;
  const qx = q.x ?? 0;
  const qy = q.y ?? 0;
  const qz = q.z ?? 0;
  const qw = q.w ?? 0;

  const tx = 2 * (qy * vz - qz * vy);
  const ty = 2 * (qz * vx - qx * vz);
  const tz = 2 * (qx * vy - qy * vx);

  return {
    x: vx + qw * tx + qy * tz - qz * ty,
    y: vy + qw * ty + qz * tx - qx * tz,
    z: vz + qw * tz + qx * ty - qy * tx,
  };
}

function tfEdgeKey(parent, child) {
  return `${parent}>${child}`;
}

function composeMapToBaseFromEdges() {
  // BFS parent->child from OccupancyGrid map frame to BASE_FRAME.
  // Each edge stores transform of child in parent coordinates: p_parent = R*p_child + t.
  if (!state.tfEdges || state.tfEdges.size === 0) return null;

  const mapRoot = normalizeRosFrame(state.mapFrameId) || "map";

  const adj = new Map();
  for (const k of state.tfEdges.keys()) {
    const [parent, child] = k.split(">");
    if (!adj.has(parent)) adj.set(parent, []);
    adj.get(parent).push(child);
  }

  const qI = { x: 0, y: 0, z: 0, w: 1 };
  const queue = [{ frame: mapRoot, q: qI, t: { x: 0, y: 0, z: 0 } }];
  const visited = new Set([mapRoot]);

  while (queue.length) {
    const cur = queue.shift();
    if (cur.frame === BASE_FRAME) {
      return { x: cur.t.x, y: cur.t.y, yaw: yawFromQuat(cur.q) };
    }
    const outs = adj.get(cur.frame) || [];
    for (const child of outs) {
      if (visited.has(child)) continue;
      const edge = state.tfEdges.get(tfEdgeKey(cur.frame, child));
      if (!edge) continue;

      const rt = quatRotateVec(cur.q, edge.t);
      const tNext = {
        x: cur.t.x + rt.x,
        y: cur.t.y + rt.y,
        z: cur.t.z + rt.z,
      };
      const qNext = quatMul(cur.q, edge.q);
      visited.add(child);
      queue.push({ frame: child, q: qNext, t: tNext });
    }
  }

  return null;
}

function applyTfComposedPose() {
  const pose = composeMapToBaseFromEdges();
  if (!pose) return false;
  state.poseSource = "tf";
  state.pose = pose;
  state.lastPoseAtMs = Date.now();
  state.poseEver = true;
  setPoseStatus("POSE: tf");
  scheduleRedraw(false);
  return true;
}

function onTfMessage(msg) {
  const xs = msg?.transforms;
  if (!xs || !xs.length) return;
  for (const tr of xs) {
    const parent = normalizeRosFrame(tr?.header?.frame_id);
    const child = normalizeRosFrame(tr?.child_frame_id);
    const t = tr?.transform?.translation;
    const r = tr?.transform?.rotation;
    if (!parent || !child || !t || !r) continue;
    state.tfEdges.set(tfEdgeKey(parent, child), {
      t: { x: t.x ?? 0, y: t.y ?? 0, z: t.z ?? 0 },
      q: quatNormalize({ x: r.x ?? 0, y: r.y ?? 0, z: r.z ?? 0, w: r.w ?? 1 }),
    });
  }

  applyTfComposedPose();
}

function safeUnsubscribe(topic) {
  if (!topic) return;
  try {
    topic.unsubscribe();
  } catch {}
}

function stopMapWatch() {
  if (state.mapWatchTimer) {
    clearInterval(state.mapWatchTimer);
    state.mapWatchTimer = null;
  }
}

function startMapWatch() {
  stopMapWatch();
  state.mapWatchTimer = setInterval(() => {
    if (!state.connected) return;
    if (state.mapMsg) return;
    setMapStatus("MAP: not available");
  }, 1500);
}

function stopPoseWatch() {
  if (state.poseWatchTimer) {
    clearInterval(state.poseWatchTimer);
    state.poseWatchTimer = null;
  }
}

function stopPoseFallbackTimer() {
  if (state.poseFallbackTimer) {
    clearTimeout(state.poseFallbackTimer);
    state.poseFallbackTimer = null;
  }
}

function unsubscribeTf() {
  safeUnsubscribe(state.tfSub);
  safeUnsubscribe(state.tfStaticSub);
  state.tfSub = null;
  state.tfStaticSub = null;
  state.tfEdges.clear();
}

function subscribeTf(ros) {
  unsubscribeTf();
  state.tfSub = new ROSLIB.Topic({
    ros,
    name: "/tf",
    messageType: "tf2_msgs/TFMessage",
    queue_length: 1,
  });
  state.tfSub.subscribe(onTfMessage);
  state.tfStaticSub = new ROSLIB.Topic({
    ros,
    name: "/tf_static",
    messageType: "tf2_msgs/TFMessage",
    queue_length: 1,
  });
  state.tfStaticSub.subscribe(onTfMessage);
}

function startPoseFallbacks(ros) {
  stopPoseFallbackTimer();
  state.poseFallbackTimer = setTimeout(() => {
    if (!state.connected) return;
    if (state.poseSource === "tf") return;

    // If TF didn't produce a map pose, fall back to AMCL topic (may be low-rate / latched).
    if (!state.amclSub) {
      state.amclSub = new ROSLIB.Topic({
        ros,
        name: "/amcl_pose",
        messageType: "geometry_msgs/PoseWithCovarianceStamped",
        queue_length: 1,
      });
      state.amclSub.subscribe(onAmclPose);
    }

    // Last resort: odom (map alignment not guaranteed unless frames coincide).
    if (!state.odomSub) {
      state.odomSub = new ROSLIB.Topic({
        ros,
        name: "/odom",
        messageType: "nav_msgs/Odometry",
        queue_length: 1,
      });
      state.odomSub.subscribe(onOdomPose);
    }
  }, 2000);
}

function startPoseWatch() {
  stopPoseWatch();
  state.poseWatchTimer = setInterval(() => {
    if (!state.connected) return;
    if (!state.mapMsg) return;
    if (!state.poseEver) {
      setPoseStatus("POSE: waiting");
      return;
    }
    // AMCL can legitimately publish `/amcl_pose` very slowly (e.g. ~0.5Hz depending on config).
    // Once we have a pose, keep showing it unless ROS disconnects or user reconnects.
    if (state.poseSource === "amcl" || state.poseSource === "tf") {
      setPoseStatus(state.poseSource === "tf" ? "POSE: tf" : "POSE: amcl");
      return;
    }
    const ageMs = Date.now() - (state.lastPoseAtMs || 0);
    // `/odom` is typically high-rate; if it goes quiet for a long time, surface it.
    if (ageMs < 15000) return;
    setPoseStatus("POSE: not available");
    state.pose = null;
    scheduleRedraw(true);
  }, 1500);
}

function worldToMapPx(msg, x, y) {
  const info = msg.info;
  const res = info.resolution;
  const ox = info.origin.position.x;
  const oy = info.origin.position.y;
  const yaw = yawFromQuat(info.origin.orientation);
  const c = Math.cos(-yaw);
  const s = Math.sin(-yaw);
  const dx = x - ox;
  const dy = y - oy;
  const rx = c * dx - s * dy;
  const ry = s * dx + c * dy;
  // Continuous cell coords (grid x, grid y) in the same sense as nav_msgs row index:
  // row 0 is the ROS "lower" row (map_server stores image row j at height - j - 1).
  const mx = rx / res;
  const my = ry / res;
  const px = mx;
  // Canvas row 0 = top; ROS row 0 is bottom of the world grid → flip Y for display.
  const py = info.height - 1 - my;
  return { px, py };
}

/** Unit direction in map-canvas (px, py) space for map-frame yaw; matches worldToMapPx + raster Y flip. */
function worldYawToHeadingPx(msg, x, y, yaw) {
  const eps = 0.025;
  const c = Math.cos(yaw);
  const s = Math.sin(yaw);
  const p0 = worldToMapPx(msg, x, y);
  const p1 = worldToMapPx(msg, x + eps * c, y + eps * s);
  let hx = (p1.px - p0.px) / eps;
  let hy = (p1.py - p0.py) / eps;
  const n = Math.hypot(hx, hy) || 1;
  hx /= n;
  hy /= n;
  return { hx, hy };
}

function buildMapRaster(msg) {
  const w = msg.info.width;
  const h = msg.info.height;
  const c = document.createElement("canvas");
  c.width = w;
  c.height = h;
  const ctx = c.getContext("2d");
  if (!ctx) return null;
  const img = ctx.createImageData(w, h);
  const data = msg.data;
  let p = 0;
  // Match map_server / nav2_map_io: occupancy row 0 is "bottom" of the world grid;
  // PGM row j is stored at index (height - 1 - j). Canvas row 0 is top → flip when copying.
  for (let y = 0; y < h; y += 1) {
    for (let x = 0; x < w; x += 1) {
      const i = (h - 1 - y) * w + x;
      const v = data[i];
      let g = 220;
      if (v === -1) g = 190;
      else if (v >= 65) g = 0;
      else if (v === 0) g = 255;
      else g = Math.max(0, Math.min(255, 255 - v));
      img.data[p] = g;
      img.data[p + 1] = g;
      img.data[p + 2] = g;
      img.data[p + 3] = 255;
      p += 4;
    }
  }
  ctx.putImageData(img, 0, 0);
  return { canvas: c, ctx, w, h };
}

function ensureMapRaster() {
  if (!state.mapMsg) return;
  const msg = state.mapMsg;
  const w = msg.info.width;
  const h = msg.info.height;
  if (!w || !h) return;
  const stamp = msg?.header?.stamp;
  const fp = `${stamp?.sec ?? 0}:${stamp?.nanosec ?? 0}:${w}x${h}`;
  if (state.mapRaster && state.mapRaster.w === w && state.mapRaster.h === h && fp === state.mapRasterFingerprint) return;
  state.mapRasterFingerprint = fp;
  state.mapRaster = buildMapRaster(msg);
  scheduleRedraw(true);
}

function drawFrame() {
  state.raf = null;
  const canvas = el("mapCanvas");
  if (!canvas || !state.mapRaster || !state.mapMsg) return;

  const { w, h } = state.mapRaster;
  const rect = canvas.getBoundingClientRect();
  const targetW = Math.max(1, Math.floor(rect.width));
  const targetH = Math.max(1, Math.floor((targetW * h) / w));
  if (canvas.width !== targetW || canvas.height !== targetH) {
    canvas.width = targetW;
    canvas.height = targetH;
  }
  const view = {
    dw: canvas.width,
    dh: canvas.height,
    dx: 0,
    dy: 0,
    scale: canvas.width / w,
  };
  state.view = view;

  const ctx = canvas.getContext("2d");
  if (!ctx) return;

  ctx.imageSmoothingEnabled = true;
  ctx.clearRect(0, 0, canvas.width, canvas.height);

  ctx.save();
  ctx.translate(view.dw / 2, view.dh / 2);
  ctx.rotate(MAP_VIEW_ROT_RAD);
  ctx.scale(MAP_VIEW_FLIP_X, MAP_VIEW_FLIP_Y);
  ctx.translate(-view.dw / 2, -view.dh / 2);

  ctx.drawImage(state.mapRaster.canvas, 0, 0, w, h, view.dx, view.dy, view.dw, view.dh);

  if (!state.pose) {
    ctx.restore();
    return;
  }
  const { px, py } = worldToMapPx(state.mapMsg, state.pose.x, state.pose.y);
  const sx = view.dx + px * view.scale;
  const sy = view.dy + py * view.scale;

  const s = Math.sqrt(view.scale);
  // Make heading obvious: long isosceles triangle (apex angle controlled below).
  const len = Math.max(14, Math.min(26, 22 * s));
  const apexDeg = 35;
  const halfW = len * Math.tan((apexDeg * Math.PI) / 180 / 2);

  const yaw = Number(state.pose.yaw) || 0;
  const { hx, hy } = worldYawToHeadingPx(state.mapMsg, state.pose.x, state.pose.y, yaw);
  const px1 = sx + hx * len;
  const py1 = sy + hy * len;
  const lx = -hy;
  const ly = hx;
  const pLeft = { x: sx + lx * halfW, y: sy + ly * halfW };
  const pRight = { x: sx - lx * halfW, y: sy - ly * halfW };

  ctx.fillStyle = PINK;
  ctx.strokeStyle = "rgba(44, 38, 32, 0.35)";
  ctx.lineWidth = 1;
  ctx.beginPath();
  ctx.moveTo(px1, py1);
  ctx.lineTo(pLeft.x, pLeft.y);
  ctx.lineTo(pRight.x, pRight.y);
  ctx.closePath();
  ctx.fill();
  ctx.stroke();
  ctx.restore();
}

function scheduleRedraw(force) {
  if (force) {
    if (state.raf) cancelAnimationFrame(state.raf);
    state.raf = null;
    drawFrame();
    return;
  }
  if (state.raf) return;
  state.raf = requestAnimationFrame(drawFrame);
}

function onResize() {
  scheduleRedraw(true);
}

function onMapMessage(msg) {
  state.mapMsg = msg;
  const fid = normalizeRosFrame(msg?.header?.frame_id);
  if (fid) state.mapFrameId = fid;
  const w = msg?.info?.width ?? 0;
  const h = msg?.info?.height ?? 0;
  const r = msg?.info?.resolution ?? 0;
  setMapStatus(`MAP: ${w}x${h} @ ${Number(r).toFixed(3)} m/px`);
  ensureMapRaster();
  applyTfComposedPose();
}

function unsubscribeMap() {
  safeUnsubscribe(state.mapSub);
  state.mapSub = null;
}

function subscribeMap(ros) {
  unsubscribeMap();
  state.mapMsg = null;
  state.mapFrameId = "map";
  state.mapRaster = null;
  state.mapRasterFingerprint = "";
  setMapStatus("MAP: waiting");
  state.mapSub = new ROSLIB.Topic({
    ros,
    name: "/map",
    messageType: "nav_msgs/OccupancyGrid",
    queue_length: 1,
  });
  state.mapSub.subscribe(onMapMessage);
}

function onAmclPose(msg) {
  if (state.poseSource === "tf") return;
  const p = msg?.pose?.pose?.position;
  const q = msg?.pose?.pose?.orientation;
  if (!p) return;
  state.poseSource = "amcl";
  state.pose = { x: p.x, y: p.y, yaw: yawFromQuat(q) };
  state.lastPoseAtMs = Date.now();
  state.poseEver = true;
  setPoseStatus("POSE: amcl");
  scheduleRedraw(false);
}

function onOdomPose(msg) {
  if (state.poseSource === "tf" || state.poseSource === "amcl") return;
  const p = msg?.pose?.pose?.position;
  const q = msg?.pose?.pose?.orientation;
  if (!p) return;
  state.poseSource = "odom";
  state.pose = { x: p.x, y: p.y, yaw: yawFromQuat(q) };
  state.lastPoseAtMs = Date.now();
  state.poseEver = true;
  setPoseStatus("POSE: odom");
  scheduleRedraw(false);
}

function unsubscribePose() {
  stopPoseFallbackTimer();
  safeUnsubscribe(state.amclSub);
  safeUnsubscribe(state.odomSub);
  unsubscribeTf();
  state.amclSub = null;
  state.odomSub = null;
  state.pose = null;
  state.poseSource = "none";
  state.lastPoseAtMs = 0;
  state.poseEver = false;
}

function subscribePose(ros) {
  unsubscribePose();
  setPoseStatus("POSE: waiting");

  subscribeTf(ros);
  startPoseFallbacks(ros);
}

function resetMapUiDisconnected() {
  stopMapWatch();
  stopPoseWatch();
  stopPoseFallbackTimer();
  unsubscribeMap();
  unsubscribePose();
  state.mapMsg = null;
  state.mapFrameId = "map";
  state.mapRaster = null;
  state.mapRasterFingerprint = "";
  state.pose = null;
  state.poseSource = "none";
  state.lastPoseAtMs = 0;
  state.poseEver = false;
  setMapStatus("MAP: waiting");
  setPoseStatus("POSE: waiting");
  const canvas = el("mapCanvas");
  if (canvas) {
    const ctx = canvas.getContext("2d");
    if (ctx) ctx.clearRect(0, 0, canvas.width, canvas.height);
  }
  if (state.resizeObserver) {
    try {
      state.resizeObserver.disconnect();
    } catch {}
    state.resizeObserver = null;
    const c = el("mapCanvas");
    if (c) {
      state.resizeObserver = new ResizeObserver(() => onResize());
      state.resizeObserver.observe(c);
    }
  }
}

function stopRobot() {
  state.pressed.clear();
  publishTwist(0, 0);
}

function publishTwist(lin, ang) {
  if (!state.cmdVel) return;
  const msg = new ROSLIB.Message({
    linear: { x: lin, y: 0.0, z: 0.0 },
    angular: { x: 0.0, y: 0.0, z: ang },
  });
  state.cmdVel.publish(msg);
}

function computeTwist() {
  const k = state.settings.keys;
  const pressed = state.pressed;
  let lin = 0;
  let ang = 0;

  if (pressed.has(k.forward)) lin += 1;
  if (pressed.has(k.back)) lin -= 1;

  // left/right as strafing isn't supported; map to angular
  if (pressed.has(k.left)) ang += 1;
  if (pressed.has(k.right)) ang -= 1;

  if (pressed.has(k.rotLeft)) ang += 1;
  if (pressed.has(k.rotRight)) ang -= 1;

  lin *= state.settings.maxLinear;
  ang *= state.settings.maxAngular;
  return { lin, ang };
}

function startPublisherLoop() {
  stopPublisherLoop();
  const periodMs = Math.floor(1000 / state.settings.pubHz);
  state.timer = setInterval(() => {
    if (!state.connected) return;
    if (state.driveMode !== DRIVE_MODE_DRIVE) return;
    const { lin, ang } = computeTwist();
    publishTwist(lin, ang);
  }, periodMs);
}

function stopPublisherLoop() {
  if (state.timer) {
    clearInterval(state.timer);
    state.timer = null;
  }
}

function hookMjpegStream() {
  const img = el("mjpegImg");
  img.onload = () => {
    const ov = el("videoOverlay");
    if (ov) ov.style.display = "none";
    setPill("camStatus", "CAM: streaming", "ok");
  };
  img.onerror = () => {
    setPill("camStatus", "CAM: error", "err");
    const ov = el("videoOverlay");
    if (ov) {
      ov.style.display = "flex";
      ov.textContent = "Failed to load /stream.mjpg";
    }
  };
  // cache bust when user changes URL
  const url = state.settings.streamUrl || "/stream.mjpg";
  img.src = url + (url.includes("?") ? "&" : "?") + "t=" + Date.now();
}

function connect() {
  pullSettingsFromUI();
  saveSettings(state.settings);
  hookMjpegStream();

  if (state.ros) {
    try { state.ros.close(); } catch {}
    state.ros = null;
  }

  setPill("wsStatus", "WS: connecting…", "neutral");
  // Camera is HTTP MJPEG; WS connect shouldn't affect it.

  const ros = new ROSLIB.Ros({ url: state.settings.wsUrl });
  state.ros = ros;

  ros.on("connection", () => {
    state.connected = true;
    state.driveMode = DRIVE_MODE_DRIVE;
    setDriveModeText(state.driveMode);
    setPill("wsStatus", "WS: connected", "ok");
    state.cmdVel = new ROSLIB.Topic({
      ros,
      name: state.settings.cmdVelTopic,
      messageType: "geometry_msgs/Twist",
      queue_size: 1,
    });
    state.driveModePub = new ROSLIB.Topic({
      ros,
      name: DRIVE_MODE_TOPIC,
      messageType: "std_msgs/String",
      queue_size: 1,
    });
    publishDriveMode(DRIVE_MODE_DRIVE);
    subscribeMap(ros);
    subscribePose(ros);
    startMapWatch();
    startPoseWatch();
    startPublisherLoop();
  });

  ros.on("close", () => {
    state.connected = false;
    state.driveModePub = null;
    setPill("wsStatus", "WS: disconnected", "err");
    // MJPEG is HTTP-only; do not reset cam pill here (would flicker on every reconnect).
    resetMapUiDisconnected();
    stopPublisherLoop();
    stopRobot();
  });

  ros.on("error", () => {
    state.connected = false;
    state.driveModePub = null;
    setPill("wsStatus", "WS: error", "err");
    resetMapUiDisconnected();
    stopPublisherLoop();
    stopRobot();
  });
}

function handleKeyDown(ev) {
  if (ev.repeat) return;
  const k = ev.key.toLowerCase();
  if (k === " " || ev.code === "Space") {
    ev.preventDefault();
    stopRobot();
    return;
  }
  state.pressed.add(k);
}

function handleKeyUp(ev) {
  const k = ev.key.toLowerCase();
  state.pressed.delete(k);
}

function bindKeyCapture(inputEl) {
  inputEl.addEventListener("keydown", (ev) => {
    ev.preventDefault();
    const k = ev.code === "Space" ? " " : ev.key;
    inputEl.value = keyToLabel(normalizeKey(k).toLowerCase());
  });
}

function init() {
  applySettingsToUI();
  hookMjpegStream();
  setMapStatus("MAP: waiting");
  setPoseStatus("POSE: waiting");
  setDriveModeText(state.driveMode);

  const mapCanvas = el("mapCanvas");
  if (mapCanvas) {
    window.addEventListener("resize", onResize);
    if ("ResizeObserver" in window) {
      if (state.resizeObserver) {
        try { state.resizeObserver.disconnect(); } catch {}
      }
      state.resizeObserver = new ResizeObserver(() => onResize());
      state.resizeObserver.observe(mapCanvas);
    }
  }

  el("connectBtn").addEventListener("click", connect);
  el("saveBtn").addEventListener("click", () => {
    pullSettingsFromUI();
    saveSettings(state.settings);
    startPublisherLoop();
    hookMjpegStream();
  });
  el("resetBtn").addEventListener("click", () => {
    state.settings = structuredClone(DEFAULTS);
    saveSettings(state.settings);
    applySettingsToUI();
    startPublisherLoop();
    hookMjpegStream();
  });
  el("estopBtn").addEventListener("click", stopRobot);
  el("driveModeBtn").addEventListener("click", () => {
    if (!state.connected) return;
    stopRobot();
    publishDriveMode(DRIVE_MODE_DRIVE);
  });
  el("manualModeBtn").addEventListener("click", () => {
    if (!state.connected) return;
    stopRobot();
    publishDriveMode(DRIVE_MODE_MANUAL);
  });

  bindKeyCapture(el("keyForward"));
  bindKeyCapture(el("keyBack"));
  bindKeyCapture(el("keyLeft"));
  bindKeyCapture(el("keyRight"));
  bindKeyCapture(el("keyRotLeft"));
  bindKeyCapture(el("keyRotRight"));

  window.addEventListener("keydown", handleKeyDown);
  window.addEventListener("keyup", handleKeyUp);
  window.addEventListener("blur", stopRobot);
  document.addEventListener("visibilitychange", () => {
    if (document.hidden) stopRobot();
  });
}

init();

