import * as T from "./vendor/three.module.js";
import { OrbitControls } from "./vendor/OrbitControls.js";
import { x30 } from "./urdf_x30.js";

const $ = (id) => document.getElementById(id),
  text = (id, value) => ($(id).textContent = value ?? "—");
const fmt = (v, n = 1, s = "") => (Number.isFinite(v) ? v.toFixed(n) + s : "—");
let timer;
function toast(msg) {
  text("toast", msg);
  $("toast").hidden = false;
  clearTimeout(timer);
  timer = setTimeout(() => ($("toast").hidden = true), 4500);
}
T.Object3D.DEFAULT_UP.set(0, 0, 1);
const scene = new T.Scene(),
  camera = new T.PerspectiveCamera(48, 1, 0.025, 450);
camera.up.set(0, 0, 1);
camera.position.set(8, -12, 8);
const stage = $("stage"),
  renderer = new T.WebGLRenderer({ antialias: true, alpha: true });
renderer.setPixelRatio(Math.min(1.6, devicePixelRatio));
stage.append(renderer.domElement);
new ResizeObserver(() => {
  camera.aspect = stage.clientWidth / stage.clientHeight;
  camera.updateProjectionMatrix();
  renderer.setSize(stage.clientWidth, stage.clientHeight);
}).observe(stage);
const controls = new OrbitControls(camera, renderer.domElement);
controls.target.z = 0.7;
controls.enableDamping = true;
controls.maxDistance = 220;
controls.minDistance = 0.65;
controls.maxPolarAngle = Math.PI * 0.499;
const sun = new T.DirectionalLight(0xffffff, 2.4);
sun.position.set(5, -5, 10);
const grid = new T.GridHelper(120, 120, 0x517383, 0x253b4b);
grid.rotation.x = Math.PI / 2;
grid.position.z = -0.02;
scene.add(grid, sun, new T.HemisphereLight(0xe0f4ff, 0x9aaabd, 2));
const group = (parent = scene) => {
  const g = new T.Group();
  parent.add(g);
  return g;
};
const dog = group(),
  airLayer = group(),
  air = group(airLayer),
  targets = group();
let animateJoints = () => {};
x30(dog)
  .then((fn) => {
    animateJoints = fn;
    fn();
    stage.dataset.urdf = "ready";
  })
  .catch((e) => toast("模型加载失败 " + e));
function mesh(parent, geometry, color, lit = false) {
  const obj = new T.Mesh(
    geometry,
    lit ? new T.MeshStandardMaterial({ color }) : new T.MeshBasicMaterial({ color }),
  );
  parent.add(obj);
  return obj;
}
mesh(air, new T.BoxGeometry(0.31, 0.23, 0.14), 0xff9521, true);
for (const s of [-1, 1]) {
  const arm = mesh(air, new T.BoxGeometry(0.78, 0.045, 0.045), 0xa0b4c2, true);
  arm.rotation.z = (s * Math.PI) / 4;
  for (const x of [-1, 1]) {
    const ring = mesh(air, new T.TorusGeometry(0.17, 0.014, 8, 36), x > 0 ? 0x0af5b8 : 0xffae33);
    ring.position.set(x * 0.27, s * 0.27, 0.06);
    mesh(air, new T.BoxGeometry(0.31, 0.025, 0.012), 0xe3e5e6).position.copy(ring.position);
  }
}
air.add(new T.ArrowHelper(new T.Vector3(1, 0, 0), new T.Vector3(), 1.15, 0xff9624, 0.24, 0.14));
const foot = mesh(airLayer, new T.TorusGeometry(0.25, 0.012, 8, 32), 0xff9624);
for (const k of [0, 1])
  mesh(foot, new T.BoxGeometry(0.68, 0.018, 0.01), 0xff9624).rotation.z = (k * Math.PI) / 2;
const plumb = mesh(airLayer, new T.BoxGeometry(0.012, 0.012, 1), 0xff9624);
function buffer(color, kind) {
  const geometry = new T.BufferGeometry();
  const attr = new T.BufferAttribute(new Float32Array(50000 * 3), 3).setUsage(T.DynamicDrawUsage);
  geometry.setAttribute("position", attr);
  geometry.setDrawRange(0, 0);
  const mat = new T.LineBasicMaterial({ color, transparent: true, opacity: kind === "curtain" ? 0.25 : 1 });
  const obj =
    kind === "cloud"
      ? new T.Points(geometry, new T.PointsMaterial({ color, size: 2, sizeAttenuation: false }))
      : kind === "curtain"
        ? new T.LineSegments(geometry, mat)
        : new T.Line(geometry, mat);
  obj.frustumCulled = false;
  scene.add(obj);
  obj.commit = (n) => {
    geometry.setDrawRange(0, n);
    attr.clearUpdateRanges();
    if (n) attr.addUpdateRange(0, n * 3);
    attr.needsUpdate = true;
  };
  obj.cloud = (view, start, n, scale = 0.002) => {
    for (let i = 0; i < n * 3; i++) attr.array[i] = view.getInt16(start + i * 2, true) * scale;
    obj.commit(n);
  };
  obj.path = (pts) => {
    let n = 0;
    for (const p of pts || []) {
      attr.setXYZ(n++, ...p);
      if (kind === "curtain") attr.setXYZ(n++, p[0], p[1], 0);
    }
    obj.commit(n);
  };
  return obj;
}
const blue = 0x2ed2ff,
  gold = 0xff9624;
const dc = buffer(blue, "cloud"),
  uc = buffer(gold, "cloud"),
  dt = buffer(blue),
  ut = buffer(gold),
  curtain = buffer(gold, "curtain");
const trail = group();
trail.add(dt, ut, curtain);
for (const [label, obj, color] of [
  ["X30 机身", dog, "#aebdcd"],
  ["P450 机身", airLayer, "#ffbf72"],
  ["地面点云", dc, "#2ed2ff"],
  ["空中点云", uc, "#ff9624"],
  ["运动轨迹", trail, "#a690ff"],
  ["融合目标", targets, "#50e6bf"],
  ["坐标网格", grid, "#607589"],
]) {
  const row = document.createElement("label");
  row.innerHTML = '<span style="color:' + color + '">◆</span>' + label + '<input type="checkbox" checked>';
  row.lastChild.onchange = (e) => (obj.visible = e.target.checked);
  $("layers").append(row);
}
$("size").oninput = (e) => {
  dc.material.size = uc.material.size = Number(e.target.value);
  text("sizeOut", fmt(dc.material.size, 1, " px"));
};
const roles = {
  CO_OBSERVED: ["共视", "#2ee59d"],
  VEHICLE_ONLY: ["地面", "#2ea8ff"],
  UAV_BLIND_SPOT: ["空中补盲", "#ff922b"],
};
const pool = [],
  edges = new T.EdgesGeometry(new T.BoxGeometry());
function boxes(rows) {
  text("count", rows.length);
  let list = "";
  for (let i = 0; i < Math.max(rows.length, pool.length); i++) {
    if (!pool[i]) {
      const box = new T.LineSegments(edges, new T.LineBasicMaterial());
      targets.add(box);
      const tag = document.createElement("span");
      $("labels").append(tag);
      pool.push({ box, tag });
    }
    const { box, tag } = pool[i],
      row = rows[i];
    box.visible = !!row;
    if (!row) continue;
    const [x, y, z, w, d, h, yaw] = row.box_world;
    box.position.set(x, y, z);
    box.scale.set(w, d, h);
    box.rotation.z = yaw;
    const [name, color] = roles[row.role] || ["单端", "#ffffff"];
    box.material.color.set(color);
    tag.style.color = color;
    const a =
      "#" +
      Number(row.id) +
      " · " +
      name +
      (row.predicted ? " 预测" : "") +
      " " +
      fmt(row.confidence * 100, 0, "%");
    const b = fmt(row.distance_m, 1, " m") + "　" + fmt(row.speed_mps, 1, " m/s");
    tag.innerText = a + "\n" + b;
    list +=
      '<p style="border-color:' +
      color +
      '"><strong style="font-size:12px;color:' +
      color +
      '">' +
      a +
      "</strong><br>" +
      b +
      "</p>";
  }
  $("list").innerHTML = list || "暂无检测";
}
let view = 0;
const views = [...$("views").children];
views.forEach(
  (btn, i) =>
    (btn.onclick = () => {
      view = i;
      views.forEach((b, j) => b.classList.toggle("on", i === j));
      controls.target.set(0, 0, 0.7);
      camera.position.set(
        ...[
          [8, -12, 8],
          [0, -0.001, 21],
          [-3, -3, 1.9],
          [-4, -4, 3],
        ][i],
      );
      if (i > 1) camera.position.add((i === 2 ? dog : air).position);
    }),
);
let frames = 0,
  last = performance.now(),
  rendered = 0,
  bytes = 0,
  rate = "—",
  rtt = "—";
const proj = new T.Vector3();
renderer.setAnimationLoop(() => {
  if (view >= 2) {
    const item = view === 2 ? dog : air;
    if (item.visible) {
      camera.position.add(proj.subVectors(item.position, controls.target));
      controls.target.copy(item.position);
    }
  }
  controls.update();
  renderer.render(scene, camera);
  for (const { box, tag } of pool) {
    proj.copy(box.position);
    proj.z += box.scale.z / 2 + 0.15;
    proj.project(camera);
    tag.hidden = !targets.visible || !box.visible || Math.abs(proj.z) > 1;
    tag.style.left = (proj.x + 1) * 50 + "%";
    tag.style.top = (1 - proj.y) * 50 + "%";
  }
  rendered++;
});
function pose(obj, p) {
  obj.visible = !!p;
  if (!p) return;
  obj.position.fromArray(p.xyz);
  obj.quaternion.fromArray(p.quat_xyzw).normalize();
}
const budgets = [
  [42000, 22000],
  [20000, 12000],
  [8000, 5000],
  [0, 0],
];
let dsActive = false,
  prevDsActive = false,
  lastRecErr = "",
  preferredSession = "",
  rpPlaying = true,
  rpSeeking = false,
  lastPipUrl = "",
  latestYoloBoxes = [];
const fmtTime = (s) => {
  const v = Math.max(0, Number(s) || 0),
    m = Math.floor(v / 60),
    r = (v % 60).toFixed(1);
  return String(m).padStart(2, "0") + ":" + r.padStart(4, "0");
};
function drawPipBoxes() {
  const img = $("pipImg"),
    cvs = $("pipBox");
  const nw = img.naturalWidth || 640,
    nh = img.naturalHeight || 480;
  cvs.width = nw;
  cvs.height = nh;
  const ctx = cvs.getContext("2d");
  ctx.clearRect(0, 0, nw, nh);
  ctx.lineWidth = 3;
  ctx.font = "bold 16px monospace";
  for (const b of latestYoloBoxes) {
    if (!Array.isArray(b) || b.length < 5) continue;
    const [x1, y1, x2, y2, sc] = b;
    ctx.strokeStyle = "#50e6bf";
    ctx.strokeRect(x1, y1, x2 - x1, y2 - y1);
    const lbl = "PERSON " + Math.round(sc * 100) + "%";
    ctx.fillStyle = "#081a1de0";
    ctx.fillRect(x1, Math.max(0, y1 - 22), ctx.measureText(lbl).width + 10, 22);
    ctx.fillStyle = "#50e6bf";
    ctx.fillText(lbl, x1 + 5, Math.max(16, y1 - 5));
  }
}
$("pipImg").onload = drawPipBoxes;
function refreshLocalDatasets() {
  send("list_local_datasets", { dir: $("pull_dir").value.trim() });
}
function renderReplayUI(m) {
  const s = m.console || {},
    isReplay = s.mode === "replay",
    rp = m.replay;
  $("replayBar").hidden = !isReplay || !rp;
  if (!isReplay || !rp) {
    $("rgbPip").hidden = true;
    return;
  }
  rpPlaying = Boolean(rp.playing);
  $("rp_play").textContent = rpPlaying ? "⏸ 暂停" : "▶ 播放";
  $("rp_seek").max = Math.max(0, (rp.total_frames || 1) - 1);
  if (!rpSeeking) $("rp_seek").value = rp.frame_idx || 0;
  text(
    "rp_time",
    fmtTime(rp.elapsed_s) +
      " / " +
      fmtTime(rp.duration_s) +
      " · 帧 " +
      ((rp.frame_idx || 0) + 1) +
      "/" +
      (rp.total_frames || 0),
  );
  if (!$("rp_speed").matches(":active")) $("rp_speed").value = String(rp.speed || 1);
  if (rp.rgb && rp.rgb.url) {
    $("rgbPip").hidden = false;
    latestYoloBoxes = rp.rgb.yolo_boxes_2d || [];
    text(
      "pipInfo",
      "YOLO " + latestYoloBoxes.length + " 框 · " + fmt(rp.rgb.yolo_infer_ms, 0, "ms"),
    );
    if (rp.rgb.url !== lastPipUrl) {
      lastPipUrl = rp.rgb.url;
      $("pipImg").src = rp.rgb.url;
    } else drawPipBoxes();
  } else {
    $("rgbPip").hidden = true;
  }
}
const savedPullDir = localStorage.getItem("ag_pull_dir");
if (savedPullDir) $("pull_dir").value = savedPullDir;
function refreshDatasets(preferId = "") {
  if (preferId) preferredSession = preferId;
  send("list_datasets", { host: $("host").value, user: $("user").value });
}
function renderDatasetPanel(m) {
  const dr = m.dataset_recorder || {},
    s = m.console || {};
  dsActive = Boolean(dr.active);
  const stMap = { idle: "空闲", arming: "同步握手中…", recording: "● 同步采集中", error: "异常" };
  text(
    "dsState",
    dr.state === "recording" && dr.handshake_ms
      ? "● 采集中 (" + fmt(dr.handshake_ms, 1, "ms") + ")"
      : stMap[dr.state] || "空闲",
  );
  $("dsState").className = dr.state === "recording" ? "rec" : dr.state === "error" ? "err" : "";
  $("ds_toggle").textContent = dsActive ? "停止双端采集" : "开始双端同步采集";
  $("ds_toggle").classList.toggle("danger", dsActive);
  $("ds_toggle").classList.toggle("primary", !dsActive);
  $("ds_tag").disabled = dsActive;
  $("ds_images").disabled = dsActive;
  const dRec = dr.dog || {},
    uRec = dr.uav || {};
  text(
    "dsDog",
    (dRec.frames ?? 0) +
      " 帧 · " +
      fmt((dRec.bytes ?? 0) / 1048576, 1, " MB") +
      (dRec.free_gb != null ? " (余 " + fmt(dRec.free_gb, 0, "G") + ")" : ""),
  );
  text(
    "dsUav",
    uRec.state === "offline"
      ? "未连接"
      : (uRec.frames ?? 0) +
          " 帧 · " +
          fmt((uRec.bytes ?? 0) / 1048576, 1, " MB") +
          (uRec.free_gb != null ? " (余 " + fmt(uRec.free_gb, 0, "G") + ")" : ""),
  );
  text("dsSessionHint", dr.error ? "⚠ " + dr.error : dr.session_id ? "最近会话: " + dr.session_id : "");
  if (dr.error && dr.state === "error" && lastRecErr !== dr.error) {
    lastRecErr = dr.error;
    toast(dr.error);
  } else if (!dr.error) lastRecErr = "";
  if (prevDsActive && !dsActive && dr.session_id) refreshDatasets(dr.session_id);
  prevDsActive = dsActive;
  const ps = s.pull_status || {};
  text("dsPullMsg", ps.message || "");
  $("ds_pull").disabled = ps.state === "running";
}
function ui(m) {
  const c = m.active_config,
    t = m.telemetry,
    s = m.console;
  if (!$("host").dataset.edited) $("host").value = s.x30_host;
  text("source", s.mode === "demo" ? "离线仿真" : s.mode === "replay" ? "数据集回放" : "实机 SSH");
  text("notice", m.dog_model_error || t.uav_config_error || (m.uav_state === "error" ? m.uav_message : "") || s.message);
  text("conn", s.mode === "demo" ? "DEMO" : s.mode === "replay" ? "REPLAY" : "LIVE");
  text("dogDist", fmt(m.dog_pose_world?.distance_m, 1, " m"));
  text("airDist", fmt(m.uav_pose_world?.distance_m, 1, " m"));
  text("reg", m.registration_state === "ANCHORED" ? "ANCHORED · 分离保持" : m.registration_state);
  $("reg").style.color =
    m.registration_state === "LOCKED"
      ? "#50e6bf"
      : m.registration_state === "ANCHORED"
        ? "#54d6ff"
        : "#ffba69";
  text(
    "res",
    "残差 " +
      fmt(m.alignment?.residual_cm, 1, " cm") +
      "　内点 " +
      fmt(m.alignment?.inlier_ratio * 100, 0, "%") +
      "　回环 " +
      (m.alignment?.opportunistic_updates ?? 0),
  );
  const mv = m.shared_map_voxels;
  $("mapRes").innerHTML =
    "<span>共享共图 (0.28m)</span><span>" +
    (mv ? "狗 " + mv.dog.toLocaleString() + " · 机 " + mv.uav.toLocaleString() : "—") +
    "</span>";
  text("dogState", m.dog_model_state);
  text("airState", [t.uav_config_state, t.uav_lidar_state].filter(Boolean).join(" · ") || "—");
  text("record", s.mode === "demo" ? "模拟录制 · " + m.sim_recorded_frames + " 帧" : "SSD 录制");
  for (const k of [
    "dog_detect_enabled",
    "uav_link_enabled",
    "uav_detect_enabled",
    "record_enabled",
    "anchor_frozen",
    "shared_map_enabled",
  ])
    $(k).checked = Boolean(c[k]);
  for (const [id, v] of Object.entries({
    model: c.dog_model + c.dog_grid,
    uav_lidar_model: c.uav_lidar_model,
    hz: c.stream_hz,
    dog_detect_hz: c.dog_detect_hz,
    dog_conf: c.dog_conf,
    uav_conf: c.uav_conf,
  })) {
    if (!$(id).matches(":active")) $(id).value = v;
  }
  text("dogVal", fmt(+$("dog_conf").value, 2));
  text("airVal", fmt(+$("uav_conf").value, 2));
  budgets.forEach(([d, u], i) =>
    $("budget").children[i].classList.toggle("on", c.dog_max_points === d && c.uav_max_points === u),
  );
  renderDatasetPanel(m);
  renderReplayUI(m);
  const rows = [
    ["01　本站 ↔ X30"],
    [
      "WebSocket / TCP 22",
      rtt +
        " / " +
        (s.win_to_x30_tcp_ms == null
          ? s.mode === "demo"
            ? "未连接"
            : "离线"
          : fmt(s.win_to_x30_tcp_ms, 1, " ms")),
    ],
    ["帧率 / 下行", rate],
    ["02　X30 主控"],
    [
      "雷达 / 定位 / 推理",
      fmt(t.dog_lidar_hz, 1, " Hz") +
        " · " +
        (t.pose_valid ? "VALID" : "LOST") +
        " · " +
        fmt(m.dog_infer_ms, 1, " ms"),
    ],
    ["电量 / 电压", fmt(t.battery_level, 0, "%") + " / " + fmt(t.battery_voltage, 1, " V")],
    ["CPU 负载 / 温度", fmt(t.cpu_load, 2) + " / " + fmt(t.cpu_temp_c, 1, " °C")],
    ["03　X30 ↔ P450　·　X30021369_5G"],
    [
      "TCP 22 / P45E",
      (t.uav_tcp_reachable == null ? "—" : t.uav_tcp_reachable ? "在线" : "离线") + " / " + m.uav_state,
    ],
    ["RTT / 重连", fmt(m.uav_rtt_ms, 1, " ms") + " / " + t.uav_reconnect_count],
    [
      "FAST-LIO / 时钟",
      (t.uav_odom_degenerated ? "退化" : t.uav_odom_valid ? "VALID" : "LOST") +
        " / " +
        (t.uav_clock_synced ? "同步" : "等待"),
    ],
    ["推理 / 帧龄", fmt(t.uav_infer_ms, 1, " ms") + " / " + fmt(t.uav_last_frame_age_s, 2, " s")],
    ["实际后端 / FPS", (t.uav_lidar_backend || "—") + " / " + fmt(t.uav_lidar_fps)],
  ];
  rows.forEach(([k, v], i) => {
    let el = $("diag").children[i];
    if (!el) {
      el = document.createElement(v === undefined ? "h4" : "div");
      if (v === undefined) el.textContent = k;
      else {
        el.className = "metric";
        el.innerHTML = "<span>" + k + "</span><span></span>";
      }
      $("diag").append(el);
    }
    if (v !== undefined) el.lastChild.textContent = v;
  });
}
let received = 0;
function update(data) {
  const v = new DataView(data);
  if (v.getUint32(0) !== 0x41475731) return;
  const n = v.getUint32(4, true),
    d = v.getUint32(8, true),
    u = v.getUint32(12, true);
  if (d > 50000 || u > 50000 || 16 + n + (d + u) * 6 !== data.byteLength) return;
  const m = JSON.parse(new TextDecoder().decode(new Uint8Array(data, 16, n)));
  received = performance.now();
  frames++;
  bytes += data.byteLength;
  const scale = m.coord_scale || 0.002;
  dc.cloud(v, 16 + n, d, scale);
  uc.cloud(v, 16 + n + d * 6, u, scale);
  text("points", (d + u).toLocaleString() + " PTS");
  dt.path(m.dog_trail);
  ut.path(m.uav_trail);
  curtain.path(m.uav_trail);
  pose(dog, m.dog_pose_world);
  pose(air, m.uav_pose_world);
  foot.visible = plumb.visible = air.visible;
  const { x, y, z } = air.position;
  foot.position.set(x, y, 0.03);
  plumb.position.set(x, y, z / 2);
  plumb.scale.z = Math.abs(z);
  animateJoints(m.dog_joint_states);
  boxes(m.fused_targets);
  ui(m);
}
let socket;
function send(cmd, params = {}) {
  if (socket?.readyState === 1) socket.send(JSON.stringify({ cmd, ...params }));
  else toast("服务未连接");
}
function connect() {
  socket = new WebSocket("ws://" + location.host + "/ws");
  socket.binaryType = "arraybuffer";
  socket.onclose = () => {
    text("conn", "断开");
    setTimeout(connect, 1500);
  };
  socket.onmessage = (e) => {
    if (typeof e.data !== "string") return update(e.data);
    const r = JSON.parse(e.data);
    if (r.type === "web_pong") rtt = fmt(performance.now() - r.client_ts, 1, " ms");
    else if (r.type === "error") toast(r.message);
    else if (r.cmd === "setup_ssh_key") toast("SSH 配对成功");
    else if (r.cmd === "sync_remote_scripts") toast("狗端全量模块已同步");
    else if (r.cmd === "sync_uav_scripts") toast("无人机机载模块已同步");
    else if (r.cmd === "list_datasets") {
      const sel = $("ds_sessions"),
        rows = r.sessions || [],
        keep = preferredSession || sel.value;
      preferredSession = "";
      sel.innerHTML = "";
      if (!rows.length) {
        const opt = document.createElement("option");
        opt.value = "";
        opt.textContent = "暂无远端采集会话";
        sel.append(opt);
      } else {
        for (const it of rows) {
          const opt = document.createElement("option");
          opt.value = it.session_id;
          opt.textContent =
            it.session_id +
            " (" +
            it.dog_frames +
            "/" +
            it.uav_frames +
            "帧 · " +
            fmt(it.total_mb, 1, "MB") +
            ")";
          if (it.session_id === keep) opt.selected = true;
          sel.append(opt);
        }
      }
    } else if (r.cmd === "list_local_datasets") {
      const sel = $("local_sessions"),
        rows = r.sessions || [],
        prev = sel.value;
      sel.innerHTML = "";
      if (!rows.length) {
        const opt = document.createElement("option");
        opt.value = "";
        opt.textContent = "本地暂无已拉取数据集";
        sel.append(opt);
      } else {
        for (const it of rows) {
          const opt = document.createElement("option");
          opt.value = it.path;
          opt.textContent =
            it.session_id +
            " (" +
            it.dog_frames +
            "帧 · " +
            fmt(it.duration_s, 1, "s") +
            (it.has_rgb ? " · RGB" : "") +
            ")";
          if (it.path === prev) opt.selected = true;
          sel.append(opt);
        }
      }
    } else if (r.cmd === "pick_local_dir") {
      if (r.path) {
        $("pull_dir").value = r.path;
        localStorage.setItem("ag_pull_dir", r.path);
        toast("已选择保存目录: " + r.path);
        refreshLocalDatasets();
      }
    } else if (r.cmd === "pull_dataset") {
      toast("开始拉取会话 " + r.session_id + " …");
    }
  };
  socket.onopen = () => {
    refreshDatasets();
    refreshLocalDatasets();
  };
}
connect();
setInterval(async () => {
  const now = performance.now(),
    dt = (now - last) / 1000;
  last = now;
  text("fps", fmt(rendered / dt, 0, " FPS"));
  rate = fmt(frames / dt, 1, " Hz") + " / " + fmt(bytes / dt / 1048576, 2, " MiB/s");
  rendered = frames = bytes = 0;
  text("clock", new Date().toLocaleTimeString("en-GB"));
  if (socket?.readyState === 1) send("web_ping", { client_ts: now });
  if (!received || now - received > 2200) {
    text("conn", "等待数据");
    text("source", "无实时帧");
    text("reg", "STALE");
    text("dogState", "—");
    text("airState", "—");
    boxes([]);
    for (const el of document.querySelectorAll(".metric span:last-child")) el.textContent = "—";
    stage.style.opacity = ".4";
    try {
      const s = await (await fetch("/api/status")).json();
      if (!$("host").dataset.edited) $("host").value = s.x30_host;
      text("notice", s.message || "等待数据");
    } catch {
      text("notice", "服务连接中断");
    }
  } else stage.style.opacity = "1";
}, 1000);
$("host").oninput = () => {
  $("host").dataset.edited = 1;
};
for (const id of ["live", "demo"])
  $(id).onclick = () =>
    send("switch_source_mode", {
      mode: id === "live" ? "ssh" : "demo",
      host: $("host").value,
      user: $("user").value,
    });
$("replay_btn").onclick = () =>
  send("switch_source_mode", {
    mode: "replay",
    host: $("host").value,
    user: $("user").value,
    replay_dir: $("local_sessions").value || $("pull_dir").value.trim(),
  });
$("sync").onclick = () => {
  toast("正在同步狗端全量脚本…");
  send("sync_remote_scripts", { host: $("host").value, user: $("user").value });
};
$("sync_uav").onclick = () => {
  toast("正在经狗端跳板同步无人机机载脚本…");
  send("sync_uav_scripts", { host: $("host").value, user: $("user").value });
};
$("pair").onclick = () => {
  $("ip").value = $("host").value;
  $("modal").showModal();
};
$("cancel").onclick = () => $("modal").close();
$("modal").onclose = () => {
  $("pass").value = "";
};
$("form").onsubmit = (e) => {
  e.preventDefault();
  $("host").value = $("ip").value;
  $("host").dataset.edited = 1;
  send("setup_ssh_key", { host: $("ip").value, user: $("user").value, password: $("pass").value });
  $("pass").value = "";
  $("modal").close();
  toast("正在验证 SSH…");
};
const dogCmd = (o) => send("set_dog_config", o),
  airCmd = (o) => send("set_uav_config", o);
$("dog_detect_enabled").onchange = (e) => dogCmd({ enabled: e.target.checked });
$("record_enabled").onchange = (e) => dogCmd({ record_enabled: e.target.checked });
$("anchor_frozen").onchange = (e) => send("set_anchor_lock", { frozen: e.target.checked });
$("shared_map_enabled").onchange = (e) => send("set_shared_map", { enabled: e.target.checked });
$("uav_detect_enabled").onchange = (e) => airCmd({ enabled: e.target.checked });
$("uav_link_enabled").onchange = (e) => airCmd({ link_enabled: e.target.checked });
$("model").onchange = (e) => dogCmd({ model: e.target.value.slice(0, -3), grid: e.target.value.slice(-3) });
$("uav_lidar_model").onchange = (e) => airCmd({ lidar_backend: e.target.value });
$("dog_conf").onchange = (e) => dogCmd({ conf: +e.target.value });
$("dog_detect_hz").onchange = (e) => dogCmd({ detect_hz: +e.target.value });
$("uav_conf").onchange = (e) => airCmd({ lidar_conf: +e.target.value });
$("hz").onchange = (e) => send("set_stream_budget", { stream_hz: +e.target.value });
budgets.forEach(
  ([d, u], i) =>
    ($("budget").children[i].onclick = () =>
      send("set_stream_budget", { dog_max_points: d, uav_max_points: u })),
);
for (const id of ["realign", "clear_trails", "clear_shared_map", "reconnect_uav"]) $(id).onclick = () => send(id);
$("coarse").onclick = () => {
  if (confirm("确认机头同向、无人机位于前方 1 m？强制快锁会覆盖当前配准。"))
    send("coarse", { x: 1, y: 0, yaw_deg: 0, force: true });
};
$("ds_toggle").onclick = () => {
  if (dsActive) {
    send("set_dataset_record", { active: false });
  } else {
    const tag = $("ds_tag").value.trim() || "capture";
    if (!/^[A-Za-z0-9][A-Za-z0-9_-]{0,39}$/.test(tag)) {
      toast("会话标签仅限字母、数字、下划线或短横线");
      return;
    }
    send("set_dataset_record", { active: true, tag, save_images: $("ds_images").checked });
  }
};
$("ds_refresh").onclick = () => refreshDatasets();
$("pull_dir").onchange = () => localStorage.setItem("ag_pull_dir", $("pull_dir").value.trim());
$("pick_dir").onclick = () => send("pick_local_dir", { initial_dir: $("pull_dir").value.trim() });
$("ds_pull").onclick = () => {
  const sid = $("ds_sessions").value;
  if (!sid) {
    toast("请先刷新并选择一个采集会话");
    return;
  }
  const dir = $("pull_dir").value.trim();
  if (dir) localStorage.setItem("ag_pull_dir", dir);
  send("pull_dataset", {
    host: $("host").value,
    user: $("user").value,
    session_id: sid,
    target_dir: dir,
    unpack_bin: $("unpack_bin").checked,
  });
};
$("local_refresh").onclick = () => refreshLocalDatasets();
$("play_local").onclick = () => {
  const dir = $("local_sessions").value || $("pull_dir").value.trim();
  if (!dir) {
    toast("请先扫描或选择本地会话目录");
    return;
  }
  send("switch_source_mode", { mode: "replay", host: $("host").value, user: $("user").value, replay_dir: dir });
};
$("rp_play").onclick = () => send("replay_control", { play: !rpPlaying });
$("rp_prev").onclick = () => send("replay_control", { step: -1 });
$("rp_next").onclick = () => send("replay_control", { step: 1 });
$("rp_speed").onchange = (e) => send("replay_control", { speed: +e.target.value });
$("rp_seek").onpointerdown = () => (rpSeeking = true);
$("rp_seek").oninput = (e) => send("replay_control", { seek: +e.target.value });
$("rp_seek").onchange = (e) => {
  rpSeeking = false;
  send("replay_control", { seek: +e.target.value });
};
