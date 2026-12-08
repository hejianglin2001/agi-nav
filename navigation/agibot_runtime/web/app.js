const stateText = {0:"空闲",1:"启动中",2:"运行中",3:"暂停中",4:"已暂停",5:"恢复中",6:"取消中",7:"已取消",8:"失败",9:"成功"};
const typeText = {0:"空闲",1:"点对点",2:"高精度",3:"遥控",4:"相对移动",5:"路径规划"};
const slamText = {0:"取消建图",1:"正在建图",2:"建图已停止"};
let viewId = null;
let mapInfo = null;
let latest = null;
let zoom = 1;
let tool = "";
let draft = null;
let pinned = null;
let wasLive = false;
let currentSeen = null;

async function get(url) {
  const res = await fetch(url);
  const text = await res.text();
  let data = null;
  try { data = text ? JSON.parse(text) : null; } catch (_) {}
  if (!res.ok) {
    const errText = (data && data.error) ? String(data.error) : text;
    const err = new Error(errText || res.statusText);
    err.retry = !!(data && data.retry);
    err.busy = res.status === 503 || /gdk_busy|Broken promise|future_error/i.test(errText);
    throw err;
  }
  return data;
}
function isBusyErr(err) {
  return !!(err && (err.busy || err.retry || /gdk_busy|Broken promise|future_error/i.test(String(err.message || err))));
}
function stat(rows) {
  return rows.map(([k,v]) => `<div class="stat"><span>${k}</span><b>${v}</b></div>`).join("");
}
// 页面 y 轴朝下（place 里 top 用的是 height - gy），地图系 yaw 画到屏幕上必须取反，
// 否则位置对、转向反。只给渲染用，文字显示/输入框仍然用地图系原值。
function screenYaw(yaw) { return -yaw; }
function wrapDeg(rad) {
  let d = rad * 180 / Math.PI;
  d = ((d + 180) % 360 + 360) % 360 - 180;
  return d;
}
function esc(s) {
  return String(s == null ? "" : s).replace(/[&<>"]/g, c => ({
    "&": "&amp;", "<": "&lt;", ">": "&gt;", "\"": "&quot;",
  }[c]));
}
function aim(node, yaw) {
  node.style.transform = "translate(-50%, -50%) rotate(" + screenYaw(yaw) + "rad)";
}
function viewPixel(x, y) {
  const gx = (x - mapInfo.origin_x) / mapInfo.resolution;
  const gy = (y - mapInfo.origin_y) / mapInfo.resolution;
  return {left: gx / mapInfo.width, top: (mapInfo.height - gy) / mapInfo.height};
}
function place(el, x, y) {
  const pix = viewPixel(x, y);
  el.style.left = (pix.left * 100) + "%";
  el.style.top = (pix.top * 100) + "%";
}
function onMap(pose) {
  if (!pose || !pose.ok || !mapInfo) return false;
  const gx = (pose.x - mapInfo.origin_x) / mapInfo.resolution;
  const gy = (pose.y - mapInfo.origin_y) / mapInfo.resolution;
  return gx >= 0 && gy >= 0 && gx <= mapInfo.width && gy <= mapInfo.height;
}
function hdMode() {
  // 是不是切到了高精度模式。只看开关，不看有没有图——建第一张图时还没有 hd.ok，
  // 这时候如果拿 hd.ok 判断，建图按钮会退回普通那套，等于白切。
  return !!(navMode.precision);
}
function hdOn() {
  // 高精度模式：底图、点、位姿全换 HD 那套（tagloc），跟普通地图不是一套坐标。
  return !!(navMode.precision && latest && latest.hd && latest.hd.ok);
}
function locGood() {
  // 跟平板一致：有置信度且落在当前图上，就当定位可用。不要用本地 md 的 loc_state 取值。
  // 高精度模式的定位是标靶那套，普通 loc 字段不代表它，别拿来判断。
  if (hdOn()) return !!(latest.hd.pose && latest.hd.pose.ok);
  return !!(latest && latest.loc && latest.loc.ok && latest.loc.confidence > 0 && onMap(latest.pose));
}
function shownSource(pose) {
  if (!pose) return "没有";
  if (pose.frame === "mapping") return pose.source === "curr" ? "建图中（栅格真值）" : "建图中（里程计）";
  // 定位真值和"里程计+标定"都会标成 frame=map，必须按 source 分开写，
  // 否则面板上永远是一句"地图系（已标定）"，出问题时根本看不出现在画的是哪一套。
  if (pose.source === "curr") return "定位真值（地图系）";
  if (pose.source === "drift") return "⚠ 定位漂移（车没动位置却在变）· 钉住上次位置，请重定位";
  if (pose.source === "curr-lost") return "⚠ 定位丢失 · 需要重定位（停在最后位置）";
  if (pose.frame === "map" && pose.source === "odom") return "里程计推算（地图系）";
  if (pose.source === "track") return "遥控推算（保存后里程计未续上）";
  if (pose.source === "odom") return (latest && latest.loc && Number(latest.loc.confidence) > 0) ? "里程计（未定位）" : "里程计（还没定上）";
  if (pose.source === "gdk") return "当前位姿接口";
  if (pose.source === "held") return "建图结束位置（还没动/还没定上）";
  if (pose.held) return "建图结束位置";
  return "里程计";
}
let mapSlam = null;
function mappingMotion(pose) {
  // 后端已统一给地图系（frame=map/odom 都是底图米制），网页不再自己取反。
  // 也不要再做"原地转就冻住 xy"那套补偿：定位位姿本身是连续的，
  // 冻 900ms 再瞬移只会让图标看着飘。历史问题（镜像取反、duan 位姿）都在后端修掉了。
  mapSlam = latest ? latest.slam_state : null;
  return pose;
}
function shownPose() {
  if (!latest || !mapInfo) return null;
  if (hdOn()) {
    const hdPose = latest.hd.pose;
    if (!hdPose || !hdPose.ok) return null;
    return {pose: hdPose, kind: "loc"};
  }
  if (!latest.pose || !latest.pose.ok) return null;
  if (latest.current_map && viewId && viewId !== latest.current_map.id && latest.slam_state !== 1) return null;
  return {pose: latest.pose, kind: locGood() ? "loc" : "live"};
}
// 关掉本地推算：建图取反后推算极易和里程计对着拉。图标只跟后端位姿。
let teleopPredict = null;
function useTeleopPredict() { return false; }
function bumpTeleopPredict(_cmd) { teleopPredict = null; }
function clearTeleopPredict() { teleopPredict = null; }
function drawMarkers() {
  const layer = document.getElementById("layer");
  if (!layer || !mapInfo) return;
  layer.replaceChildren();
  for (const point of (mapInfo.points || [])) {
    const node = document.createElement("div");
    node.className = "point";
    const label = (point.name || "").trim();
    node.title = label ? (label + " · 点 " + point.id) : ("点 " + point.id);
    node.innerHTML = "<b></b>" + (label ? `<em>${esc(label)}</em>` : "");
    place(node, point.x, point.y);
    if (typeof point.yaw === "number") aim(node, point.yaw);
    layer.appendChild(node);
  }
  if (draft && tool) {
    const node = document.createElement("div");
    node.className = "robot";
    node.title = "待确认";
    node.innerHTML = "<i></i>";
    node.firstChild.style.background = "#f0c14a";
    // 草稿和车标都是地图系米制，直接画；不要再做任何取反。
    const dpos = (draft.frame === "map") ? mapToPage(draft.x, draft.y) : draft;
    place(node, dpos.x, dpos.y);
    aim(node, draft.yaw);
    layer.appendChild(node);
  }
  const shown = shownPose();
  if (shown) {
    const node = document.createElement("div");
    node.className = "robot";
    node.title = shown.kind === "loc" ? "定位位姿" : (shown.kind === "live" ? "建图中的位姿" : "建图结束位置，还没定位");
    node.innerHTML = "<i></i>";
    if (shown.kind !== "loc") node.firstChild.style.background = "#7eb6ff";
    // 只放 mappingMotion 返回的地图系坐标（恒等），再取反就和底盘方向对着走。
    const motion = mappingMotion(shown.pose);
    place(node, motion.x, motion.y);
    if (typeof motion.yaw === "number") aim(node, motion.yaw);
    layer.appendChild(node);
  }
  drawScan();
}
function imagePixel(x, y, w, h) {
  const pix = viewPixel(x, y);
  return {u: pix.left * w, v: pix.top * h};
}
function drawScan() {
  const layer = document.getElementById("layer");
  const img = document.getElementById("mapimg");
  if (!layer || !img || !mapInfo || tool !== "reloc" || !draft) return;
  const pts = latest && latest.cloud && latest.cloud.points;
  if (!pts || !pts.length) return;
  let canvas = document.getElementById("scan");
  if (!canvas) {
    canvas = document.createElement("canvas");
    canvas.id = "scan";
    canvas.style.cssText = "position:absolute;inset:0;width:100%;height:100%;pointer-events:none;";
    layer.appendChild(canvas);
  }
  const w = img.clientWidth, h = img.clientHeight;
  if (!w || !h) return;
  canvas.width = w;
  canvas.height = h;
  const ctx = canvas.getContext("2d");
  ctx.clearRect(0, 0, w, h);
  ctx.fillStyle = "rgba(220, 70, 30, 0.9)";
  // 点云是**本地栅格下标**，原点在下标正中（普通和高精度同一套协议，两边
  // channels 都给 width/height；实测普通 /slam/2D_cloud 是 base_link + 800x800）。
  //
  // 两个坑，都实测过（2026-10-30，车 yaw=+94°，用「点云压在地图障碍格上的比例」打分）：
  //   1) 拿「点云质心」当原点 → 质心随环境变，每次偏的量都不一样
  //   2) 用 screenYaw(yaw) 旋转 → 画布经 imagePixel 是**地图系**，不是屏幕系。
  //      y 已经在 dy 里翻过一次，再翻角度等于整体镜像：实测 yaw +94° 必须拖到
  //      -94° 才重合，正是这个原因。四选一实测：翻 y 且转 +yaw 压障碍 72.5%，
  //      其余三种只有 23%~31%。
  // 所以：dy 翻一次（下标行 → base_link y），角度用 draft.yaw 原值，不要再取反。
  const cl = latest.cloud || {};
  const res = Number(cl.res) || Number(mapInfo.resolution) || 0.05;
  const gw = Number(cl.grid_w), gh = Number(cl.grid_h);
  if (!(gw > 0 && gh > 0)) return;
  const cx = gw / 2, cy = gh / 2;
  const yaw = Number(draft.yaw) || 0, c = Math.cos(yaw), s = Math.sin(yaw);
  // 黄栅格和车标同一套地图系（点云本身带方位，别为了对齐去拖）。
  const hang = (draft.frame === "map") ? mapToPage(draft.x, draft.y) : draft;
  const seen = new Set();
  // 一个点云格在画面上占多大：按两边分辨率之比缩放。
  // 以前直接用一个地图像素，两边分辨率不同时点云块的大小就会不对。
  const mapRes = Number(mapInfo.resolution) || res;
  const cellW = (res / mapRes) * (w / mapInfo.width);
  const cellH = (res / mapRes) * (h / mapInfo.height);
  for (const pair of pts) {
    const dx = (pair[0] - cx) * res;
    const dy = (cy - pair[1]) * res;
    const x = hang.x + c * dx - s * dy;
    const y = hang.y + s * dx + c * dy;
    const key = Math.round(pair[0]) + "," + Math.round(pair[1]);
    if (seen.has(key)) continue;
    seen.add(key);
    const p = imagePixel(x, y, w, h);
    if (p.u < -2 || p.v < -2 || p.u > w + 2 || p.v > h + 2) continue;
    ctx.fillRect(p.u, p.v, cellW, cellH);
  }
}
function shiftDraft(du, dv) {
  if (!draft || !mapInfo) return;
  const width = Number(mapInfo.width), height = Number(mapInfo.height), res = Number(mapInfo.resolution);
  if (!width || !height || !res || !Number.isFinite(draft.x) || !Number.isFinite(draft.y)) {
    draft = seedDraft();
    if (!width || !height || !res) return;
  }
  // 画面 / 底图草稿都按屏幕拖动增量走（与旧版一致）。
  draft.x += du * width * res;
  draft.y -= dv * height * res;
}
// 普通点位和高精度点位是两套坐标（id 会重复但位置完全不同），按模式只显示对应那套。
let navMode = { precision: false, hd_points: [] };
let pointsKey = "";
// 正在改名/调角度的那一个点。轮询重画时靠它留在编辑态，别把输入框刷掉。
let pointEdit = null;
function pointBits(p, hd) {
  const yaw = typeof p.yaw === "number" ? wrapDeg(p.yaw) : 0;
  const label = p.name || (hd ? "高精度点 " + p.id : "点 " + p.id);
  if (pointEdit && pointEdit.hd === hd && String(pointEdit.id) === String(p.id)) {
    return `<li class="editing">` +
      `<input data-edit-name type="text" maxlength="32" value="${esc(pointEdit.name)}">` +
      `<input data-edit-yaw type="range" min="-180" max="180" step="0.1" value="${pointEdit.deg}">` +
      `<b data-edit-deg>${Number(pointEdit.deg).toFixed(1)}°</b>` +
      `<button type="button" data-edit-save="1">保存</button>` +
      `<button type="button" data-edit-cancel="1">取消</button></li>`;
  }
  const go = hd
    ? `<button type="button" data-hd="${p.id}">去这里</button>`
    : (p.type === 0 ? `<button type="button" data-goto="${p.id}">去这里</button>` : "<span>充电点</span>");
  const del = hd
    ? `<button type="button" class="del" data-hd-del="${p.id}">删除</button>`
    : `<button type="button" class="del" data-del="${p.id}">删除</button>`;
  return `<li><span>${esc(label)}</span><span>${p.x.toFixed(3)}, ${p.y.toFixed(3)}  ${yaw.toFixed(0)}°</span>` +
    `${go}<button type="button" data-edit="${p.id}" data-edit-hd="${hd ? 1 : 0}">改</button>${del}</li>`;
}
function paintPoints() {
  const box = document.getElementById("points");
  // 编辑中不要跟着轮询重画，否则拖角度滑杆会被刷掉。
  if (pointEdit && pointsKey === "edit|" + pointEdit.hd + "|" + pointEdit.id) return;
  const hd = navMode.hd_points || [];
  // 高精度模式只列高精度点：普通点位是另一套坐标系（图 179 的米 vs HD 图 25 的米），
  // 混在一起列出来既没法点也没法看，而且会让人以为「普通点还能用」。
  // 打点已经按模式分流（op=point 带 hd 标记），不会写错地方，所以不需要再靠它兜底。
  const editing = pointEdit ? ("|e" + (pointEdit.hd ? "h" : "n") + pointEdit.id) : "";
  if (hdMode()) {
    const key = "hd|" + hd.map(p => p.id + "," + (p.name || "") + "," + p.x + "," + p.y + "," + p.yaw).join(";") + editing;
    if (key === pointsKey) return;
    pointsKey = pointEdit ? ("edit|" + pointEdit.hd + "|" + pointEdit.id) : key;
    const hdBits = hd.length
      ? hd.map(p => pointBits(p, true)).join("")
      : `<li><span>高精度地图里还没有点（平板上录了才会有）</span></li>`;
    box.className = "";
    box.innerHTML =
      `<p class="empty">高精度点 · 当前导航用这套（直线不避障）</p>` +
      `<ul class="points">${hdBits}</ul>`;
    return;
  }
  const twoDsrc = (mapInfo && mapInfo.points) || [];
  const key = "map|" + twoDsrc.map(p => p.id + "," + (p.name || "") + "," + p.x + "," + p.y + "," + p.yaw).join(";") + editing;
  if (key === pointsKey) return;
  pointsKey = pointEdit ? ("edit|" + pointEdit.hd + "|" + pointEdit.id) : key;
  const twoD = twoDsrc.length
    ? twoDsrc.map(p => pointBits(p, false)).join("")
    : `<li><span>普通地图没有引导点</span></li>`;
  box.className = "";
  box.innerHTML =
    `<p class="empty">普通点位 · 当前导航用这套（避障）</p>` +
    `<ul class="points">${twoD}</ul>`;
}
let prevPrecision = false;
function paintNavMode(m) {
  if (m) navMode = m;
  // 模式一变底图就整套换了，让下一次刷新重新取图（不能每次轮询都清，会一直重画）。
  if (prevPrecision !== !!navMode.precision) {
    prevPrecision = !!navMode.precision;
    viewId = null;
    currentSeen = null;
    hdStamp = "";
    // 切模式等于换了整套地图，删除模式选中的高精度图 id 就没意义了。
    // 留着会让「确认删除高精度图 N」挂在一张已经不可见的图上。
    mapDeleteMode = false;
    hdDelId = null;
  }
  document.getElementById("mode-normal").classList.toggle("on", !navMode.precision);
  document.getElementById("mode-precision").classList.toggle("on", !!navMode.precision);
  document.getElementById("hd-scan-row").hidden = !navMode.precision;
  const note = document.getElementById("mode-note");
  if (navMode.precision) {
    const n = (navMode.hd_points || []).length;
    let text = "当前：高精度导航（直线不避障，末端精确对位）· 底图和点位已换成高精度地图 · 高精度点 "
      + n + " 个";
    if (!latest || !latest.hd || !latest.hd.ok) text += " · 还没读到高精度地图";
    else if (!latest.hd.pose || !latest.hd.pose.ok) {
      text += " · 高精度定位没启动（车标不显示）：先在平板进一次高精度模式，定位起来这边会自动接上";
    }
    note.textContent = text;
  } else {
    note.textContent = "当前：普通导航（带避障，末端约 5cm）";
  }
  paintPoints();
}
async function scanHdPoints() {
  workNote("正在读取高精度点…");
  try {
    const out = await work({op: "hd_scan"});
    paintNavMode(out);
    const n = (out.hd_points || []).length;
    workNote(n ? ("读到 " + n + " 个高精度点") : "没读到高精度点：高精度地图里要先录点", !n);
  } catch (err) {
    workNote(err.message, true);
  }
}
async function showMap(id) {
  viewId = id;
  mapInfo = await get("/api/maps/" + id);
  const sheet = document.getElementById("sheet");
  sheet.innerHTML = '<img alt="地图" id="mapimg"><div class="layer" id="layer"></div>';
  const img = document.getElementById("mapimg");
  img.onload = () => { applyZoom(); drawMarkers(); };
  img.src = "/api/maps/" + id + ".png?t=" + Date.now();
  const name = mapInfo.name ? " " + mapInfo.name : "";
  document.getElementById("map-title").textContent = "地图 " + id + name;
  document.getElementById("map-meta").textContent = mapInfo.width + " × " + mapInfo.height;
  document.getElementById("resolution").textContent = "每格 " + Number(mapInfo.resolution).toFixed(2) + " m";
  paintPoints();
  document.querySelectorAll("#maps button").forEach(btn => {
    btn.classList.toggle("on", Number(btn.dataset.id) === id);
  });
  drawMarkers();
}
let hdStamp = "";
async function showHd() {
  const hd = latest.hd;
  // mapInfo 的形状跟普通地图一样，place/viewPixel/打点全部照旧，只是坐标系换成 HD 的。
  mapInfo = {
    id: hd.id, name: hd.name || "", width: hd.width, height: hd.height,
    resolution: hd.resolution, origin_x: hd.origin_x, origin_y: hd.origin_y,
    points: hd.points || [],
  };
  viewId = hd.id;
  let img = document.getElementById("mapimg");
  if (!img || !document.getElementById("layer")) {
    document.getElementById("sheet").innerHTML =
      '<img alt="高精度地图" id="mapimg"><div class="layer" id="layer"></div>';
    img = document.getElementById("mapimg");
    img.onload = () => { applyZoom(); drawMarkers(); };
    hdStamp = "";
  }
  const stamp = hd.id + ":" + hd.width + "x" + hd.height;
  if (stamp !== hdStamp) {
    hdStamp = stamp;
    img.src = "/api/hd.png?t=" + Date.now();
  }
  document.getElementById("map-title").textContent = "高精度地图 " + hd.id + (hd.name ? " " + hd.name : "");
  document.getElementById("map-meta").textContent = hd.width + " × " + hd.height;
  document.getElementById("resolution").textContent = "每格 " + Number(hd.resolution).toFixed(2) + " m";
  paintPoints();
  drawMarkers();
}
async function showHdMapping() {
  // 建图中不显示点云：平板也是这样（"建图的时候看不到栅格"）。
  // 2026-10-29 在机器人上做过对照实验：建图 + 开点云 → tagloc 几十秒内
  // 报 "IMU has received no data" 然后 Shutting Down，这次建图全丢；
  // 建图 + 不开点云 → 60 秒稳如泰山。所以这里只放提示，绝不请求 /api/hd_cloud.png。
  const hm = (latest && latest.hd_mapping) || {};
  mapInfo = {
    id: -1, name: "建图中", width: 240, height: 240,
    resolution: 0.05, origin_x: 0, origin_y: 0, points: [],
  };
  viewId = -1;
  let img = document.getElementById("mapimg");
  if (!img || !document.getElementById("layer")) {
    document.getElementById("sheet").innerHTML =
      '<img alt="建图中" id="mapimg"><div class="layer" id="layer"></div>';
    img = document.getElementById("mapimg");
    img.onload = () => { applyZoom(); drawMarkers(); };
    hdStamp = "";
  }
  document.getElementById("map-title").textContent = "高精度建图中";
  document.getElementById("map-meta").textContent =
    (hm.points ? "已录 " + hm.points + " 个高精度点" : "还没录高精度点") +
    (hm.can_save ? " · 可以保存了" : " · 录完点才能保存");
  document.getElementById("resolution").textContent =
    "建图中看不到图是正常的（跟平板一样）· 走一圈后点「录高精度点」再保存";
  drawMarkers();
}
let relocSeen = "";
async function refresh() {
  try {
    latest = await get("/api/state");
  } catch (err) {
    if (isBusyErr(err)) {
      // 启动中（GDK 初始化）：明确告诉人是"在启动"，别让人对着"正在连接"猜。
      const hint = document.getElementById("hint");
      if (hint && /starting/i.test(String(err.message || ""))) {
        hint.textContent = "导航正在启动（GDK 初始化，通常 2~8 秒）…";
      }
      return;
    }
    throw err;
  }
  const mark = latest.mapping_pose;
  // 建图中 tagloc 不输出位姿，hd.pose 可能是上一次的残留值；复用给下面的
  // 状态面板和 tracking 判断，别让建图中显示一个假的「当前位姿」。
  const hdMappingNow = !!(latest.hd_mapping && latest.hd_mapping.active);
  const live = hdOn() ? !!(latest.hd.pose && latest.hd.pose.ok) : (latest.pose && latest.pose.ok);
  const rows = [];
  if (hdOn()) {
    const hdPose = latest.hd.pose;
    if (hdMappingNow) {
      rows.push(["来源", "高精度建图中 · tagloc 不输出位姿"]);
      rows.push(["说明", "建图时看不到自己的位置是正常的，建完保存后重定位就有"]);
    } else {
      rows.push(["来源", "高精度定位（反光条标靶）"]);
      rows.push(["x y", Number(hdPose.x).toFixed(3) + ", " + Number(hdPose.y).toFixed(3)]);
      rows.push(["朝向", wrapDeg(hdPose.yaw).toFixed(2) + "°"]);
      rows.push(["坐标系", "高精度地图系 · target"]);
    }
  } else if (live) {
    const view = mappingMotion(latest.pose);
    rows.push(["来源", shownSource(latest.pose)]);
    rows.push(["x y", view.x.toFixed(3) + ", " + view.y.toFixed(3)]);
    rows.push(["朝向", wrapDeg(view.yaw).toFixed(2) + "°"]);
    // 坐标核对：三种状态分开写，避免"看着像地图系其实在画里程计"。
    const frame = latest.pose.frame;
    let frameText;
    if (frame === "mapping") {
      frameText = "建图中 · 栅格/地图系" + (latest.pose.source === "curr" ? "（真值）" : "（里程计取逆）");
    } else if (frame === "map") {
      // 全部是地图系：curr 是定位真值，odom 是同一套（固定逆变换），没有"标定"这回事了。
      frameText = latest.pose.source === "curr"
        ? "地图系 · 定位真值"
        : (latest.pose.stale ? "地图系 · 定位丢失（冻在最后位姿）" : "地图系 · 里程计推算");
    } else {
      frameText = "里程计系（未定位）";
    }
    rows.push(["坐标系", frameText]);
  } else {
    rows.push(["来源", "没有"]);
    rows.push(["说明", latest.pose && latest.pose.error ? latest.pose.error : "里程计没在发"]);
  }
  if (mark && mark.ok) {
    const myaw = typeof mark.yaw === "number" ? "  " + wrapDeg(mark.yaw).toFixed(1) + "°" : "";
    rows.push(["建图结束", mark.x.toFixed(3) + ", " + mark.y.toFixed(3) + myaw]);
  }
  const loc = latest.loc;
  const pose = stat(rows);
  // 高精度模式看的是 tagloc 那套：普通 loc 在高精度下永远是 False（普通 SLAM
  // 根本没有 odom），照它显示就一直是「还没读到定位」，明明平板已经定好了。
  const hdPose = (latest.hd && latest.hd.pose) || {};
  const hdReloc = (latest.hd && latest.hd.reloc) || {};
  const hdRelocOk = hdReloc.ok && hdReloc.result != null && Number(hdReloc.result) === 1;
  const hdRelocText = !hdReloc.ok || hdReloc.result == null
    ? ""
    : (hdRelocOk ? "重定位成功" : (hdReloc.reason || "重定位失败"));
  // 建图中 tagloc 不输出定位（get_curr_pose_hd 直接失败），但 hd.pose 可能还
  // 挂着上一次的残留值。拿它判「定位成功」就会在建图时反复弹窗——现场就是
  // 一建图就一直弹「定位成功」。所以建图中一律不算已定位。
  // 而且 tagloc 没重定位成功时也照常回位姿（值是原点附近的 0,0），所以还要看
  // hd.localized —— 只有「这一轮会话重定位应答成功过」才算真定上了。
  const tracking = hdOn()
    ? (!hdMappingNow && !!hdPose.ok && !!(latest.hd && latest.hd.localized))
    : !!(loc && loc.ok && loc.confidence > 0);
  const locName = !loc || !loc.ok ? "" : (tracking ? "定位有效" : "定位没续上");
  // 平板重定位应答：result=1 成功，result=0 失败（不要信本地 md）。
  // 高精度看 tagloc 那条应答，别混用普通那套（两条 topic 完全不同）。
  const rejected = hdOn()
    ? !!(hdReloc.ok && hdReloc.result != null && Number(hdReloc.result) === 0)
    : !!(latest.reloc && latest.reloc.ok && latest.reloc.result === 0);
  const reloc = tracking
    ? "定位有效"
    : (hdOn()
      ? hdRelocText
      : (latest.reloc && latest.reloc.ok && latest.reloc.result != null
        ? (rejected ? "重定位失败" : (Number(latest.reloc.result) === 1 ? "重定位成功" : (latest.reloc.reason || "重定位返回")))
        : ""));
  // 定位成功后丢掉建图系推算，避免和真里程计反着拉。
  if (tracking && latest.slam_state !== 1) clearTeleopPredict();
  // 「定位成功/失败」只在收到一条**新的**重定位应答时提示一次。
  // 以前是靠 tracking 从 false 变 true 来弹，但位姿本身会时有时无（建图、tagloc
  // 重启都会断），于是就反复弹。应答的 uuid 才是可靠的事件标识。
  {
    const rsp = hdOn() ? hdReloc : latest.reloc;
    if (rsp && rsp.result != null) {
      const key = String(rsp.uuid) + ":" + rsp.result;
      if (key !== relocSeen) {
        const first = relocSeen === "";
        relocSeen = key;
        // 页面刚打开时看到的历史应答不弹，否则每次刷新都跳一个窗。
        if (!first) {
          if (Number(rsp.result) === 1) logFeed("定位成功", "ok");
          else if (rejected) popup("定位失败：位姿和雷达对不上。把橙色点云拖到和墙重合再确认");
          else logFeed("定位返回：" + (rsp.reason || ("result " + rsp.result)), "err");
        }
      }
    }
  }
  if (reloc) {
    const waiting = document.getElementById("work-note").textContent.indexOf("已发出定位") === 0;
    if (waiting) workNote(reloc, !tracking);
    const draftWaiting = document.getElementById("draft-note").textContent.indexOf("已发出定位") === 0;
    if (draftWaiting) draftSay(reloc, !tracking);
  }
  document.getElementById("loc").innerHTML = hdOn()
    ? stat([
        // 建图中 tagloc 本来就不输出定位，别写成「还没重定位」误导人。
        // 没定上时明确说「需要重定位」——tagloc 这时也会回位姿（原点附近），
        // 光看位姿会让人以为已经定好了，实际开过去是按 (0,0) 走的。
        ["状态", hdMappingNow ? "建图中 · 不输出定位"
          : (tracking ? "高精度定位有效"
            : ((latest.hd && latest.hd.resume && latest.hd.resume.note)
              ? "还没重定位（" + latest.hd.resume.note + "）"
              : (hdPose.ok ? "还没重定位（位置是原点，不能用）" : (reloc || "还没重定位"))))],
        ["来源", "tagloc · 反光条标靶"],
        ["定位返回", hdRelocText || "—"],
        // 重启后定位能不能自动续上，就看这个。没基线只能手动点一次。
        ["重启续定位", hdMappingNow ? "—"
          : (latest.hd && latest.hd.baseline
            ? "有基线（启动后自动续一次）"
            : "无基线（重启后需手动重定位一次）")],
      ])
    : (loc.ok
      ? stat([["状态", locName], ["置信度", loc.confidence], ["定位返回", reloc || "—"],
              ["启动续定位", (latest.resume && latest.resume.note) || "—"]])
      : stat([["状态", reloc || "还没读到定位"],
              ["说明", (latest.resume && latest.resume.note)
                || (reloc ? "定位返回已到" : "取消建图后定位会停，重定位成功后才有状态")]]));
  document.getElementById("pose").innerHTML = pose;
  if (latest.nav_speed && latest.nav_speed.ok && document.activeElement !== document.getElementById("nav-speed")) {
    document.getElementById("nav-speed").value = Number(latest.nav_speed.vx);
    syncNavSpeedRead();
  }
  paintAvoid(latest.avoid);
  paintNavMode(latest.nav_mode);
  const taskRows = [
    ["状态", stateText[latest.task.state] || latest.task.state],
    ["类型", typeText[latest.task.type] || latest.task.type],
    ["SLAM", slamText[latest.slam_state] || latest.slam_state]
  ];
  const taskMsg = (latest.task.message || "").trim().split("\n").filter(Boolean)[0];
  if (taskMsg) {
    let reason = taskMsg;
    if (taskMsg.indexOf("goal occupied") >= 0) reason = "目标被占住了（障碍/膨胀区）";
    else if (taskMsg.indexOf("control sequence") >= 0) reason = "算不出控制轨迹（规划/避障）";
    taskRows.push(["原因", reason]);
  }
  document.getElementById("task").innerHTML = stat(taskRows);
  // 「已发出」后规划失败时，工作提示要改成失败原因，别一直显示开往中。
  if (taskMsg && (taskMsg.indexOf("control sequence") >= 0 || taskMsg.indexOf("goal occupied") >= 0)) {
    const note = document.getElementById("work-note").textContent || "";
    if (/已发出，开往|正在开往/.test(note)) {
      const tip = taskMsg.indexOf("goal occupied") >= 0
        ? "导航失败：目标在障碍/膨胀区上，换空地再打点"
        : "导航失败：算不出轨迹或不可达，挪开半米或重新打点";
      workNote(tip, true);
    }
  }
  if (latest.arrive && latest.arrive.note && Number(latest.arrive.at || 0) > 0) {
    const key = String(latest.arrive.at) + ":" + latest.arrive.note;
    if (refresh.arriveKey !== key) {
      refresh.arriveKey = key;
      workNote(latest.arrive.note);
    }
  }
  // 以网页 teleop.enabled 为准。退出手动不再 cancel，PNC 仍可能 type=3。
  const manual = isManual();
  paintMode(manual);
  document.getElementById("hint").textContent = (manual ? "手动遥控" : "监视")
    + (hdOn() ? " · 高精度图 " + latest.hd.id : " · 地图 " + latest.current_map.id);
  let maps = null;
  try {
    maps = await get("/api/maps");
    refresh.mapsCache = maps;
  } catch (err) {
    if (!isBusyErr(err)) throw err;
    maps = refresh.mapsCache;
  }
  const box = document.getElementById("maps");
  if (hdMode()) {
    // 高精度地图存在 /data/dlb/dlb.db 的 hd_maps 表里，跟普通 maps 是两张表，列表要单独拉。
    // 端侧没接口，切/删都是改库 + 重启 tagloc（会断十几秒定位），所以点之前必须问一句。
    const hdMaps = (latest.hd_maps && latest.hd_maps.maps) || [];
    const html = hdMaps.length
      ? hdMaps.map(m => `<button data-hd-id="${m.id}" type="button">`
          + `${m.current ? "当前 " : ""}高精度图 ${m.id}</button>`).join("")
      : `<span class="empty">高精度地图列表还没读到</span>`;
    if (box.dataset.html !== html) {
      box.dataset.html = html;
      box.innerHTML = html;
    }
  } else if (maps && maps.maps) {
    const html = maps.maps.map(m => `<button data-id="${m.id}" type="button">${m.current ? "当前 " : ""}图 ${m.id}</button>`).join("");
    if (box.dataset.html !== html) {
      box.dataset.html = html;
      box.innerHTML = html;
    }
  }
  document.getElementById("map-del-mode").hidden = document.getElementById("maps").hidden;
  if (latest.hd_mapping && latest.hd_mapping.active) {
    // 建图中还没有底图，只画 tagloc 的实时点云。
    wasLive = false;
    await showHdMapping();
  } else if (hdOn()) {
    wasLive = false;
    await showHd();
  } else if (latest.slam_state === 1) {
    wasLive = true;
    await showLive();
  } else if (latest.current_map && (viewId == null || wasLive || currentSeen !== latest.current_map.id)) {
    wasLive = false;
    currentSeen = latest.current_map.id;
    await showMap(latest.current_map.id);
  } else drawMarkers();
  const switching = document.getElementById("switch-map");
  const delBtn = document.getElementById("map-delete");
  const row = document.getElementById("switch-row");
  if (hdMode()) {
    // 高精度模式下普通地图那一套（切换/删除）都不适用，别让人误点。
    // 这里用 hdMode() 而不是 hdOn()：建第一张图（还没有 hd.ok）时也得走这套，
    // 否则「开始建图」会掉回普通 2D SLAM，就是之前"还是原模式"的根因。
    row.hidden = true;
    switching.hidden = true;
    // 删高精度图：必须在删图模式下选中列表里的某张图，才出「确认删除」。
    // 以前这里无条件 hidden = true，而 refresh 每 80ms 调一次 paintMap，
    // 选中图后按钮刚显示就被这一行藏回去 —— 表现就是「高精度图删不掉」。
    if (mapDeleteMode && hdDelId != null) {
      const hdCur = ((latest.hd_maps && latest.hd_maps.maps) || [])
        .some(m => String(m.id) === String(hdDelId) && m.current);
      delBtn.hidden = false;
      delBtn.disabled = hdCur;
      delBtn.textContent = hdCur ? "当前图不能删" : "确认删除高精度图 " + hdDelId;
    } else {
      delBtn.hidden = true;
      delBtn.disabled = false;
    }
    document.getElementById("map-del-mode").textContent =
      mapDeleteMode ? "取消删除" : "删除高精度图";
    // 高精度建图的按钮状态：建图中才出「录高精度点」，录过点才让保存。
    const hm = latest.hd_mapping || {};
    document.getElementById("map-start").hidden = !!hm.active;
    document.getElementById("hd-record").hidden = !hm.active;
    document.getElementById("map-cancel").hidden = !hm.active;
    document.getElementById("map-save").hidden = !hm.can_save;
    const hdRun = latest.task && latest.task.type === 2 && latest.task.state >= 1 && latest.task.state <= 6;
    document.getElementById("nav-stop-row").hidden = !hdRun;
    return;
  }
  document.getElementById("map-start").hidden = false;
  document.getElementById("hd-record").hidden = true;
  const viewingOther = !!(latest.current_map && viewId != null && viewId !== latest.current_map.id);
  row.hidden = !latest.current_map || (viewId === latest.current_map.id && !mapDeleteMode);
  switching.hidden = !viewingOther;
  switching.disabled = false;
  switching.textContent = "切换为当前地图";
  delBtn.hidden = viewId == null || (latest.current_map && viewId === latest.current_map.id);
  delBtn.textContent = mapDeleteMode ? "确认删除图 " + viewId : "删除此图";
  document.getElementById("map-del-mode").textContent = mapDeleteMode ? "取消删除" : "删除地图";
  const mapping = latest.slam_state === 1;
  document.getElementById("map-save").hidden = !mapping;
  document.getElementById("map-cancel").hidden = !mapping;
  const navRun = latest.task && latest.task.type === 1 && latest.task.state >= 1 && latest.task.state <= 6;
  document.getElementById("nav-stop-row").hidden = !navRun;
}
document.getElementById("maps").onclick = (ev) => {
  const hdId = ev.target.dataset && ev.target.dataset.hdId;
  if (hdId) {
    // 删除模式下点图是「选中要删的」，别顺手切图（切图要重启 tagloc，很贵）。
    if (mapDeleteMode) {
      hdDelId = Number(hdId);
      const isCur = ((latest.hd_maps && latest.hd_maps.maps) || [])
        .some(m => String(m.id) === String(hdId) && m.current);
      const delBtn = document.getElementById("map-delete");
      const row = document.getElementById("switch-row");
      row.hidden = false;
      delBtn.hidden = false;
      delBtn.disabled = !!isCur;
      delBtn.textContent = isCur ? "当前图不能删" : "确认删除高精度图 " + hdId;
      workNote(isCur ? "这是当前正在用的高精度图，不能删" : "选中要删的高精度图 " + hdId + "，确认就点下面的按钮");
      return;
    }
    const isCur = ((latest.hd_maps && latest.hd_maps.maps) || [])
      .some(m => String(m.id) === String(hdId) && m.current);
    if (isCur) {
      workNote("已经是高精度图 " + hdId);
      return;
    }
    const ok = confirm(
      "切到高精度图 " + hdId + "？\n\n"
      + "切图要重启 tagloc，定位会断十几秒，起来后需要手动重定位一次。\n"
      + "车停稳、没在跑任务时再切。"
    );
    if (!ok) return;
    workNote("正在切到高精度图 " + hdId + "…（tagloc 重启中，别点别的）");
    work({op: "hd_map_switch", map_id: Number(hdId)})
      .then(() => {
        workNote("已切到高精度图 " + hdId + "，等定位自动恢复");
        logFeed("高精度图已切换，tagloc 已重启", "");
        refresh();
      })
      .catch(err => workNote(err.message, true));
    return;
  }
  const id = ev.target.dataset && ev.target.dataset.id;
  if (!id) return;
  showMap(Number(id)).then(() => {
    const delBtn = document.getElementById("map-delete");
    const row = document.getElementById("switch-row");
    const viewingOther = !!(latest && latest.current_map && viewId != null && viewId !== latest.current_map.id);
    if (mapDeleteMode && viewingOther) {
      row.hidden = false;
      delBtn.hidden = false;
      delBtn.textContent = "确认删除图 " + viewId;
    }
  }).catch(showError);
};
function showError(err) {
  // 轮询撞上 GDK 忙时不要刷屏。
  if (isBusyErr(err)) return;
  const msg = (err && err.message) ? err.message : String(err);
  const el = document.getElementById("work-note");
  if (el) {
    el.textContent = msg;
    el.className = "err";
  }
  // 控制台自重启 / 网络断一下时，别一直挂着默认的「正在连接」让人猜。
  const hint = document.getElementById("hint");
  if (hint && (/Failed to fetch|NetworkError|abort|fetch/i.test(msg) || msg === "Failed to fetch")) {
    hint.textContent = "控制台重连中（改速度/避障后会自重启几秒）…";
  }
  logFeed(msg, "err");
}
function note(text, bad) {
  const el = document.getElementById("teleop-note");
  el.textContent = text;
  el.className = bad ? "err" : "empty";
  if (bad) logFeed(text, "err");
}
function isManual() {
  if (latest && latest.teleop && typeof latest.teleop.enabled === "boolean") {
    return !!latest.teleop.enabled;
  }
  // 旧服务端兼容：只能看任务类型。
  const task = latest && latest.task;
  return !!(task && task.type === 3 && task.state >= 1 && task.state <= 6);
}
function paintMode(manual) {
  const mode = document.getElementById("mode");
  mode.classList.toggle("on", !!manual);
  mode.textContent = manual ? "退出手动" : "切手动";
  document.getElementById("drive").classList.toggle("show", !!manual);
}
let held = null;
let holdTimer = 0;
let lastHoldText = "";
let generation = 0;
function linSpeed() { return Number(document.getElementById("lin").value); }
function navSpeed() { return Number(document.getElementById("nav-speed").value); }
function syncNavSpeedRead() {
  document.getElementById("nav-read").innerHTML = navSpeed().toFixed(2) + "<small>m/s</small>";
}
let navSpeedTimer = null;
document.getElementById("nav-speed").oninput = () => {
  syncNavSpeedRead();
  clearTimeout(navSpeedTimer);
  // 600ms 不是 250ms：改速度要**重启导航**，拖滑块时每 250ms 一次会把导航
  // 反复杀掉重起，既卡又烦。等手停下来再提交一次。
  navSpeedTimer = setTimeout(() => {
    const started = Date.now();
    busyShow("正在应用导航限速", "修改配置…");
    work({op: "nav_speed", vx: navSpeed()})
      .then(async (data) => {
        const caps = data.caps || {};
        const v = navSpeed().toFixed(2) + " m/s";
        // 把横移/倒车也报出来：全向底盘只看前进速度会误判成"限住了"。
        const parts = [];
        if (caps.vx_max !== undefined) parts.push("前进 " + Number(caps.vx_max).toFixed(2));
        if (caps.vy_max !== undefined) parts.push("横移 " + Number(caps.vy_max).toFixed(2));
        const detail = parts.length ? "（" + parts.join(" · ") + " m/s）" : "";
        const n = (data.applied || []).length;
        // 接口现在是立刻返回的，重启在后台跑；等它结束再报"已生效"。
        if (data.restart && data.restart.background) {
          const res = await waitRestart(started);
          if (!res.ok) { workNote("限速已写入，但导航重启失败：" + (res.error || "未知"), true); return; }
        }
        if (data.warn) workNote(data.warn, true);
        else if (!n) workNote("限速已是 " + v + detail + "，无需改写");
        else if (data.restarted) workNote("导航限速已生效 " + v + detail + "（已重启导航）");
        else workNote("限速已写入 " + v + detail + "，重启导航后生效");
      })
      .catch(err => workNote(err.message, true))
      .finally(() => busyHide());
  }, 600);
};
function angSpeed() { return Number(document.getElementById("ang").value); }
function paintAvoid(avoid) {
  const note = document.getElementById("avoid-note");
  if (!avoid || !avoid.ok) {
    note.textContent = "当前：读不到底盘配置";
    return;
  }
  const body = avoid.body || {};
  const radius = Number(avoid.radius || 0);
  const sphere = Number(body.effective || 0);

  const slider = document.getElementById("inflate-radius");
  if (radius && document.activeElement !== slider) {
    slider.value = radius.toFixed(2);
    syncInflateRead();
  }
  // 真正决定"车能离墙多近"的是车体球和膨胀半径里更大的那个。
  const bits = [];
  if (sphere) bits.push("车体球 " + sphere.toFixed(2) + "m" + (body.measured ? "（实测）" : ""));
  if (radius) bits.push("膨胀 " + radius.toFixed(2) + "m");
  let head = "当前：" + (bits.join(" · ") || "—");
  if (sphere && radius) {
    const bind = Math.max(sphere, radius);
    head += " → 实际离墙约 " + bind.toFixed(2) + "m（由" +
      (radius >= sphere ? "膨胀" : "车体球") + "决定）";
  }
  note.textContent = head;

  // 3D 避障开关：开着 = 厂家原值。关掉后贴障不再等 5s，能直接过去。
  const sw = document.getElementById("avoid-3d");
  const three = avoid.three_d || {};
  const restart = avoid.restart || {};
  if (restart.busy) {
    // 重启在后台跑的时候刷新页面/重进也能看到真实进度，不用猜。
    note.textContent = "导航正在重启：" + (restart.stage || "…") +
      " " + Number(restart.elapsed || 0).toFixed(1) + "s";
  }
  if (three.files && three.files.length) {
    if (document.activeElement !== sw) sw.checked = !!three.enable_3d;
    sw.disabled = !!restart.busy;
  } else {
    // 拿不到文件就不许动开关，免得点了没反应还以为是好的
    sw.disabled = true;
  }
  // 二次微调开关：跟着服务端状态回填，别在用户拖动时抢焦点。
  const microSw = document.getElementById("micro-on");
  const micro = latest && latest.micro;
  if (micro && typeof micro.on === "boolean" && document.activeElement !== microSw) {
    microSw.checked = micro.on;
  }
}

function syncInflateRead() {
  const el = document.getElementById("inflate-radius");
  document.getElementById("inflate-read").innerHTML =
    Number(el.value).toFixed(2) + "<small>m</small>";
}
let inflateTimer = null;
document.getElementById("inflate-radius").oninput = () => {
  syncInflateRead();
  clearTimeout(inflateTimer);
  // 和速度滑块一样：手停下来再提交一次，避免拖动时反复杀掉导航。
  inflateTimer = setTimeout(() => {
    const started = Date.now();
    const radius = Number(document.getElementById("inflate-radius").value);
    busyShow("正在应用膨胀半径", "修改配置…");
    work({op: "avoid_tune", radius: radius})
      .then(async (data) => {
        paintAvoid(data);
        if (data.warning) { workNote(data.warning, true); return; }
        if (data.restart && data.restart.background) {
          const res = await waitRestart(started);
          if (!res.ok) { workNote("膨胀半径已写入，但导航重启失败：" + (res.error || "未知"), true); return; }
        }
        workNote("膨胀半径已生效 " + radius.toFixed(2) + " m（已重启导航）");
      })
      .catch(err => workNote(err.message, true))
      .finally(() => busyHide());
  }, 600);
};

// 膨胀系数滑块不恢复：g02 的 robot_node.yaml 没有那个键，拖了是空操作。

// 全屏遮罩：重启导航（可能再重启 nav_hmi）要 5~15s，这段时间页面会短暂失联。
// 光靠开关旁边的小圈容易被忽略，用户会以为没反应而重复点，所以给了明确的遮罩。
// step 里写"现在在等什么"，必要时连倒计时一起显示。
let busyTimer = null;
function busyShow(title, step) {
  const box = document.getElementById("busy");
  document.getElementById("busy-title").textContent = title || "正在应用…";
  document.getElementById("busy-step").textContent = step || "";
  box.hidden = false;
}
function busyStep(text) {
  if (document.getElementById("busy").hidden) return;
  document.getElementById("busy-step").textContent = text;
}
function busyHide() {
  document.getElementById("busy").hidden = true;
  if (busyTimer) {
    clearInterval(busyTimer);
    busyTimer = null;
  }
}

// 等导航重启结束。
// 以前这里是同步调用：/api/work 要等 sudo kill + launcher 拉起 + 探句柄（最长 25s）
// 才返回，这期间 :8877 的其它请求全排队，页面只能干等，看上去就是"正在重连"卡死。
// 现在接口立刻回，进度从 /api/state 的 avoid.restart 读，卡在哪一步都照实显示。
async function getStateQuick(ms) {
  const ctl = new AbortController();
  const timer = setTimeout(() => ctl.abort(), ms || 3000);
  try {
    const res = await fetch("/api/state", {signal: ctl.signal});
    const text = await res.text();
    if (!res.ok) throw new Error(text || res.statusText);
    return JSON.parse(text);
  } finally {
    clearTimeout(timer);
  }
}
async function waitRestart(started) {
  const deadline = Date.now() + 90000;
  let sawBusy = false;
  let sawDown = false;
  let lastResult = null;
  while (Date.now() < deadline) {
    const sec = ((Date.now() - started) / 1000).toFixed(1);
    let snap = null;
    try {
      latest = await getStateQuick(3000);
      snap = (latest.avoid || {}).restart || null;
      if (snap && snap.busy) sawBusy = true;
      if (snap && snap.result) lastResult = snap.result;
      // 厂家导航杀完后控制台会再 execv 一次；断线再回来才算真正结束。
      if (sawDown && snap && !snap.busy) {
        return lastResult || {ok: true};
      }
      // 后台重启已结束但还没开始自重启：继续等它断一下。
      if (sawBusy && snap && !snap.busy) {
        busyStep("控制台正在自重启… " + sec + "s");
        await new Promise(r => setTimeout(r, 500));
        continue;
      }
      busyStep(((snap && snap.stage) || "正在重启导航…") + " " + sec + "s");
    } catch (_) {
      sawDown = true;
      busyStep("控制台重连中… " + sec + "s");
    }
    await new Promise(r => setTimeout(r, 500));
  }
  return lastResult || {ok: false, error: "等导航重启超时（90s）"};
}

// 3D 避障开关。开着就是厂家原值；关掉贴障不再等 5s（collision_max_wait_time_ms），
// 代价是车会更贴近障碍。导航是单进程、没有热加载接口，改完必须重启（约 5s）。
document.getElementById("avoid-3d").onchange = async (event) => {
  const sw = event.target;
  const want = sw.checked;
  // 先按"用户还没确认"回滚，确认后再真正切换，避免界面和现场不一致。
  sw.checked = !want;
  const ok = await askMove(
    want
      ? "打开 3D 避障？\n\n车靠近障碍时会先停下等（最多 5s）再判断能不能过，更保险但容易卡住。\n\n要重启导航才生效（约 5s，会打断正在跑的任务）。"
      : "关闭 3D 避障？\n\n车贴到障碍前不再等 5s，能直接过去（实测普通模式卡在 1m 就是这个原因）。\n代价：车会更贴近障碍，靠人的眼力兜底。\n\n要重启导航才生效（约 5s，会打断正在跑的任务）。"
  );
  if (!ok) return;
  sw.checked = want;
  sw.disabled = true;
  document.getElementById("avoid-3d-spin").hidden = false;
  const started = Date.now();
  busyShow(want ? "正在打开 3D 避障" : "正在关闭 3D 避障", "修改配置…");
  try {
    const data = await work({op: "avoid_3d", on: want});
    paintAvoid(data);
    if (data.warning) {
      workNote(data.warning, true);
      return;
    }
    if (data.restart && data.restart.background) {
      // 真正的重启在后台跑，这里只负责把进度说清楚。
      const res = await waitRestart(started);
      if (!res.ok) {
        workNote("配置已改，但导航重启失败：" + (res.error || "未知"), true);
        logFeed("3D 避障重启失败（" + (res.error || "未知") + "）", "err");
        return;
      }
      const took = res.took ? res.took + "s" : ((Date.now() - started) / 1000).toFixed(1) + "s";
      workNote("3D 避障已" + (want ? "打开" : "关闭") + " · 导航已重启（" + took + "）" +
        (res.handle === "restarting" ? "，控制台在自重启，几秒后自动恢复" : ""));
      logFeed("导航已重启（" + took + "），3D 避障=" + (want ? "开" : "关"), "");
    } else if (data.note) {
      workNote(data.note);
    }
  } catch (err) {
    sw.checked = !want;
    workNote(err.message, true);
  } finally {
    busyHide();
    document.getElementById("avoid-3d-spin").hidden = true;
    sw.disabled = false;
  }
};
// 二次微调总开关。**不重启任何进程**：这只是我们代码里要不要抢底盘的分支，
// 拨完下一次到点就按新值走。关掉后能看清官方规划器自己的真实到点精度。
document.getElementById("micro-on").onchange = async (event) => {
  const sw = event.target;
  const want = sw.checked;
  sw.checked = !want;
  const ok = await askMove(
    want
      ? "打开二次微调？\n\n官方停在差几厘米的地方时，会自己抢底盘补到位并摆正航向。"
      : "关闭二次微调？\n\n到点差几厘米也不补，只记录实际误差。\n用来验收官方规划器的真实精度——车可能停在离目标几厘米到十几厘米的地方。\n\n**不需要重启**，下一趟导航就生效。"
  );
  if (!ok) return;
  sw.checked = want;
  try {
    const data = await work({op: "micro", on: want});
    workNote("二次微调已" + (want ? "打开" : "关闭") + "，立即生效");
    logFeed("二次微调=" + (want ? "开" : "关"), data.note || "");
  } catch (err) {
    sw.checked = !want;
    workNote(err.message, true);
  }
};
function paintSpeed() {
  document.getElementById("lin-read").innerHTML = linSpeed().toFixed(2) + "<small>m/s</small>";
  document.getElementById("ang-read").innerHTML = angSpeed().toFixed(2) + "<small>rad/s</small>";
  syncNavSpeedRead();
}
document.getElementById("lin").oninput = paintSpeed;
document.getElementById("ang").oninput = paintSpeed;
async function post(body, signal) {
  const res = await fetch("/api/teleop", {method:"POST", headers:{"Content-Type":"application/json"}, body:JSON.stringify(body), signal});
  const data = await res.json();
  if (!res.ok) throw new Error(data.error || res.statusText);
  return data;
}
// 方向键不要叠很多未完成的 twist，否则占满服务端锁，中途会像突然失灵。
let twistFlight = null;
let twistLatest = null;
function postTwist(cmd) {
  twistLatest = cmd;
  if (twistFlight) return twistFlight;
  twistFlight = (async () => {
    try {
      while (twistLatest) {
        const body = twistLatest;
        twistLatest = null;
        // 单帧卡住不能拖死整条链路：0.4s 没回来就放弃这一帧，立刻发下一帧，
        // 否则一次网络抖动就会让车停住等回应，看着就是"顿一下"。
        const ctl = new AbortController();
        const timer = setTimeout(() => ctl.abort(), 400);
        try {
          await post(body, ctl.signal);
        } catch (err) {
          if (err.name !== "AbortError") throw err;
        } finally {
          clearTimeout(timer);
        }
      }
    } finally {
      twistFlight = null;
    }
  })();
  return twistFlight;
}
function commandOf(node) {
  return {
    op: "twist",
    vx: Number(node.dataset.vx || 0) * linSpeed(),
    vy: Number(node.dataset.vy || 0) * linSpeed(),
    wz: Number(node.dataset.wz || 0) * angSpeed()
  };
}
function releaseHold() {
  if (!held) return;
  generation += 1;
  held.classList.remove("down");
  held = null;
  clearInterval(holdTimer);
  clearTeleopPredict();
  twistLatest = null;
  lastHoldText = "";
  note("已停车");
  post({op:"stop"}).catch(err => note(err.message, true));
}
document.getElementById("mode").onclick = () => {
  const leaving = document.getElementById("mode").classList.contains("on");
  const mode = document.getElementById("mode");
  mode.disabled = true;
  post({op: leaving ? "disable" : "enable"}).then((data) => {
    if (latest) latest.teleop = {enabled: !leaving, moving: false};
    paintMode(!leaving);
    if (leaving) {
      note((data && data.warn) ? data.warn : (data && data.chassis_released === false ? "已退出网页手动，底盘遥控还在释放" : "已退出手动"));
    } else {
      note("已切手动，按住方向键行驶");
    }
    return refresh();
  }).catch(err => note(err.message, true)).finally(() => { mode.disabled = false; });
};
document.querySelectorAll(".hold").forEach(btn => {
  btn.addEventListener("pointerdown", (ev) => {
    ev.preventDefault();
    if (!document.getElementById("mode").classList.contains("on")) {
      note("先点「切手动」，再按方向。", true);
      return;
    }
    generation += 1;
    if (held) held.classList.remove("down");
    clearInterval(holdTimer);
    const token = generation;
    held = btn;
    btn.classList.add("down");
    const send = () => {
      if (token !== generation) return;
      const cmd = commandOf(btn);
      const name = btn.querySelector("span").textContent;
      const value = cmd.wz ? Math.abs(cmd.wz).toFixed(2) + " rad/s" : Math.max(Math.abs(cmd.vx), Math.abs(cmd.vy)).toFixed(2) + " m/s";
      // 50ms 一次，别在这里反复做 DOM 重排：文字只在变化时写，重绘交给状态轮询。
      const text = name + "  " + value;
      if (text !== lastHoldText) { lastHoldText = text; note(text); }
      bumpTeleopPredict(cmd);
      postTwist(cmd).catch(err => note(err.message, true));
    };
    send();
    // 后端有 20Hz 的补发线程，这里 100ms 更新一次目标速度就够，请求量减半，
    // WiFi 上互相挤的概率小很多。
    holdTimer = setInterval(send, 100);
  });
});
window.addEventListener("pointerup", releaseHold);
window.addEventListener("pointercancel", releaseHold);
let liveUrl = "";
let liveStamp = "";
async function showLive() {
  const stamp = String(Math.floor(Date.now() / 400));
  if (stamp === liveStamp && document.getElementById("mapimg") && latest.live && latest.live.ok) {
    mapInfo = Object.assign({points: []}, latest.live);
    drawMarkers();
    return;
  }
  const src = "/api/live.png?t=" + stamp;
  const res = await fetch(src);
  if (res.status !== 200 || !latest.live || !latest.live.ok) {
    document.getElementById("map-title").textContent = "正在建图。这是地图 " + (latest ? latest.current_map.id : "") + "，不是正在建的图";
    if (viewId == null && latest) await showMap(latest.current_map.id);
    else drawMarkers();
    return;
  }
  mapInfo = Object.assign({points: []}, latest.live);
  const sheet = document.getElementById("sheet");
  let img = document.getElementById("mapimg");
  if (!img) {
    sheet.innerHTML = '<img alt="建图" id="mapimg"><div class="layer" id="layer"></div>';
    img = document.getElementById("mapimg");
  }
  const prev = liveUrl;
  const nextUrl = URL.createObjectURL(await res.blob());
  img.onload = () => {
    applyZoom();
    drawMarkers();
    if (prev) URL.revokeObjectURL(prev);
  };
  img.src = nextUrl;
  liveUrl = nextUrl;
  liveStamp = stamp;
  document.getElementById("map-title").textContent = "正在建图";
  drawMarkers();
}
function applyZoom() {
  const img = document.getElementById("mapimg");
  if (!img || !img.naturalWidth) return;
  img.style.maxWidth = "none";
  img.style.maxHeight = "none";
  img.style.width = (img.naturalWidth * zoom) + "px";
}
function zoomAt(next, clientX, clientY) {
  const stage = document.getElementById("stage");
  const sheet = document.getElementById("sheet");
  const img = document.getElementById("mapimg");
  if (!img || !img.naturalWidth || !stage) { zoom = next; return; }
  const stageBox = stage.getBoundingClientRect();
  const imgBox = img.getBoundingClientRect();
  const u = imgBox.width ? (clientX - imgBox.left) / imgBox.width : 0.5;
  const v = imgBox.height ? (clientY - imgBox.top) / imgBox.height : 0.5;
  zoom = Math.min(12, Math.max(0.35, next));
  sheet.style.margin = "0";
  applyZoom();
  stage.scrollLeft = u * img.clientWidth - (clientX - stageBox.left);
  stage.scrollTop = v * img.clientHeight - (clientY - stageBox.top);
}
function viewCenter() {
  const box = document.getElementById("stage").getBoundingClientRect();
  return {x: box.left + box.width / 2, y: box.top + box.height / 2};
}
document.getElementById("zoom-in").onclick = () => {
  const p = viewCenter();
  zoomAt(zoom * 1.25, p.x, p.y);
};
document.getElementById("zoom-out").onclick = () => {
  const p = viewCenter();
  zoomAt(zoom / 1.25, p.x, p.y);
};
document.getElementById("stage").addEventListener("wheel", (ev) => {
  ev.preventDefault();
  zoomAt(zoom * (ev.deltaY < 0 ? 1.12 : 1 / 1.12), ev.clientX, ev.clientY);
}, {passive: false});
function popup(text) {
  if (!text) return;
  const box = document.getElementById("pop");
  document.getElementById("pop-text").textContent = text;
  if (box.open) box.close();
  box.showModal();
}
document.getElementById("pop-ok").onclick = () => document.getElementById("pop").close();

// 操作记录：所有提示都进这个框，不再弹模态。只保留「定位失败」这种必须看一眼的弹窗。
const FEED_MAX = 80;
function logFeed(text, kind) {
  const box = document.getElementById("feed");
  if (!box || !text) return;
  const msg = String(text).trim();
  if (!msg) return;
  const last = box.lastElementChild;
  if (last && last.dataset.msg === msg) return;      // 连续重复只留一条
  const row = document.createElement("div");
  row.dataset.msg = msg;
  if (kind) row.className = kind;
  const t = new Date();
  const pad = (n) => String(n).padStart(2, "0");
  row.innerHTML = "<time>" + pad(t.getHours()) + ":" + pad(t.getMinutes()) + ":" + pad(t.getSeconds()) + "</time><span></span>";
  row.lastElementChild.textContent = msg;
  box.appendChild(row);
  while (box.children.length > FEED_MAX) box.removeChild(box.firstElementChild);
  box.scrollTop = box.scrollHeight;
}
document.getElementById("feed-clear").onclick = () => {
  const box = document.getElementById("feed");
  if (box) box.replaceChildren();
};
function workNote(text, bad) {
  const el = document.getElementById("work-note");
  el.hidden = false;
  el.textContent = text;
  el.className = bad ? "err" : "empty";
  logFeed(text, bad ? "err" : "");
}
function syncDraft() {
  if (!draft) return;
  if (!Number.isFinite(draft.x) || !Number.isFinite(draft.y)) {
    const shown = shownPose();
    draft.x = shown ? shown.pose.x : 0;
    draft.y = shown ? shown.pose.y : 0;
  }
  document.getElementById("draft-xy").textContent = draft.x.toFixed(3) + ", " + draft.y.toFixed(3);
  const deg = wrapDeg(draft.yaw);
  document.getElementById("draft-deg").textContent = deg.toFixed(1) + "°";
  document.getElementById("draft-yaw").value = deg.toFixed(1);
  drawMarkers();
}
function pageToMap(x, y) {
  // 现在前端只有一套坐标：底图米制（后端已把 odom 标定到地图系）。
  // 保留函数名给草稿/点云用，但必须是恒等，再做任何取反都会让图标和点位镜像。
  return {x: x, y: y};
}
function mapToPage(x, y) {
  return pageToMap(x, y);
}
function seedDraft() {
  // 重定位草稿用地图系米制（后端按栅格原点换算成格号），和车标同一套。
  // frame 里的 "page" 是历史名，现在就是地图系米制，不再有取反。
  const shown = shownPose();
  if (shown) {
    const view = mappingMotion(shown.pose);
    return {x: view.x, y: view.y, yaw: typeof view.yaw === "number" ? view.yaw : 0, frame: "page"};
  }
  if (hdMode()) {
    // 高精度模式下绝不能拿普通 SLAM 的 mapping_pose / pose 兜底：那是另一套坐标系，
    // 拿来做初值必然偏（现场表现：新建完图重定位一直失败、不重启网页就点位偏移）。
    // 高精度图的原点就是「建图那一刻车的位置」，所以没位姿时 (0,0) 才是正确答案。
    if (latest && latest.hd && latest.hd.pose && latest.hd.pose.ok) {
      const p = latest.hd.pose;
      return {x: p.x, y: p.y, yaw: p.yaw || 0, frame: "page"};
    }
    return {x: 0, y: 0, yaw: 0, frame: "page"};
  }
  const mark = latest && latest.mapping_pose;
  const yaw = latest && latest.pose && typeof latest.pose.yaw === "number" ? latest.pose.yaw : 0;
  if (mark && mark.ok) return {x: mark.x, y: mark.y, yaw: yaw, frame: "page"};
  if (!mapInfo) return {x: 0, y: 0, yaw: 0, frame: "page"};
  const mid = {
    x: mapInfo.origin_x + mapInfo.width * mapInfo.resolution / 2,
    y: mapInfo.origin_y + mapInfo.height * mapInfo.resolution / 2
  };
  const page = mapToPage(mid.x, mid.y);
  return {x: page.x, y: page.y, yaw: yaw, frame: "page"};
}
function setTool(next) {
  const prev = tool;
  tool = tool === next ? "" : next;
  document.getElementById("tool-edit").classList.toggle("on", tool === "edit");
  document.getElementById("tool-reloc").classList.toggle("on", tool === "reloc");
  document.getElementById("draft-box").hidden = !tool;
  document.getElementById("draft-name").hidden = tool !== "edit";
  // 高精度图的点只有「导航点」一种（type=2），充电点没定义，藏掉这个下拉别误导。
  document.getElementById("draft-type").hidden = tool !== "edit" || hdMode();
  document.getElementById("draft-save").textContent = tool === "reloc" ? "确认定位" : "确认打点";
  document.getElementById("reloc-scan").hidden = tool !== "reloc";
  if (tool === "reloc") {
    draft = seedDraft();
    syncDraft();
    if (hdMode()) {
      // 高精度：起 tagloc → 出点云。点云直接按当前位姿画，跟 Pad 一样是重合的，
      // 正常情况下不用拖；拖只当微调。
      work({op:"hd_loc_start"}).catch(() => {});
      work({op:"cloud", action:"start"})
        .then(() => workNote("点云已按当前位姿对齐，合适就直接点「确认定位」"))
        .catch(err => workNote(err.message, true));
    } else {
      work({op:"cloud", action:"start"})
        .then(() => workNote("没动车可直接确认。黄栅格相对墙可能有固定偏，先别拖；失败再微调"))
        .catch(err => workNote(err.message, true));
    }
  } else if (prev === "reloc") {
    work({op:"cloud", action:"stop"}).catch(() => {});
    workNote("保存会停止建图并写入地图。");
  } else if (tool === "edit") {
    workNote("点地图落下位置，再调朝向。");
  }
  drawMarkers();
}
document.getElementById("tool-edit").onclick = () => setTool("edit");
document.getElementById("tool-reloc").onclick = () => setTool("reloc");
document.getElementById("draft-yaw").oninput = () => {
  if (!draft) return;
  draft.yaw = Number(document.getElementById("draft-yaw").value) * Math.PI / 180;
  syncDraft();
};
document.getElementById("reloc-scan").onclick = () => {
  if (!mapInfo) return;
  if (!draft) draft = seedDraft();
  syncDraft();
  work({op:"cloud", action:"start"})
    .then(() => { const text = "点云已开，拖动橙色点云和地图重合"; draftSay(text); workNote(text); })
    .catch(err => { draftSay(err.message, true); workNote(err.message, true); });
};
let scanDrag = null;
document.getElementById("stage").addEventListener("pointerdown", (ev) => {
  if (tool !== "reloc" || !draft || !latest || !latest.cloud || !latest.cloud.points || !latest.cloud.points.length) return;
  scanDrag = {x: ev.clientX, y: ev.clientY, moved: false};
});
document.getElementById("stage").addEventListener("pointermove", (ev) => {
  if (!scanDrag || !draft) return;
  const img = document.getElementById("mapimg");
  if (!img) return;
  const rect = img.getBoundingClientRect();
  const du = (ev.clientX - scanDrag.x) / rect.width;
  const dv = (ev.clientY - scanDrag.y) / rect.height;
  scanDrag.x = ev.clientX;
  scanDrag.y = ev.clientY;
  if (Math.abs(du) + Math.abs(dv) > 0.001) scanDrag.moved = true;
  shiftDraft(du, dv);
  syncDraft();
});
window.addEventListener("pointerup", () => {
  if (scanDrag && scanDrag.moved) scanDrag = {skip: true};
  else scanDrag = null;
});
document.getElementById("stage").addEventListener("click", (ev) => {
  if (scanDrag && scanDrag.skip) { scanDrag = null; return; }
  if (!tool || !mapInfo) return;
  if (tool === "reloc" && latest && latest.cloud && latest.cloud.points && latest.cloud.points.length) return;
  const img = document.getElementById("mapimg");
  const rect = img.getBoundingClientRect();
  if (ev.clientX < rect.left || ev.clientX > rect.right || ev.clientY < rect.top || ev.clientY > rect.bottom) return;
  const u = (ev.clientX - rect.left) / rect.width;
  const v = (ev.clientY - rect.top) / rect.height;
  const gx = u * mapInfo.width;
  const gy = (1 - v) * mapInfo.height;
  draft = {
    x: mapInfo.origin_x + gx * mapInfo.resolution,
    y: mapInfo.origin_y + gy * mapInfo.resolution,
    yaw: Number(document.getElementById("draft-yaw").value) * Math.PI / 180,
    frame: "map"
  };
  syncDraft();
  const noteEl = document.getElementById("draft-note");
  noteEl.textContent = "落点 " + draft.x.toFixed(3) + ", " + draft.y.toFixed(3);
  noteEl.className = "empty";
});
document.getElementById("draft-here").onclick = () => {
  const shown = shownPose();
  if (!shown) { workNote("当前没有落在这张图上的位姿", true); return; }
  // 高精度模式下 present 的是 HD 图，拿普通图的 current_map.id 比会永远不相等，
  // 于是明明在看当前图也一直报「先切到当前地图」。
  const currentId = (hdMode() && latest.hd) ? latest.hd.id
    : (latest.current_map && latest.current_map.id);
  if (viewId !== currentId) { workNote("先切到当前地图", true); return; }
  const view = mappingMotion(shown.pose);
  draft = {x: view.x, y: view.y, yaw: typeof view.yaw === "number" ? view.yaw : 0, frame: "page"};
  if (!tool) setTool("edit");
  syncDraft();
};
async function work(body) {
  const res = await fetch("/api/work", {method:"POST", headers:{"Content-Type":"application/json"}, body: JSON.stringify(body)});
  const data = await res.json();
  if (!res.ok) throw new Error(data.error || res.statusText);
  return data;
}
document.getElementById("map-start").onclick = () => {
  if (hdMode()) {
    // 这里必须用 hdMode()（只看开关）：用 hdOn() 会因为「当前还没有高精度图」而掉回
    // 普通 2D SLAM——点了看不出任何反应，正是之前踩过的坑。
    // 高精度建图走 tagloc：data=1 进 Mapping Mode，之后必须录一个高精度点才能保存。
    workNote("正在开始高精度建图…");
    work({op:"hd_mapping", action:"start"}).then((data) => {
      workNote((data && data.hint) || (data && data.note) || "已开始高精度建图。走一圈，然后点「录高精度点」再保存");
      return refresh();
    }).catch(err => workNote(err.message, true));
    return;
  }
  workNote("正在开始建图…");
  work({op:"mapping", action:"start"}).then((data) => {
    if (data && data.warn) workNote(data.warn, true);
    else workNote("已开始建图。新图原点就是现在车的位置，位姿变成 0,0。这不是在旧图上定位。");
    return refresh();
  }).catch(err => workNote(err.message, true));
};
document.getElementById("hd-record").onclick = () => {
  workNote("正在录高精度点…");
  work({op:"hd_mapping", action:"record"}).then((data) => {
    workNote((data && data.note) || "已录高精度点");
    return refresh();
  }).catch(err => workNote(err.message, true));
};
document.getElementById("map-save").onclick = () => {
  if (hdMode()) {
    // 高精度保存 = mapping_request data=3，tagloc 在那头合并点云写 merged_map.pcd，慢一两秒。
    workNote("正在合并保存高精度地图…");
    work({op:"hd_mapping", action:"save"}).then(async () => {
      await refresh();
      workNote(((latest.hd_mapping && latest.hd_mapping.note) || "高精度地图已保存")
        + "。点「重定位」，拖动点云跟地图上的墙重合，再确认定位");
    }).catch(err => workNote(err.message, true));
    return;
  }
  work({op:"mapping", action:"save"}).then(async () => {
    await refresh();
    if (latest && latest.current_map) await showMap(latest.current_map.id);
    workNote("已保存。点重定位：橙色点云应大致贴墙；偏一点就拖齐再确认。没动车也可以直接确认");
  }).catch(err => workNote(err.message, true));
};
document.getElementById("map-cancel").onclick = () => {
  if (hdMode()) {
    work({op:"hd_mapping", action:"cancel"}).then(() => { workNote("已取消高精度建图"); return refresh(); }).catch(err => workNote(err.message, true));
    return;
  }
  work({op:"mapping", action:"cancel"}).then(() => workNote("已取消建图")).catch(err => workNote(err.message, true));
};
function draftSay(text, bad) {
  const el = document.getElementById("draft-note");
  // 同一条提示只弹一次：refresh() 每 80ms 跑一遍，重定位结果这种「有值就会
  // 一直有值」的字段会被反复写进来，不去重就会一直弹窗（现场踩过）。
  const same = el.textContent === text && el.className === (bad ? "err" : "empty");
  el.textContent = text;
  el.className = bad ? "err" : "empty";
  if (!same) popup(text);
}
function askMove(text) {
  return new Promise((resolve) => {
    const box = document.getElementById("ask");
    document.getElementById("ask-text").textContent = text;
    const done = (ok) => {
      document.getElementById("ask-yes").onclick = null;
      document.getElementById("ask-no").onclick = null;
      box.close();
      resolve(ok);
    };
    document.getElementById("ask-yes").onclick = () => done(true);
    document.getElementById("ask-no").onclick = () => done(false);
    if (box.open) box.close();
    box.showModal();
  });
}
let mapDeleteMode = false;
let hdDelId = null;
document.getElementById("map-toggle").onclick = () => {
  const list = document.getElementById("maps");
  list.hidden = !list.hidden;
  document.getElementById("map-toggle").textContent = list.hidden ? "地图" : "收起地图";
  document.getElementById("map-del-mode").hidden = list.hidden;
  if (list.hidden) mapDeleteMode = false;
};
document.getElementById("map-del-mode").onclick = () => {
  mapDeleteMode = !mapDeleteMode;
  document.getElementById("map-del-mode").textContent = mapDeleteMode ? "取消删除" : "删除地图";
  const delBtn = document.getElementById("map-delete");
  const row = document.getElementById("switch-row");
  hdDelId = null;
  delBtn.disabled = false;
  if (mapDeleteMode && hdMode()) {
    // 高精度模式下没有「打开历史图」这一步，直接点列表里的图选中要删的。
    row.hidden = true;
    delBtn.hidden = true;
    workNote("已进删除模式：点上面要删的高精度图，再点确认", false);
    return;
  }
  if (mapDeleteMode && viewId != null && latest && latest.current_map && viewId !== latest.current_map.id) {
    row.hidden = false;
    delBtn.hidden = false;
    delBtn.textContent = "确认删除图 " + viewId;
    workNote("已选删除模式：打开要删的历史图，再点「确认删除」", false);
  } else if (!mapDeleteMode) {
    delBtn.hidden = true;
    workNote("已退出删除模式");
  }
};
document.getElementById("map-delete").onclick = async () => {
  if (hdMode() && hdDelId != null) {
    if (!(await askMove("确认删除高精度图 " + hdDelId + "？此操作不可恢复"))) return;
    workNote("正在删除高精度图 " + hdDelId);
    work({op: "hd_map_remove", map_id: Number(hdDelId)})
      .then(() => {
        mapDeleteMode = false;
        hdDelId = null;
        document.getElementById("map-del-mode").textContent = "删除地图";
        document.getElementById("map-delete").hidden = true;
        workNote("已删除高精度图");
        return refresh();
      })
      .catch(err => workNote(err.message, true));
    return;
  }
  if (viewId == null) return;
  if (latest && latest.current_map && viewId === latest.current_map.id) {
    workNote("不能删当前地图，先切到别的图", true);
    return;
  }
  if (!(await askMove("确认删除地图 " + viewId + "？此操作不可恢复"))) return;
  workNote("正在删除地图 " + viewId);
  work({op: "remove_map", map_id: viewId})
    .then(async () => {
      mapDeleteMode = false;
      workNote("已删除地图 " + viewId);
      if (latest && latest.current_map) await showMap(latest.current_map.id);
      return refresh();
    })
    .catch(err => workNote(err.message, true));
};
async function applyNavMode(precision) {
  const label = precision ? "高精度 · 不避障" : "普通 · 避障";
  try {
    const out = await work({op: "nav_mode", precision: precision});
    paintNavMode(out);
    workNote("导航模式已切为「" + label + "」");
    if (precision && !(out.hd_points || []).length) await scanHdPoints();
  } catch (err) {
    workNote(err.message, true);
  }
}
document.getElementById("hd-scan").onclick = () => scanHdPoints();
document.getElementById("mode-normal").onclick = () => {
  if (!navMode.precision) return;
  applyNavMode(false);
};
document.getElementById("mode-precision").onclick = async () => {
  if (navMode.precision) return;
  const ok = await askMove(
    "切到「高精度 · 不避障」？\n\n" +
    "高精度导航走直线、不查障碍代价地图，末端能精确对位，到点不再原地蹭。\n" +
    "代价：路上真的不看障碍，必须保证通行路线是空的。\n\n" +
    "前提：高精度定位（工位反光条）得在跑，否则要先在平板进一次高精度模式。"
  );
  if (!ok) return;
  applyNavMode(true);
};
document.getElementById("points").oninput = (ev) => {
  if (!ev.target || !ev.target.hasAttribute("data-edit-yaw") || !pointEdit) return;
  pointEdit.deg = ev.target.value;
  const deg = ev.target.parentElement && ev.target.parentElement.querySelector("[data-edit-deg]");
  if (deg) deg.textContent = Number(ev.target.value).toFixed(1) + "°";
};
document.getElementById("points").onclick = async (ev) => {
  const ds = ev.target.dataset || {};
  if (ds.editCancel != null) {
    pointEdit = null;
    pointsKey = "";
    paintPoints();
    return;
  }
  if (ds.editSave != null && pointEdit) {
    const row = ev.target.closest("li");
    const name = (row.querySelector("[data-edit-name]").value || "").trim();
    const yaw = Number(row.querySelector("[data-edit-yaw]").value) * Math.PI / 180;
    if (!name) { workNote("点位名称不能为空", true); return; }
    const body = {op: "point_edit", hd: pointEdit.hd, point_id: Number(pointEdit.id), name, yaw};
    if (!pointEdit.hd) {
      body.map_id = (mapInfo && mapInfo.id) || (latest.current_map && latest.current_map.id);
    }
    workNote("正在保存「" + name + "」");
    const edited = pointEdit;
    work(body).then(() => {
      const src = edited.hd ? (navMode.hd_points || []) : ((mapInfo && mapInfo.points) || []);
      const p = src.find(item => String(item.id) === String(edited.id));
      if (p) {
        p.name = name;
        p.yaw = yaw;
      }
      pointEdit = null;
      pointsKey = "";
      paintPoints();
      drawMarkers();
      workNote("已改「" + name + "」");
    }).catch(err => workNote(err.message, true));
    return;
  }
  if (ds.edit != null) {
    const hd = ds.editHd === "1";
    const src = hd ? (navMode.hd_points || []) : ((mapInfo && mapInfo.points) || []);
    const p = src.find(item => String(item.id) === String(ds.edit));
    pointEdit = {
      hd, id: ds.edit,
      name: (p && p.name) || "",
      deg: (p && typeof p.yaw === "number" ? wrapDeg(p.yaw) : 0).toFixed(1),
    };
    pointsKey = "";
    paintPoints();
    return;
  }
  const hdDel = ev.target.dataset && ev.target.dataset.hdDel;
  if (hdDel) {
    const p = (navMode.hd_points || []).find(item => String(item.id) === String(hdDel));
    const label = (p && p.name) || ("高精度点 " + hdDel);
    const where = p ? ("（" + p.x.toFixed(2) + ", " + p.y.toFixed(2) + "）") : "";
    if (!confirm("删掉 " + label + where + "？删了要从平板重新录才能加回来。")) return;
    work({op: "point_remove", hd: true, point_id: Number(hdDel)})
      .then(() => {
        navMode.hd_points = (navMode.hd_points || []).filter(p => String(p.id) !== String(hdDel));
        if (mapInfo && mapInfo.points) {
          mapInfo.points = mapInfo.points.filter(p => String(p.id) !== String(hdDel));
        }
        pointsKey = "";
        paintPoints();
        drawMarkers();
        workNote("已删 " + label);
      })
      .catch(err => workNote(err.message, true));
    return;
  }
  const normalDel = ev.target.dataset && ev.target.dataset.del;
  if (normalDel) {
    if (!confirm("删掉普通点位 " + normalDel + "？")) return;
    work({
      op: "point_remove",
      hd: false,
      map_id: (mapInfo && mapInfo.id) || (latest.current_map && latest.current_map.id),
      point_id: Number(normalDel),
    })
      .then(() => {
        if (mapInfo && mapInfo.points) {
          mapInfo.points = mapInfo.points.filter(p => String(p.id) !== String(normalDel));
        }
        pointsKey = "";
        paintPoints();
        drawMarkers();
        workNote("已删点位 " + normalDel);
      })
      .catch(err => workNote(err.message, true));
    return;
  }
  const hd = ev.target.dataset && ev.target.dataset.hd;
  if (hd) {
    const p = (navMode.hd_points || []).find(item => String(item.id) === String(hd));
    const label = (p && p.name) || ("高精度点 " + hd);
    const where = p ? ("（" + p.x.toFixed(2) + ", " + p.y.toFixed(2) + "）") : "";
    const ok = await askMove(
      "用高精度导航开往 " + label + where + "？\n\n" +
      "高精度模式走直线、不看障碍：确认车到这个点的路上没有人和东西。"
    );
    if (!ok) return;
    workNote("正在用高精度模式开往 " + label);
    work({op: "goto_hd", point_id: Number(hd)})
      .then((data) => {
        const tag = data && data.tag ? (" ·" + data.tag) : "";
        workNote("高精度导航到位 · " + label + tag);
        logFeed("高精度模式（Direct 直线 + ALILQRTarget）已到位，这条路不再走 MPPI，所以不会原地蹭", "");
      })
      .catch(err => workNote(err.message, true));
    return;
  }
  const id = ev.target.dataset && ev.target.dataset.goto;
  if (!id || !mapInfo) return;
  if (navMode.precision) {
    workNote("当前是高精度模式，请用上面的高精度点；要开普通点先切回「普通 · 避障」", true);
    return;
  }
  if (!latest || !latest.current_map || viewId !== latest.current_map.id) {
    workNote("先切到当前地图再开过去", true);
    return;
  }
  const point = mapInfo.points.find(p => String(p.id) === String(id));
  const name = point && point.name ? point.name : ("点 " + id);
  const where = point ? (point.x.toFixed(2) + ", " + point.y.toFixed(2)) : "";
  if (!(await askMove("确认开往 " + name + (where ? "（" + where + "）" : "") + "？"))) return;
  workNote("正在开往 " + name);
  work({op:"goto", map_id: viewId, point_id: Number(id)})
    .then((data) => {
      const tag = data && data.tag ? (" ·" + data.tag) : "";
      if (data && data.tag === "micro") {
        const near = data.ok !== false;
        workNote((near ? "已到点" : "没到点") + " · 规划器算不出轨迹，已用底盘直接挪过去"
                 + (near ? "" : "（误差 " + Math.round((data.dist || 0) * 100) + "cm）") + tag,
                 !near);
        logFeed("这块位置 MPPI 算不出轨迹（它配的是阿克曼、不许倒车），已改为底盘直接平移补齐", "");
        return;
      }
      workNote("已发出，开往 " + name + tag);
      // 文案跟二次微调开关一致，别在已关闭时还说会补齐。
      if (latest && latest.micro && latest.micro.on) {
        logFeed("官方导航先到约 5cm，二次微调再对齐到 1~2cm（可能小幅动一下）", "");
      } else {
        logFeed("已交给官方导航（二次微调已关，停在官方到位即可）", "");
      }
    })
    .catch(err => workNote(err.message, true));
};
document.getElementById("nav-stop").onclick = () => {
  work({op:"nav_stop"}).then(() => workNote("已停下")).catch(err => workNote(err.message, true));
};
document.getElementById("switch-map").onclick = () => {
  if (viewId == null) return;
  work({op:"switch", map_id: viewId}).then(() => { workNote("已切换到图 " + viewId); return refresh(); }).catch(err => workNote(err.message, true));
};
document.getElementById("draft-save").onclick = () => {
  if (tool === "reloc" && hdMode()) {
    // 高精度重定位和平板一致：拖点云跟墙重合 → 把落点当初始位姿发出去，
    // tagloc 自己再收敛（日志里 15:32:33 发、15:32:34 就 Successed）。
    if (!latest || !latest.cloud || !latest.cloud.points || !latest.cloud.points.length) {
      const text = "还没有点云。等橙色点云出来，拖到和墙重合后再确认";
      draftSay(text, true);
      workNote(text, true);
      return;
    }
    if (!draft) {
      const text = "拖动橙色点云，让它和地图上的墙重合，再确认定位";
      draftSay(text, true);
      workNote(text, true);
      return;
    }
    draftSay("正在按点云落点重定位…");
    workNote("正在重定位");
    work({op: "reloc_hd", has_pose: true, x: draft.x, y: draft.y, yaw: draft.yaw})
      .then(() => {
        draftSay("已发出高精度定位，等几秒看车标有没有落到点云中心");
        workNote("已发出高精度定位");
      })
      .catch(err => { draftSay(err.message, true); workNote(err.message, true); });
    return;
  }
  if (tool === "reloc") {
    if (latest && latest.slam_state === 1) {
      const text = "正在建图，先点保存，再确认重定位";
      draftSay(text, true);
      workNote(text, true);
      return;
    }
    if (!latest || !latest.cloud || !latest.cloud.points || !latest.cloud.points.length) {
      const text = "还没有重新扫描的点云。等橙色点云出来，拖到和墙重合后再确认";
      draftSay(text, true);
      workNote(text, true);
      return;
    }
    if (!draft) {
      const text = "拖动橙色点云，让它和地图上的墙重合，再确认定位";
      draftSay(text, true);
      workNote(text, true);
      return;
    }
    // SLAM 收地图系米制；草稿本来就是这套，映射函数现在是恒等，保留以防以后改。
    let rx = draft.x, ry = draft.y;
    if (draft.frame === "map") {
      const p = mapToPage(rx, ry);
      rx = p.x;
      ry = p.y;
    }
    const body = {op:"relocalize", has_pose: true, x: rx, y: ry, yaw: draft.yaw, map_id: viewId};
    const sending = "正在按这张当前地图上的落点定位";
    const send = () => work(body).then(() => { draftSay("已发出定位"); workNote("已发出定位"); });
    const ready = (latest && latest.current_map && viewId != null && viewId !== latest.current_map.id)
      ? work({op:"switch", map_id: viewId}).then(() => refresh())
      : Promise.resolve();
    draftSay(sending);
    workNote(sending);
    ready.then(send).catch(err => { draftSay(err.message, true); workNote(err.message, true); });
    return;
  }
  if (!draft) { draftSay("先在地图上点一个位置", true); return; }
  // 只有真在看高精度底图时才写高精度库；用 hdMode() 会在还没读到 HD 图时
  // 把普通图上的点写进高精度库（两套坐标完全不同）。
  const isHd = hdOn();
  work({
    op: "point",
    map_id: viewId,
    hd: isHd,
    x: draft.x,
    y: draft.y,
    yaw: draft.yaw,
    frame: draft.frame || "page",
    name: document.getElementById("draft-name").value,
    type: Number(document.getElementById("draft-type").value)
  }).then((data) => {
    const text = "已写入 " + data.name;
    if (data.warn) {
      draftSay(text + "：" + data.warn, true);
      workNote("点 " + data.name + " 离障碍仅 " + Math.round((data.clearance || 0) * 100) + "cm，导航过去会报「算不出轨迹」。建议离墙 60cm 以上重新打", true);
    } else {
      draftSay(text);
    }
    draft = null;
    // 高精度点是另一套图，列表和图标都得按 HD 重画，不能走 showMap。
    return isHd ? (refresh().then(() => scanHdPoints())) : showMap(viewId);
  }).catch(err => draftSay(err.message, true));
};
async function loadLogs(onlyGoto) {
  const box = document.getElementById("log-box");
  box.textContent = "读取中…";
  try {
    const data = await get("/api/logs?limit=400");
    let lines = data.lines || [];
    if (onlyGoto) lines = lines.filter(l => /goto |add_point|reloc /.test(l));
    box.textContent = (data.path ? ("文件 " + data.path + "\n\n") : "") + (lines.length ? lines.join("\n") : "还没有事件日志");
    box.scrollTop = box.scrollHeight;
  } catch (err) {
    box.textContent = "读日志失败：" + err.message;
  }
}
document.getElementById("log-refresh").onclick = () => loadLogs(false);
document.getElementById("log-goto").onclick = () => loadLogs(true);

refresh().catch(showError);
// 轮询间隔。原来是 80ms，但那会出事：/api/state 一次要跑 21 个 GDK 调用，
// 而 GDK 全部共用一把全局锁串行执行，等于这个频率下锁几乎一直被占着。
// 后果是点按钮（/api/work）要排在轮询后面等，表现就是「点不动、页面卡」；
// 更糟的是把 GDK/DDS 压满，tagloc 会因 IMU 掉帧自杀（source_checker）。
// 400ms 对看车位置完全够用（人眼分辨不出 0.4 秒的差别），而每秒 GDK 调用
// 从约 260 次降到 50 次。操作类请求会自己立刻 refresh()，不受这个间隔影响。
const POLL_MS = 400;
setInterval(() => {
  if (refresh.busy) return;
  refresh.busy = true;
  refresh().catch(showError).finally(() => { refresh.busy = false; });
}, POLL_MS);
