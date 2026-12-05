// photonvision+ 前端：纯静态，无构建步骤。只用 fetch / WebSocket / WebCodecs。
// 二进制预览帧（server /ws）：[1B sn_len][sn][8B stamp_ns LE][4B flags LE][H264Segment(68B, pack1)]
//   H264Segment = PvHeader(20) + stamp_ns(8) + serial(32) + w(2) h(2) fps(2) nal_count(2)
//   之后：nal_count × uint32 尺寸表，再是 NAL 字节串。

const $ = (id) => document.getElementById(id);
const api = async (path, opts = {}) => {
  const r = await fetch('/api/v1' + path, { headers: { 'Content-Type': 'application/json' }, ...opts });
  const text = await r.text();
  let body;
  try { body = JSON.parse(text); } catch { body = text; }
  if (!r.ok) throw Object.assign(new Error(typeof body === 'object' && body.error ? body.error : text), { status: r.status, body });
  return body;
};
const fmt = (v, d = 3) => (typeof v === 'number' ? v.toFixed(d) : String(v));

// ---------------- 视图切换 ----------------
let currentView = 'cameras';
for (const b of document.querySelectorAll('#nav button')) {
  b.onclick = () => {
    document.querySelectorAll('#nav button').forEach((x) => x.classList.toggle('active', x === b));
    document.querySelectorAll('.view').forEach((v) => v.classList.toggle('active', v.id === 'view-' + b.dataset.view));
    currentView = b.dataset.view;
    updateSubscriptions();
  };
}

// ---------------- 健康与相机（轮询） ----------------
let coreState = null, slamState = null, slamPose = null;
async function poll() {
  try {
    const h = await api('/health');
    const age = h.core_state_age_ns;
    const ok = h.zenoh && age >= 0 && age < 3e9;
    $('health').textContent = ok ? `core ${h.processes?.core?.running ? '运行中' : '未运行'} · rev ${h.config_revision}` : (h.zenoh ? '等待 core…' : 'Zenoh 未连接');
    $('health').className = 'pill ' + (ok ? 'ok' : 'err');
    coreState = await api('/cameras');
    await renderCameras();
  } catch (e) {
    $('health').textContent = 'server 不可达';
    $('health').className = 'pill err';
  }
}
setInterval(poll, 2000);

function badgeCls(state) {
  return state === 'Streaming' || state === 'Running' ? 'ok' : (state === 'Faulted' || state === 'Error' ? 'err' : 'warn');
}
function badge(state) {
  return `<span class="badge ${badgeCls(state)}">${state ?? '-'}</span>`;
}

function previewMode(c) {
  const p = (c.pipelines || []).find((x) => x.type === 'preview');
  return p?.config?.encoding === 'h264' ? 'h264' : 'mjpeg';
}

// 结构签名：相机集合 / alias / 管线 name+type+encoding。只有它变了才重建 DOM ——
// 每次轮询都重写 innerHTML 会把 <canvas> 换掉，画面闪一下（卡顿）且解码器白跑。
function cameraSignature(cams) {
  return cams.map((c) => `${c.serial}|${c.alias || ''}|${(c.pipelines || []).map((p) => `${p.type}/${p.name}/${p.config?.encoding || ''}`).join(',')}`).join(';');
}

function cameraCard(c) {
  const s = c.state || {};
  const hasPreview = (c.pipelines || []).some((p) => p.type === 'preview');
  const mode = previewMode(c);
  const rows = (s.pipelines || []).map((p) => `<tr><td>${p.name}</td><td>${p.type}</td><td>${p.state ?? '-'}</td><td>${fmt(p.fps, 1)}</td><td>${p.latency_ms == null ? '-' : fmt(p.latency_ms, 2) + ' ms'}</td><td>${p.backend ?? ''}</td></tr>`).join('');
  return `<div class="card" data-sn="${c.serial}">
      <div class="title"><span>${c.alias || c.serial}</span><span class="badge" id="pvb-${c.serial}">${s.state ?? '-'}</span></div>
      <div class="meta" id="pvm-${c.serial}">SN ${c.serial} · ${fmt(s.fps, 1)} fps · 在途 ${s.in_flight ?? '-'}</div>
      ${hasPreview ? `<canvas id="pv-${c.serial}" width="960" height="720"></canvas><div class="hint">${mode === 'h264' ? 'H.264 / WebCodecs' : 'MJPEG'}</div>` : '<div class="hint">无 preview 管线（在配置里添加 type: preview 即可看到画面）</div>'}
      <table><thead><tr><th>管线</th><th>类型</th><th>状态</th><th>fps</th><th>延迟</th><th>后端</th></tr></thead><tbody id="pvt-${c.serial}">${rows}</tbody></table>
      <div style="margin-top:6px"><button onclick="resetCamera('${c.serial}')">重置相机</button></div>
    </div>`;
}

function updateCameraNumbers(cams) {
  for (const c of cams) {
    const s = c.state || {};
    const b = document.getElementById('pvb-' + c.serial);
    if (b) { b.textContent = s.state ?? '-'; b.className = 'badge ' + badgeCls(s.state); }
    const m = document.getElementById('pvm-' + c.serial);
    if (m) m.textContent = `SN ${c.serial} · ${fmt(s.fps, 1)} fps · 在途 ${s.in_flight ?? '-'}`;
    const tb = document.getElementById('pvt-' + c.serial);
    if (!tb) continue;
    const rows = tb.querySelectorAll('tr');
    (s.pipelines || []).forEach((p, i) => {
      const cells = rows[i]?.children;
      if (!cells) return;
      if (cells[2]) cells[2].textContent = p.state ?? '-';
      if (cells[3]) cells[3].textContent = fmt(p.fps, 1);
      if (cells[4]) cells[4].textContent = p.latency_ms == null ? '-' : fmt(p.latency_ms, 2) + ' ms';
      if (cells[5]) cells[5].textContent = p.backend ?? '';
    });
  }
}

let cameraSig = '';
async function renderCameras() {
  const devs = (await api('/devices')).devices || [];
  $('devices').innerHTML = devs.map((d) => `
    <div class="card"><div class="title"><span>${d.sn}</span>${badge(d.present === false ? 'Removed' : 'Online')}</div>
    <div class="meta">${d.vendor ?? ''} ${d.model ?? ''} · ${d.transport ?? ''} · 事件 ${d.event ?? ''}</div></div>`).join('')
    || '<div class="hint">尚无设备（等待 core 枚举 / 插拔相机）。</div>';

  const cams = coreState?.cameras ?? [];
  const sig = cameraSignature(cams);
  if (sig !== cameraSig) {
    cameraSig = sig;
    $('cameras').innerHTML = cams.map(cameraCard).join('')
      || '<div class="hint">尚无已配置相机：到「配置」页添加 cameras[].serial。</div>';
    for (const c of cams) if ((c.pipelines || []).some((p) => p.type === 'preview')) attachVideo(c.serial);
  }
  updateCameraNumbers(cams);
  updateSubscriptions();
}
window.resetCamera = async (sn) => { await api(`/cameras/${sn}/actions/reset`, { method: 'POST' }); };
$('btn-rescan').onclick = () => api('/devices/rescan', { method: 'POST' }).then(poll);

// ---------------- WebSocket + 预览（MJPEG 默认 / H.264 可选） ----------------
// /ws 二进制帧：[1B sn_len][sn][8B stamp_ns LE][4B flags LE][1B mode][payload]
//   mode=0 → payload 是 H264Segment（68B 头 + nal 尺寸表 + NAL 字节）
//   mode=1 → payload 是 JpegFrame（36B 头 + JPEG 字节）
let ws = null;
let subsSent = null;
const decoders = new Map(); // sn → {decoder, configured, canvas, needKey, jpegBusy}
function wsConnect() {
  const proto = location.protocol === 'https:' ? 'wss' : 'ws';
  ws = new WebSocket(`${proto}://${location.host}/ws`);
  ws.binaryType = 'arraybuffer';
  ws.onopen = () => { subsSent = null; updateSubscriptions(); };
  ws.onclose = () => { subsSent = null; setTimeout(wsConnect, 1000); };
  ws.onmessage = (ev) => {
    if (typeof ev.data === 'string') {
      let m; try { m = JSON.parse(ev.data); } catch { return; }
      if (m.type === 'state') { slamState = m.slam; renderSlamText(); }
      if (m.type === 'pose') { slamPose = m.pose; renderSlamText(); drawSlam(); }
      return;
    }
    onBinaryFrame(new DataView(ev.data), new Uint8Array(ev.data));
  };
}
wsConnect();

let calibSubSn = null;
function updateSubscriptions() {
  if (!ws || ws.readyState !== 1) { subsSent = null; return; }
  const previews = [];
  if (currentView === 'cameras')
    for (const c of coreState?.cameras ?? [])
      if ((c.pipelines || []).some((p) => p.type === 'preview')) previews.push(c.serial);
  if (currentView === 'calibration') {
    const sn = $('calib-sn').value;
    if (sn) { previews.push(sn); calibSubSn = sn; decoderFor(sn).canvas = $('calib-video'); }
  }
  const key = previews.join(',');
  if (key === subsSent) return;
  if (subsSent) {
    const removed = subsSent.split(',').filter((s) => s && !previews.includes(s));
    if (removed.length) ws.send(JSON.stringify({ type: 'unsubscribe', previews: removed }));
  }
  ws.send(JSON.stringify({ type: 'subscribe', previews, topics: ['state', 'pose'] }));
  subsSent = key;
}

function decoderFor(sn) {
  let d = decoders.get(sn);
  if (!d) { d = { decoder: null, configured: false, canvas: null, needKey: true, jpegBusy: false }; decoders.set(sn, d); }
  return d;
}
function attachVideo(sn) { decoderFor(sn).canvas = document.getElementById('pv-' + sn); }

function concat(parts) {
  let n = 0; for (const p of parts) n += p.length;
  const out = new Uint8Array(n); let o = 0;
  for (const p of parts) { out.set(p, o); o += p.length; }
  return out;
}

function onBinaryFrame(dv, u8) {
  if (u8.length < 14) return;
  const snLen = u8[0];
  const sn = new TextDecoder().decode(u8.subarray(1, 1 + snLen));
  const mode = u8[1 + snLen + 8 + 4];
  const at = 1 + snLen + 8 + 4 + 1; // payload 起始
  if (mode === 1) {
    // JpegFrame：PvHeader(20) + stamp(8) + w(2) + h(2) + data_size(4)
    if (u8.length < at + 36) return;
    const size = dv.getUint32(at + 32, true);
    if (at + 36 + size > u8.length) return;
    drawJpeg(sn, u8.subarray(at + 36, at + 36 + size));
    return;
  }
  const seg = at;
  if (u8.length < seg + 68) return;
  const flags = dv.getUint32(seg + 6, true);
  const width = dv.getUint16(seg + 60, true), height = dv.getUint16(seg + 62, true);
  const nalCount = dv.getUint16(seg + 66, true);
  let off = seg + 68;
  const sizes = [];
  for (let i = 0; i < nalCount; ++i, off += 4) sizes.push(dv.getUint32(off, true));
  const nals = [];
  for (const sz of sizes) { nals.push(u8.subarray(off, off + sz)); off += sz; }
  feedDecoder(sn, nals, (flags & 0x4) !== 0, width, height); // bit2 = kFlagKeyframe
}

// MJPEG：每帧独立，上一帧还没画完就直接丢（不会花屏，只少一帧）
function drawJpeg(sn, bytes) {
  const d = decoderFor(sn);
  if (d.jpegBusy) return;
  d.jpegBusy = true;
  createImageBitmap(new Blob([bytes], { type: 'image/jpeg' }))
    .then((bmp) => { drawBitmap(sn, bmp); bmp.close(); })
    .catch(() => {})
    .finally(() => { d.jpegBusy = false; });
}

function drawBitmap(sn, bmp) {
  const cv = decoderFor(sn).canvas;
  if (!cv || !cv.getContext) return;
  if (cv.width !== bmp.width) cv.width = bmp.width;
  if (cv.height !== bmp.height) cv.height = bmp.height;
  cv.getContext('2d').drawImage(bmp, 0, 0, cv.width, cv.height);
}

function feedDecoder(sn, nals, keyframe, width, height) {
  const d = decoderFor(sn);
  const isParam = (n) => n.length > 0 && ((n[0] & 0x1f) === 7 || (n[0] & 0x1f) === 8);
  const params = nals.filter(isParam);
  if (!d.configured && params.length) {
    // WebCodecs 要 avcC（AVCDecoderConfigurationRecord），不是 Annex-B：
    //   [1]configurationVersion=1 [1]AVCProfileIndication [1]profile_compat [1]AVCLevelIndication
    //   [1]0xFF(6bit reserved + lengthSizeMinusOne=3) [1]0xE0|numSPS  SPS: [2]len+NAL  PPS: [1]numPPS  [2]len+NAL
    const sps = params.find((n) => (n[0] & 0x1f) === 7);
    const pps = params.find((n) => (n[0] & 0x1f) === 8);
    if (sps && pps) {
      const rec = [1, sps[1], sps[2], sps[3], 0xff, 0xe0 | 1, (sps.length >> 8) & 0xff, sps.length & 0xff, ...sps, 1, (pps.length >> 8) & 0xff, pps.length & 0xff, ...pps];
      const desc = new Uint8Array(rec);
      const profile = [sps[1], sps[2], sps[3] & 0x3f].map((v) => v.toString(16).padStart(2, '0')).join('');
      try {
        if (d.decoder) { try { d.decoder.close(); } catch { /* 已关闭 */ } d.decoder = null; }
        d.decoder = new VideoDecoder({ output: (f) => drawFrame(sn, f), error: (e) => { console.warn('decoder', e); d.configured = false; d.needKey = true; } });
        d.decoder.configure({ codec: 'avc1.' + profile, codedWidth: width || 1280, codedHeight: height || 720, description: desc, optimizeForLatency: true });
        d.configured = true;
        d.needKey = true; // 配置完必须等 IDR，否则第一帧 delta 没有参考
      } catch (e) { console.warn('configure failed', e); d.configured = false; return; }
    } else return;
  }
  if (!d.configured || d.decoder.state !== 'configured') return;
  const frameNals = nals.filter((n) => n.length && !isParam(n));
  if (!frameNals.length) return;
  // 只有含 IDR 切片（type 5）的段才能作为 key 帧；否则按 delta 送
  const hasIdr = frameNals.some((n) => (n[0] & 0x1f) === 5);
  if (!hasIdr) {
    // 参考链：没拿到 IDR 就送 delta 会花屏/鬼影；解码队列积压太深时等下一个 IDR 重新对齐，
    // 而不是让延迟越积越大。
    if (d.needKey) return;
    if (d.decoder.decodeQueueSize > 8) { d.needKey = true; return; }
  } else d.needKey = false;
  // avcC 里 lengthSizeMinusOne=3 → 每个NAL 前 4 字节长度前缀（不是 Annex-B 起始码）
  const parts = [];
  for (const n of frameNals) { const len = new Uint8Array([(n.length >>> 24) & 0xff, (n.length >>> 16) & 0xff, (n.length >>> 8) & 0xff, n.length & 0xff]); parts.push(len, n); }
  const data = concat(parts);
  try { d.decoder.decode(new EncodedVideoChunk({ type: hasIdr ? 'key' : 'delta', timestamp: Math.round(performance.now() * 1000), data })); }
  catch (e) { /* 单帧失败忽略 */ }
}
function drawFrame(sn, frame) {
  const cv = decoderFor(sn).canvas;
  if (cv && cv.getContext) {
    if (cv.width !== frame.displayWidth) cv.width = frame.displayWidth;
    if (cv.height !== frame.displayHeight) cv.height = frame.displayHeight;
    cv.getContext('2d').drawImage(frame, 0, 0, cv.width, cv.height);
  }
  frame.close();
}

// ---------------- 标定 ----------------
async function refreshCalibSn() {
  const sel = $('calib-sn');
  const sns = (coreState?.cameras ?? []).map((c) => c.serial);
  if (sns.join() !== Array.from(sel.options).map((o) => o.value).join()) {
    sel.innerHTML = sns.map((s) => `<option>${s}</option>`).join('');
    updateSubscriptions();
  }
}
setInterval(refreshCalibSn, 2000);
setInterval(pollCalib, 500);
async function pollCalib() {
  const sn = $('calib-sn').value; if (!sn || currentView !== 'calibration') return;
  try {
    const r = await api(`/calibration/status?sn=${encodeURIComponent(sn)}`);
    $('calib-state').textContent = r.state || 'idle';
    $('calib-prog').max = r.max_frames || 40; $('calib-prog').value = r.frames || 0;
    $('calib-text').textContent = `样本 ${r.frames}/${r.max_frames}（最少 ${r.min_frames}） · 姿态箱 ${r.pose_bins}/25 · 位置箱 ${r.pos_bins}/9` + (r.message ? ` · ${r.message}` : '');
    if (r.camera_info) $('calib-result').textContent = JSON.stringify(r.camera_info, null, 2);
  } catch { /* core 未就绪 */ }
}
$('calib-start').onclick = async () => {
  const board = { squares_x: +$('calib-sx').value, squares_y: +$('calib-sy').value, square_len_m: +$('calib-sq').value, marker_len_m: +$('calib-mk').value, dictionary: $('calib-dict').value };
  try { await api('/calibration/intrinsics', { method: 'POST', body: JSON.stringify({ sn: $('calib-sn').value, board }) }); }
  catch (e) { alert('标定启动失败：' + e.message); }
};
$('calib-cancel').onclick = () => api('/calibration/cancel', { method: 'POST', body: JSON.stringify({ sn: $('calib-sn').value }) }).catch(() => {});

// ---------------- SLAM ----------------
const trail = [];
function renderSlamText() {
  const s = slamState || {};
  $('slam-mode').textContent = s.mode || '-';
  $('slam-tags').textContent = s.tags ?? 0; $('slam-gated').textContent = s.gated ?? 0; $('slam-unknown').textContent = s.unknown_tag ?? 0;
  const p = slamPose?.pose;
  if (p) {
    $('slam-pose').textContent = `x ${fmt(p.x, 2)}  y ${fmt(p.y, 2)}  z ${fmt(p.z, 2)}  (q ${fmt(p.qx, 2)} ${fmt(p.qy, 2)} ${fmt(p.qz, 2)} ${fmt(p.qw, 2)})`;
    const st = slamPose.pos_std; $('slam-std').textContent = st ? st.map((v) => fmt(v, 3)).join(' / ') : '-';
    trail.push([p.x, p.y]); if (trail.length > 600) trail.shift();
  }
}
$('slam-reset').onclick = () => api('/slam/actions/reset', { method: 'POST', body: '{}' });
$('slam-reloc').onclick = () => api('/slam/actions/relocalize', { method: 'POST' }).catch(() => {});
let slamMap = null;
setInterval(async () => { if (currentView === 'slam') { try { slamMap = (await api('/slam/map')).map; } catch { slamMap = null; } } }, 3000);
async function drawSlam() {
  const cv = $('slam-canvas'), ctx = cv.getContext('2d');
  ctx.clearRect(0, 0, cv.width, cv.height);
  const tags = slamMap?.tags || [];
  const pts = tags.map((t) => [t.x, t.y]).concat(trail.length ? trail : [[0, 0]]);
  let minX = -1, maxX = 1, minY = -1, maxY = 1;
  for (const [x, y] of pts) { minX = Math.min(minX, x); maxX = Math.max(maxX, x); minY = Math.min(minY, y); maxY = Math.max(maxY, y); }
  const pad = 0.5; minX -= pad; minY -= pad; maxX += pad; maxY += pad;
  const s = Math.min(cv.width / (maxX - minX), cv.height / (maxY - minY));
  const ox = (cv.width - (maxX - minX) * s) / 2, oy = (cv.height - (maxY - minY) * s) / 2;
  const tx = (x) => (x - minX) * s + ox, ty = (y) => cv.height - ((y - minY) * s + oy);
  ctx.font = '11px system-ui';
  for (const t of tags) { ctx.fillStyle = '#ffb020'; ctx.fillRect(tx(t.x) - 6, ty(t.y) - 6, 12, 12); ctx.fillStyle = '#8a96a3'; ctx.fillText(String(t.id), tx(t.x) + 8, ty(t.y) + 4); }
  if (trail.length > 1) { ctx.strokeStyle = '#4fb3ff'; ctx.lineWidth = 2; ctx.beginPath(); trail.forEach(([x, y], i) => (i ? ctx.lineTo(tx(x), ty(y)) : ctx.moveTo(tx(x), ty(y)))); ctx.stroke(); }
  const p = slamPose?.pose;
  if (p) {
    const yaw = Math.atan2(2 * (p.qw * p.qz + p.qx * p.qy), 1 - 2 * (p.qy * p.qy + p.qz * p.qz));
    ctx.save(); ctx.translate(tx(p.x), ty(p.y)); ctx.rotate(-yaw);
    ctx.fillStyle = '#3ddc84'; ctx.beginPath(); ctx.moveTo(12, 0); ctx.lineTo(-8, -7); ctx.lineTo(-8, 7); ctx.closePath(); ctx.fill(); ctx.restore();
    const st = slamPose.pos_std;
    if (st) { ctx.strokeStyle = 'rgba(77,179,255,.6)'; ctx.beginPath(); ctx.ellipse(tx(p.x), ty(p.y), Math.max(4, st[0] * s), Math.max(4, st[1] * s), 0, 0, Math.PI * 2); ctx.stroke(); }
  }
}

// ---------------- 配置 ----------------
let cfgRev = 0;
async function loadConfig() {
  try {
    $('cfg-editor').value = await (await fetch('/api/v1/config.yaml')).text();
    const r = await fetch('/api/v1/config'); cfgRev = +(r.headers.get('ETag') || 0);
    $('cfg-rev').textContent = cfgRev;
    $('cfg-status').textContent = '';
    const h = await api('/config/history');
    $('cfg-history').innerHTML = (h.revisions || []).map((v) => `<button onclick="loadHistory(${v})">${v}${v === cfgRev ? ' ✓' : ''}</button>`).join(' ') || '<span class="hint">无历史</span>';
  } catch (e) { $('cfg-status').textContent = '加载失败：' + e.message; }
}
window.loadHistory = (rev) => { $('cfg-status').textContent = `历史版本 ${rev}：从 config/history/${rev}.yaml 复制内容到编辑器后保存即可回滚`; };
$('cfg-reload').onclick = loadConfig;
$('cfg-save').onclick = async () => {
  const text = $('cfg-editor').value;
  try {
    const isJson = text.trimStart().startsWith('{');
    const r = await fetch('/api/v1/config', { method: 'PUT', headers: { 'Content-Type': isJson ? 'application/json' : 'text/yaml', 'If-Match': String(cfgRev) }, body: text });
    const j = await r.json();
    if (r.ok) { $('cfg-status').textContent = `已保存 rev ${j.revision}，${j.applied ? '已下发 core' : '下发失败：' + (j.error || '')}`; await loadConfig(); }
    else $('cfg-status').textContent = `${r.status}：${j.error || ''}`;
  } catch (e) { $('cfg-status').textContent = '保存失败：' + e.message; }
};
loadConfig();
poll();
