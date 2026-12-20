/* ============================================================
 * EdgeGuard 姿态异常检测系统 · Web 客户端
 * 纯前端单页：原生 JS + Canvas，零第三方依赖，双击 index.html 即可运行
 * 模拟数据逻辑严格对齐 can-B板/Hardware/ml_model.c 的真实阈值
 * ============================================================ */
(function () {
  'use strict';

  /* ---------------- 与 ml_model.c 一致的阈值（切勿改动，保持一致） ---------------- */
  var TILT_H_LIMIT = 4000;          // 水平分量 sqrt(ax²+ay²) 阈值
  var STATIC_VAR_LIMIT = 500000;    // 中轻震动 gy/gx 方差阈值
  var SHAKE_VAR_HARD = 30000000;    // 猛晃一票否决 gy 方差阈值
  var GY_MEAN_TILT_LIMIT = 500;     // 最近6帧陀螺仪均值（单向净转动）阈值
  var RECENT_WINDOW = 6;
  var ML_WINDOW_SIZE = 20;

  /* ---------------- 场景模拟器（平放 / 慢速倾斜 / 快速倾斜 / 猛晃） ---------------- */
  // 每个场景：六轴的目标均值 + 各通道噪声标准差（用于产生对应量级的方差）
  var SCENES = {
    normal:     { ax: 180,  ay: -240, az: 18700, gx: 0,    gy: 0,   gz: 0,
                  noise: { ax: 40, ay: 40, az: 100, gx: 3, gy: 3, gz: 3 } },
    tilt_slow:  { ax: 180,  ay: 6400, az: 18500, gx: 400,  gy: 0,   gz: 0,
                  noise: { ax: 50, ay: 200, az: 150, gx: 150, gy: 150, gz: 80 } },
    tilt_fast:  { ax: 200,  ay: 3200, az: 18400, gx: 1200, gy: 800, gz: 100,
                  noise: { ax: 300, ay: 1500, az: 400, gx: 2800, gy: 2800, gz: 600 } },
    shake:      { ax: 0,    ay: 0,    az: 18700, gx: 0,    gy: 0,   gz: 0,
                  noise: { ax: 6000, ay: 6000, az: 4000, gx: 12000, gy: 12000, gz: 9000 } }
  };
  var CHANNELS = ['ax', 'ay', 'az', 'gx', 'gy', 'gz'];
  var STATUS_TEXT = { OK: '正常 OK', TILT: '倾斜 TILT', SHK: '晃动 SHK' };
  var SUBTYPE_TEXT = { OK: 'NORMAL', TILT: 'TILT', SHK: 'SHAKE' };
  var STATUS_COLOR = { OK: '#3fb950', TILT: '#d29922', SHK: '#f85149' };

  /* ---------------- 全局状态 ---------------- */
  var state = {
    connected: true,
    scene: 'normal',
    cur: { ax: 180, ay: -240, az: 18700, gx: 0, gy: 0, gz: 0 }, // 当前目标均值（缓动逼近场景目标）
    window: [],            // 20 帧滑窗（环形）
    series: {},            // 各通道最近 120 个采样值（实时曲线用）
    status: 'OK',          // OK / TILT / SHK
    history: [],           // 历史记录
    alerts: [],            // 告警（pending + done）
    controls: [],          // 控制指令日志
    boundDevice: null,     // 绑定的设备号
    sampleMs: 50,          // 采样周期
    lastCmdTime: {},       // 指令防抖时间戳
    histPage: 1
  };
  CHANNELS.forEach(function (c) { state.series[c] = []; });

  /* ---------------- DOM 引用 ---------------- */
  function $(id) { return document.getElementById(id); }
  var el = {
    connStatus: $('conn-status'), clock: $('clock'), offlineBar: $('offline-bar'),
    gauge: $('gauge'), statusText: $('status-text'), statusSubtype: $('status-subtype'),
    realtimeChart: $('realtime-chart'), chSelect: $('ch-select'),
    freq: document.querySelector('.freq'),
    alertBadge: $('alert-badge'),
    histTable: $('hist-table').querySelector('tbody'), histPager: $('hist-pager'),
    histChart: $('hist-chart'), histEmpty: $('hist-empty'),
    alertTable: $('alert-table').querySelector('tbody'), alertEmpty: $('alert-empty'),
    alertDoneTable: $('alert-done-table').querySelector('tbody'), alertDoneEmpty: $('alert-done-empty'),
    ctrlTable: $('ctrl-table').querySelector('tbody'), ctrlEmpty: $('ctrl-empty'),
    bindStatus: $('bind-status'), loginTip: $('login-tip')
  };
  var gaugeCtx = el.gauge.getContext('2d');
  var rtCtx = el.realtimeChart.getContext('2d');
  var histCtx = el.histChart.getContext('2d');

  /* ---------------- 工具 ---------------- */
  function gauss() { // Box-Muller 高斯噪声
    var u = 0, v = 0;
    while (u === 0) u = Math.random();
    while (v === 0) v = Math.random();
    return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * v);
  }
  function pad(n) { return n < 10 ? '0' + n : '' + n; }
  function fmtTime(d) {
    return d.getFullYear() + '-' + pad(d.getMonth() + 1) + '-' + pad(d.getDate()) +
      ' ' + pad(d.getHours()) + ':' + pad(d.getMinutes()) + ':' + pad(d.getSeconds());
  }
  function mean(arr) { if (!arr.length) return 0; var s = 0; for (var i = 0; i < arr.length; i++) s += arr[i]; return s / arr.length; }
  function variance(arr) {
    if (arr.length < 2) return 0;
    var m = mean(arr), s = 0;
    for (var i = 0; i < arr.length; i++) s += (arr[i] - m) * (arr[i] - m);
    return s / arr.length;
  }

  /* ---------------- 特征计算（对齐 extract_features） ---------------- */
  function computeFeatures() {
    var w = state.window;
    if (w.length < ML_WINDOW_SIZE) return null;
    var gy = w.map(function (f) { return f.gy; });
    var gx = w.map(function (f) { return f.gx; });
    var recent = w.slice(w.length - RECENT_WINDOW);
    var rax = mean(recent.map(function (f) { return f.ax; }));
    var ray = mean(recent.map(function (f) { return f.ay; }));
    var rgx = mean(recent.map(function (f) { return f.gx; }));
    var rgy = mean(recent.map(function (f) { return f.gy; }));
    return {
      gyvar: variance(gy),
      gxvar: variance(gx),
      rh2: rax * rax + ray * ray,
      rgx: rgx, rgy: rgy
    };
  }

  /* ---------------- 分类（对齐 heuristic_classify 判定顺序） ---------------- */
  function classify(f) {
    if (f.gyvar > SHAKE_VAR_HARD) return 'SHK';               // 1. 猛晃一票否决
    if (f.rh2 > TILT_H_LIMIT * TILT_H_LIMIT ||                // 2. 倾斜（条件A：已斜到位）
        f.rgx > GY_MEAN_TILT_LIMIT || f.rgx < -GY_MEAN_TILT_LIMIT || // 条件B：单向净转动
        f.rgy > GY_MEAN_TILT_LIMIT || f.rgy < -GY_MEAN_TILT_LIMIT)
      return 'TILT';
    if (f.gyvar > STATIC_VAR_LIMIT || f.gxvar > STATIC_VAR_LIMIT) return 'SHK'; // 3. 中轻震动
    return 'OK';                                             // 4. 正常
  }

  /* ---------------- 生成一帧模拟采样 ---------------- */
  function sampleFrame() {
    var sc = SCENES[state.scene];
    var frame = {};
    CHANNELS.forEach(function (c) {
      state.cur[c] += (sc[c] - state.cur[c]) * 0.15; // 向场景目标平滑逼近
      frame[c] = Math.round(state.cur[c] + gauss() * sc.noise[c]);
    });
    return frame;
  }

  /* ---------------- 仪表盘绘制 ---------------- */
  function drawGauge(status) {
    var c = gaugeCtx, W = 240, H = 240, cx = 120, cy = 120, r = 88;
    c.clearRect(0, 0, W, H);
    var color = STATUS_COLOR[status];
    var start = Math.PI * 0.75, end = start + Math.PI * 1.5;
    // 背景弧
    c.beginPath(); c.lineWidth = 14; c.strokeStyle = '#2d333b'; c.arc(cx, cy, r, start, end); c.stroke();
    // 三段刻度：OK(绿) TILT(黄) SHK(红)
    var seg = [{ s: 0.75, e: 1.25, col: '#3fb950' }, { s: 1.25, e: 1.75, col: '#d29922' }, { s: 1.75, e: 2.25, col: '#f85149' }];
    seg.forEach(function (s) {
      c.beginPath(); c.lineWidth = 6; c.strokeStyle = s.col; c.arc(cx, cy, r + 12, Math.PI * s.s, Math.PI * s.e); c.stroke();
    });
    // 指针
    var angleMap = { OK: 0.75, TILT: 1.5, SHK: 2.25 };
    var ang = Math.PI * angleMap[status];
    var px = cx + Math.cos(ang) * (r - 26), py = cy + Math.sin(ang) * (r - 26);
    c.beginPath(); c.lineWidth = 5; c.strokeStyle = color; c.moveTo(cx, cy); c.lineTo(px, py); c.stroke();
    c.beginPath(); c.fillStyle = color; c.arc(cx, cy, 7, 0, 2 * Math.PI); c.fill();
  }

  /* ---------------- 折线图绘制 ---------------- */
  function drawLine(canvas, ctx, data, color, fillArea) {
    var W = canvas.width, H = canvas.height;
    ctx.clearRect(0, 0, W, H);
    // 网格
    ctx.strokeStyle = '#21262d'; ctx.lineWidth = 1;
    for (var i = 0; i <= 4; i++) { var y = (H - 20) * i / 4 + 10; ctx.beginPath(); ctx.moveTo(0, y); ctx.lineTo(W, y); ctx.stroke(); }
    if (!data || data.length < 2) return;
    var min = Math.min.apply(null, data), max = Math.max.apply(null, data);
    var range = (max - min) || 1;
    ctx.beginPath(); ctx.strokeStyle = color; ctx.lineWidth = 2; ctx.lineJoin = 'round';
    data.forEach(function (v, i) {
      var x = i / (data.length - 1) * W;
      var y = H - 10 - (v - min) / range * (H - 30);
      i === 0 ? ctx.moveTo(x, y) : ctx.lineTo(x, y);
    });
    ctx.stroke();
    // 端点标注
    var lastV = data[data.length - 1], lastY = H - 10 - (lastV - min) / range * (H - 30);
    ctx.fillStyle = color; ctx.font = '11px monospace'; ctx.fillText(Math.round(lastV), W - 70, lastY - 6);
  }

  /* ---------------- 实时曲线 ---------------- */
  function drawRealtime() {
    var ch = el.chSelect.value;
    drawLine(el.realtimeChart, rtCtx, state.series[ch], STATUS_COLOR[state.status]);
  }

  /* ---------------- 历史趋势曲线（画 ay，随倾斜最明显） ---------------- */
  function drawHistChart(rows) {
    var data = rows.map(function (r) { return r.ay; });
    drawLine(el.histChart, histCtx, data, '#2f81f7');
  }

  /* ---------------- 更新实时 UI ---------------- */
  function updateRealtime(f) {
    // 六轴卡片
    CHANNELS.forEach(function (c) { $('v-' + c).textContent = state.window.length ? state.window[state.window.length - 1][c] : 0; });
    if (f) {
      $('f-gyvar').textContent = Math.round(f.gyvar);
      $('f-gxvar').textContent = Math.round(f.gxvar);
      $('f-rh2').textContent = Math.round(f.rh2);
      $('f-rgx').textContent = Math.round(f.rgx);
      $('f-rgy').textContent = Math.round(f.rgy);
    }
    // 状态
    el.statusText.textContent = STATUS_TEXT[state.status];
    el.statusText.className = 'status-text status-' + state.status.toLowerCase();
    el.statusSubtype.textContent = '子类型：' + SUBTYPE_TEXT[state.status];
    drawGauge(state.status);
    drawRealtime();
  }

  /* ---------------- 历史记录 ---------------- */
  function pushHistory(f, status) {
    var frame = state.window[state.window.length - 1];
    var now = new Date();
    state.history.push({
      t: now.getTime(), time: fmtTime(now), status: status,
      ax: frame.ax, ay: frame.ay, az: frame.az,
      gx: frame.gx, gy: frame.gy, gz: frame.gz,
      gyvar: Math.round(f.gyvar)
    });
    if (state.history.length > 2000) state.history.shift();
  }

  function pushAlert(status) {
    var now = new Date();
    var type = status === 'TILT' ? '倾斜告警' : '晃动告警';
    var f = computeFeatures();
    var detail = status === 'TILT'
      ? ('水平分量²=' + Math.round(f.rh2) + ' (> ' + (TILT_H_LIMIT * TILT_H_LIMIT) + ')')
      : ('gy方差=' + Math.round(f.gyvar) + ' (> ' + (status === 'SHK' && f.gyvar > SHAKE_VAR_HARD ? SHAKE_VAR_HARD : STATIC_VAR_LIMIT) + ')');
    state.alerts.unshift({
      id: Date.now() + Math.random(), time: fmtTime(now), type: type,
      detail: detail, status: 'pending', handleTime: null, handleMethod: null
    });
    updateAlertBadge();
    renderAlerts();
  }

  function updateAlertBadge() {
    var n = state.alerts.filter(function (a) { return a.status === 'pending'; }).length;
    el.alertBadge.textContent = n;
  }

  /* ---------------- 渲染 ---------------- */
  function renderAlerts() {
    var pending = state.alerts.filter(function (a) { return a.status === 'pending'; });
    var done = state.alerts.filter(function (a) { return a.status === 'done'; });
    el.alertEmpty.classList.toggle('hidden', pending.length > 0);
    el.alertDoneEmpty.classList.toggle('hidden', done.length > 0);
    el.alertTable.innerHTML = pending.map(function (a) {
      var tag = a.type.indexOf('倾斜') >= 0 ? 'tag-tilt' : 'tag-shk';
      return '<tr><td>' + a.time + '</td><td><span class="tag ' + tag + '">' + a.type + '</span></td>' +
        '<td>' + a.detail + '</td>' +
        '<td><button class="btn" data-confirm="' + a.id + '">确认处理</button></td></tr>';
    }).join('');
    el.alertDoneTable.innerHTML = done.map(function (a) {
      var tag = a.type.indexOf('倾斜') >= 0 ? 'tag-tilt' : 'tag-shk';
      return '<tr><td>' + a.time + '</td><td><span class="tag ' + tag + '">' + a.type + '</span></td><td>' +
        (a.handleMethod || '人工确认') + ' @ ' + (a.handleTime || '') + '</td></tr>';
    }).join('');
  }

  function renderControls() {
    el.ctrlEmpty.classList.toggle('hidden', state.controls.length > 0);
    el.ctrlTable.innerHTML = state.controls.map(function (c) {
      var cls = c.status === '已完成' ? 'tag-done' : 'tag-pending';
      return '<tr><td>' + c.time + '</td><td>' + c.cmdName + '</td>' +
        '<td><span class="tag ' + cls + '">' + c.status + '</span></td>' +
        '<td>' + (c.doneTime || '—') + '</td><td>' + (c.latency || '—') + '</td></tr>';
    }).join('');
  }

  function renderHistory(rows) {
    el.histEmpty.classList.toggle('hidden', rows.length > 0);
    var page = state.histPage, size = 20;
    var pages = Math.max(1, Math.ceil(rows.length / size));
    if (page > pages) page = pages;
    var slice = rows.slice((page - 1) * size, page * size);
    el.histTable.innerHTML = slice.map(function (r) {
      var tag = r.status === 'OK' ? 'tag-ok' : (r.status === 'TILT' ? 'tag-tilt' : 'tag-shk');
      return '<tr><td>' + r.time + '</td><td><span class="tag ' + tag + '">' + r.status + '</span></td>' +
        '<td>' + r.ax + '</td><td>' + r.ay + '</td><td>' + r.az + '</td>' +
        '<td>' + r.gx + '</td><td>' + r.gy + '</td><td>' + r.gz + '</td></tr>';
    }).join('');
    el.histPager.innerHTML = Array.from({ length: pages }, function (_, i) {
      return '<button class="' + (i + 1 === page ? 'active' : '') + '" data-page="' + (i + 1) + '">' + (i + 1) + '</button>';
    }).join('');
    drawHistChart(rows);
  }

  /* ---------------- 主循环（每 50ms 一帧） ---------------- */
  var frameTick = 0;
  function tick() {
    if (!state.connected) return; // 断线时不采集
    var frame = sampleFrame();
    state.window.push(frame);
    if (state.window.length > ML_WINDOW_SIZE) state.window.shift();
    CHANNELS.forEach(function (c) {
      state.series[c].push(frame[c]);
      if (state.series[c].length > 120) state.series[c].shift();
    });

    var f = computeFeatures();
    if (f) {
      var newStatus = classify(f);
      // 状态切换：异常告警 + 记录历史
      if (newStatus !== state.status) {
        if (newStatus !== 'OK') pushAlert(newStatus);
        state.status = newStatus;
      }
      frameTick++;
      if (frameTick % 20 === 0) pushHistory(f, state.status); // 每 1 秒记一条历史
    }
    updateRealtime(f);
  }

  /* ---------------- 时钟 ---------------- */
  function updateClock() {
    el.clock.textContent = fmtTime(new Date());
  }

  /* ---------------- 断线 / 重连模拟 ---------------- */
  var reconnectTimer = null;
  function simulateDisconnect() {
    if (!state.connected) return;
    state.connected = false;
    el.connStatus.textContent = '● 已断开';
    el.connStatus.className = 'conn conn-off';
    el.offlineBar.classList.remove('hidden');
    el.offlineBar.textContent = '⚠ 设备连接已断开，正在自动重连中…';
    clearTimeout(reconnectTimer);
    reconnectTimer = setTimeout(function () {
      el.connStatus.textContent = '● 重连中';
      el.connStatus.className = 'conn conn-bad';
      setTimeout(function () {
        state.connected = true;
        el.connStatus.textContent = '● 已连接';
        el.connStatus.className = 'conn conn-ok';
        el.offlineBar.classList.add('hidden');
      }, 1000);
    }, 1500);
  }

  /* ---------------- 远程控制指令 ---------------- */
  function sendCommand(cmdId, cmdName, onDone) {
    // 防抖：500ms 内重复点击忽略
    var now = Date.now();
    if (state.lastCmdTime[cmdId] && now - state.lastCmdTime[cmdId] < 500) return;
    state.lastCmdTime[cmdId] = now;

    var rec = { time: fmtTime(new Date()), cmdName: cmdName, status: '执行中', doneTime: null, latency: null };
    state.controls.unshift(rec);
    renderControls();

    var latency = 50 + Math.floor(Math.random() * 150); // 模拟 50~200ms 执行时延
    setTimeout(function () {
      rec.status = '已完成';
      rec.doneTime = fmtTime(new Date());
      rec.latency = latency + 'ms';
      renderControls();
      if (onDone) onDone();
    }, latency);
  }

  /* ---------------- 导出 CSV ---------------- */
  function exportCSV(rows) {
    if (!rows.length) { alert('暂无数据可导出'); return; }
    var head = '时间,姿态,ax,ay,az,gx,gy,gz,gyvar\n';
    var body = rows.map(function (r) {
      return [r.time, r.status, r.ax, r.ay, r.az, r.gx, r.gy, r.gz, r.gyvar].join(',');
    }).join('\n');
    var blob = new Blob(['\ufeff' + head + body], { type: 'text/csv;charset=utf-8' });
    var a = document.createElement('a');
    a.href = URL.createObjectURL(blob);
    a.download = 'history_' + Date.now() + '.csv';
    a.click();
    URL.revokeObjectURL(a.href);
  }

  /* ---------------- 事件绑定 ---------------- */
  function bindEvents() {
    // Tab 切换
    document.querySelectorAll('.tab').forEach(function (t) {
      t.addEventListener('click', function () {
        document.querySelectorAll('.tab').forEach(function (x) { x.classList.remove('active'); });
        document.querySelectorAll('.panel').forEach(function (x) { x.classList.remove('active'); });
        t.classList.add('active');
        $('tab-' + t.dataset.tab).classList.add('active');
        if (t.dataset.tab === 'history') renderHistory(state.history); // 切到历史页时刷新
        if (t.dataset.tab === 'alerts') renderAlerts();
      });
    });

    // 场景切换
    document.querySelectorAll('.scene').forEach(function (b) {
      b.addEventListener('click', function () {
        document.querySelectorAll('.scene').forEach(function (x) { x.classList.remove('active'); });
        b.classList.add('active');
        state.scene = b.dataset.scene;
      });
    });

    // 曲线通道选择
    el.chSelect.addEventListener('change', drawRealtime);

    // 历史查询
    $('btn-query').addEventListener('click', function () {
      var start = $('hist-start').value, end = $('hist-end').value;
      var rows = state.history.filter(function (r) {
        var t = r.t;
        if (start && t < new Date(start).getTime()) return false;
        if (end && t > new Date(end).getTime()) return false;
        return true;
      });
      state.histPage = 1;
      renderHistory(rows);
    });
    $('btn-export').addEventListener('click', function () {
      exportCSV(state.history);
    });
    el.histPager.addEventListener('click', function (e) {
      if (e.target.dataset.page) { state.histPage = parseInt(e.target.dataset.page); $('btn-query').click(); }
    });

    // 告警确认（事件委托）
    el.alertTable.addEventListener('click', function (e) {
      var btn = e.target.closest('[data-confirm]');
      if (!btn) return;
      var id = btn.dataset.confirm;
      var a = state.alerts.find(function (x) { return String(x.id) === id; });
      if (a) { a.status = 'done'; a.handleTime = fmtTime(new Date()); a.handleMethod = '人工确认'; updateAlertBadge(); renderAlerts(); }
    });

    // 远程控制
    document.querySelectorAll('.ctrl-btn').forEach(function (b) {
      b.addEventListener('click', function () {
        var cmd = b.dataset.cmd;
        var name = b.textContent;
        sendCommand(cmd, name, function () {
          if (cmd === 'clear-alert') {
            state.alerts.forEach(function (a) { if (a.status === 'pending') { a.status = 'done'; a.handleTime = fmtTime(new Date()); a.handleMethod = '远程清除'; } });
            updateAlertBadge(); renderAlerts();
          } else if (cmd === 'sample-50ms') { state.sampleMs = 50; el.freq.textContent = '刷新 20Hz'; }
          else if (cmd === 'sample-100ms') { state.sampleMs = 100; el.freq.textContent = '刷新 10Hz'; }
          else if (cmd === 'reboot') { simulateDisconnect(); }
        });
      });
    });

    // 设备管理
    $('btn-login').addEventListener('click', function () {
      var u = $('login-user').value || 'admin';
      el.loginTip.textContent = '登录成功（' + u + '）· 演示环境';
      el.loginTip.style.color = '#3fb950';
    });
    $('btn-bind').addEventListener('click', function () {
      var id = $('device-id').value.trim();
      if (!id) { el.bindStatus.textContent = '请输入设备编号'; return; }
      state.boundDevice = id;
      el.bindStatus.textContent = '当前设备：已绑定 ' + id;
      el.bindStatus.style.color = '#3fb950';
    });
    $('btn-unbind').addEventListener('click', function () {
      state.boundDevice = null;
      el.bindStatus.textContent = '当前设备：未绑定';
      el.bindStatus.style.color = '#d29922';
    });

    // 点击连接状态灯模拟断线/重连
    el.connStatus.addEventListener('click', simulateDisconnect);
  }

  /* ---------------- 启动 ---------------- */
  function init() {
    bindEvents();
    updateClock();
    setInterval(updateClock, 1000);
    setInterval(tick, 50);
    renderHistory(state.history);
  }

  if (document.readyState === 'loading') document.addEventListener('DOMContentLoaded', init);
  else init();
})();
