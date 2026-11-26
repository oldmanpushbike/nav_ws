// 界面原型：场景切换 / 视图模式 / PiP / 命名弹框
// 全部使用假数据，目的只是确认布局与交互；后续替换为 roslib 与工作台 API。

(function () {
  'use strict';

  const $  = (s, r) => (r || document).querySelector(s);
  const $$ = (s, r) => Array.from((r || document).querySelectorAll(s));

  // ═══════════ 场景切换 ═══════════
  $$('.scene').forEach(function (btn) {
    btn.addEventListener('click', function () {
      const id = btn.dataset.scene;
      $$('.scene').forEach(function (b) {
        const on = b === btn;
        b.classList.toggle('is-active', on);
        b.setAttribute('aria-selected', on ? 'true' : 'false');
      });
      $$('.scene-panel').forEach(function (p) {
        p.classList.toggle('is-active', p.dataset.panel === id);
      });
    });
  });

  // ═══════════ 视图模式：点云 / 栅格 / 叠加 ═══════════
  const svgCloud = $('#svg-cloud');
  const svgGrid  = $('#svg-grid');

  $$('.seg-btn').forEach(function (b) {
    b.addEventListener('click', function () {
      const mode = b.dataset.view;
      $$('.seg-btn').forEach(x => x.classList.toggle('is-on', x === b));

      svgCloud.style.display = (mode === 'grid') ? 'none' : '';
      svgGrid.style.display  = (mode === 'cloud') ? 'none' : '';

      // 叠加模式下点云变淡
      svgCloud.style.opacity = (mode === 'both') ? '.55' : '1';

      // 对应图层组高亮，无关的变灰
      $$('.lg[data-for]').forEach(function (g) {
        const f = g.dataset.for;
        const related = mode === 'both' || f === mode;
        g.classList.toggle('is-dim', !related);
      });
    });
  });

  // 生成模拟点云（静态地图 + 实时扫描）
  function makeCloud(host, n, cx, cy, rx, ry, jitter) {
    const ns = 'http://www.w3.org/2000/svg';
    for (let i = 0; i < n; i++) {
      const a = Math.random() * Math.PI * 2;
      const r = Math.pow(Math.random(), 0.6);
      const x = cx + Math.cos(a) * rx * r + (Math.random() - .5) * jitter;
      const y = cy + Math.sin(a) * ry * r + (Math.random() - .5) * jitter;
      const c = document.createElementNS(ns, 'circle');
      c.setAttribute('cx', x.toFixed(1));
      c.setAttribute('cy', y.toFixed(1));
      c.setAttribute('r', (Math.random() * 1.1 + 0.5).toFixed(2));
      host.appendChild(c);
    }
  }
  // 房间轮廓：用密集点勾边，模拟墙面点云
  function outline(host, x, y, w, h, n) {
    const ns = 'http://www.w3.org/2000/svg';
    const per = 2 * (w + h);
    for (let i = 0; i < n; i++) {
      let d = Math.random() * per, px, py;
      if (d < w)            { px = x + d;             py = y; }
      else if (d < w + h)   { px = x + w;             py = y + (d - w); }
      else if (d < 2*w + h) { px = x + w - (d - w - h); py = y + h; }
      else                  { px = x;                 py = y + h - (d - 2*w - h); }
      const c = document.createElementNS(ns, 'circle');
      c.setAttribute('cx', (px + (Math.random()-.5)*3).toFixed(1));
      c.setAttribute('cy', (py + (Math.random()-.5)*3).toFixed(1));
      c.setAttribute('r', (Math.random()*1.2+0.4).toFixed(2));
      host.appendChild(c);
    }
  }

  const staticHost = $('#static-cloud');
  outline(staticHost, 130, 110, 560, 290, 2600);
  // 内部隔断
  outline(staticHost, 380, 110, 0, 150, 500);
  outline(staticHost, 380, 300, 130, 0, 400);

  const liveHost = $('#live-cloud');
  outline(liveHost, 540, 160, 120, 110, 700);

  // ═══════════ 栅格地图模拟 ═══════════
  (function buildGrid() {
    const ns = 'http://www.w3.org/2000/svg';
    const host = $('#grid-cells');
    const cell = 16, x0 = 130, y0 = 110, cols = 35, rows = 18;

    for (let r = 0; r < rows; r++) {
      for (let c = 0; c < cols; c++) {
        const x = x0 + c * cell, y = y0 + r * cell;
        // 房间内部：可通行（绿）
        const inside = (c > 0 && r > 0 && c < cols - 1 && r < rows - 1);
        // 中间隔断
        const wall1 = (Math.abs(c - 16) < 1 && r < 10);
        const wall2 = (Math.abs(r - 11) < 1 && c > 16 && c < 25);
        // 障碍物
        const obst = (c > 5 && c < 8 && r > 4 && r < 7) || (c > 26 && c < 30 && r > 12 && r < 15);

        const rc = document.createElementNS(ns, 'rect');
        rc.setAttribute('x', x + 1); rc.setAttribute('y', y + 1);
        rc.setAttribute('width', cell - 2); rc.setAttribute('height', cell - 2);
        rc.setAttribute('rx', 2);

        if (!inside) {
          rc.setAttribute('fill', '#dfe6ec');           // 外部
        } else if (wall1 || wall2) {
          rc.setAttribute('fill', 'var(--lyr-pre)');    // 预禁行
          rc.setAttribute('opacity', '.75');
        } else if (obst) {
          rc.setAttribute('fill', 'var(--lyr-occ)');    // 占据
          rc.setAttribute('opacity', '.85');
        } else if (r >= 13 && r <= 16 && c >= 18 && c <= 22) {
          rc.setAttribute('fill', 'var(--lyr-risk)');   // 风险（机器人附近）
          rc.setAttribute('opacity', '.55');
        } else {
          rc.setAttribute('fill', 'var(--lyr-trav)');   // 可通行
          rc.setAttribute('opacity', '.26');
        }
        host.appendChild(rc);
      }
    }
  })();

  // ═══════════ 局部规划器 PiP 模拟 ═══════════
  (function buildPip() {
    const ns = 'http://www.w3.org/2000/svg';

    // 占用栅格（障碍物）
    const occ = $('#pip-occ');
    const blocks = [
      [30, 40, 26, 60], [160, 30, 30, 26], [20, 100, 40, 22],
      [150, 96, 44, 30], [86, 26, 18, 18]
    ];
    blocks.forEach(function (b) {
      const r = document.createElementNS(ns, 'rect');
      r.setAttribute('x', b[0]); r.setAttribute('y', b[1]);
      r.setAttribute('width', b[2]); r.setAttribute('height', b[3]);
      r.setAttribute('rx', 2);
      r.setAttribute('fill', '#e08a3c'); r.setAttribute('opacity', '.72');
      occ.appendChild(r);
    });

    // 膨胀层
    const inf = $('#pip-inflate');
    blocks.forEach(function (b) {
      const r = document.createElementNS(ns, 'rect');
      r.setAttribute('x', b[0] - 6); r.setAttribute('y', b[1] - 6);
      r.setAttribute('width', b[2] + 12); r.setAttribute('height', b[3] + 12);
      r.setAttribute('rx', 4);
      r.setAttribute('fill', 'none');
      r.setAttribute('stroke', '#d64b4b');
      r.setAttribute('stroke-opacity', '.32');
      r.setAttribute('stroke-dasharray', '2 2');
      inf.appendChild(r);
    });

    // A* 搜索树（示意的一堆短线）
    const ast = $('#pip-astar');
    let px = 110, py = 138;
    for (let i = 0; i < 46; i++) {
      px += (Math.random() - .45) * 13;
      py -= Math.random() * 9 + 2;
      const nx = px + (Math.random() - .5) * 16;
      const ny = py - Math.random() * 10;
      if (ny < 14) break;
      const ln = document.createElementNS(ns, 'line');
      ln.setAttribute('x1', px.toFixed(1)); ln.setAttribute('y1', py.toFixed(1));
      ln.setAttribute('x2', nx.toFixed(1)); ln.setAttribute('y2', ny.toFixed(1));
      ast.appendChild(ln);
    }

    // 初始轨迹（橙色虚线，偏歪）
    $('#pip-init').setAttribute('d',
      'M 110 140 C 120 112 142 92 158 74 L 168 40');

    // 优化后 B 样条（青色，绕开障碍）
    $('#pip-bspline').setAttribute('d',
      'M 110 140 C 96 120 88 96 96 72 C 104 48 130 36 152 28');

    // 目标
    const g = $('#pip-goal');
    g.setAttribute('cx', 152); g.setAttribute('cy', 28);
  })();

  // PiP 关闭 / 放大
  const pip = $('#pip');
  const restore = $('#pip-restore');

  $('#pip-close').addEventListener('click', function () {
    pip.hidden = true;
    restore.hidden = false;
  });
  restore.addEventListener('click', function () {
    pip.hidden = false;
    restore.hidden = true;
  });
  $('#pip-expand').addEventListener('click', function () {
    pip.classList.toggle('is-expanded');
    this.textContent = pip.classList.contains('is-expanded') ? '⤡' : '⤢';
  });

  // ═══════════ 滑块数值 ═══════════
  $$('.range').forEach(function (r) {
    const out = r.parentElement.querySelector('.v');
    if (!out) return;
    const sync = () => { out.textContent = Number(r.value).toFixed(2); };
    r.addEventListener('input', sync);
    sync();
  });

  // ═══════════ 命名弹框 ═══════════
  const modal   = $('#name-modal');
  const input   = $('#name-input');
  const preview = $('#path-preview');

  function today() {
    const d = new Date();
    const p = n => String(n).padStart(2, '0');
    return d.getFullYear() + '-' + p(d.getMonth() + 1) + '-' + p(d.getDate());
  }

  function syncPreview() {
    const raw = input.value.trim();
    preview.textContent = today() + '_' + (raw || '未命名');
  }

  function openModal() {
    input.value = '';
    syncPreview();
    modal.hidden = false;
    setTimeout(() => input.focus(), 60);
  }
  function closeModal() { modal.hidden = true; }

  // 演示入口：点「结束其它录制」弹出命名框
  // （真实流程里这个按钮是「结束建图」）
  const firstGhost = $('.scene-panel[data-panel="map"] .btn.ghost');
  if (firstGhost) {
    firstGhost.textContent = '结束建图（演示命名弹框）';
    firstGhost.addEventListener('click', openModal);
  }

  input.addEventListener('input', syncPreview);
  input.addEventListener('keydown', function (e) {
    if (e.key === 'Enter')  { e.preventDefault(); confirmName(); }
    if (e.key === 'Escape') { closeModal(); }
  });
  $('#name-cancel').addEventListener('click', closeModal);
  $('#name-ok').addEventListener('click', confirmName);
  modal.addEventListener('click', function (e) { if (e.target === modal) closeModal(); });

  function confirmName() {
    const name = input.value.trim() || '未命名';
    const folder = today() + '_' + name;
    console.info('[原型] 将创建项目目录 maps/' + folder + '/');
    closeModal();
  }

  // ═══════════ 其余按钮：仅日志 ═══════════
  $$('.btn, .chip, .pip-btn, .stop-btn').forEach(function (b) {
    if (b.id === 'pip-close' || b.id === 'pip-expand') return;
    if (b === firstGhost) return;
    b.addEventListener('click', function () {
      console.info('[原型] 未接后端：' + (b.textContent || '').trim());
    });
  });
})();
