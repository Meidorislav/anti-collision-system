'use strict';
const $ = (id) => document.getElementById(id);
const text = (id, value) => {
  if ($(id).textContent !== value) $(id).textContent = value;
};
const fmt = (n, k = 3) => (n == null ? '—' : n.toFixed(k).replace('.', ','));
const metres = (n) => (n == null ? '—' : fmt(n) + ' м');
const faults = {
  encoder: 'Неисправность энкодера',
  pair: 'Обрыв инверсной пары',
  silence: 'Нет отсчётов энкодера',
  pose: 'Отказ датчика штропов',
  old_pose: 'Зависание показаний штропов',
  feedback: 'Нет отклика выхода',
  brake: 'Отказ тормоза при блокировке',
  selftest: 'Ошибка самотеста при сбросе',
};
const hazards = (mask) =>
  ['Нижняя граница', 'Верхняя граница', 'Запретная зона', 'Балкон']
    .filter((_, i) => mask & (1 << i))
    .join(' + ') || '—';
const clock = (tick) => {
  const centis = Math.floor((tick * 100) / 32);
  const two = (n) => String(n).padStart(2, '0');
  return (
    two(Math.floor(centis / 6000)) + ':' + two(Math.floor(centis / 100) % 60) + '.' + two(centis % 100)
  );
};
let state,
  notice,
  lastLog,
  editing = false,
  commands = Promise.resolve(),
  busy = 0;
function warn(msg) {
  text('toast', msg);
  $('toast').hidden = false;
  clearTimeout(notice);
  notice = setTimeout(() => ($('toast').hidden = true), 3500);
}
function offline() {
  text('link', 'Нет связи со стендом');
  $('link').className = 'lamp bad';
  $('banner').className = 'alarm';
  text('lock', 'Данные устарели');
  text('reason', 'Проверьте запуск стенда');
  document.querySelectorAll('button,input,select').forEach((el) => (el.disabled = true));
}
async function request(body) {
  let res;
  try {
    res = await fetch(body ? '/api/control' : '/api/state', {
      ...(body && {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(body),
      }),
      signal: AbortSignal.timeout(4500),
    });
  } catch {
    offline();
    return;
  }
  const data = await res.json();
  if (!res.ok) {
    warn(data.error);
    return;
  }
  if (body || !busy) render(data);
}
function send(op, value) {
  busy++;
  commands = commands
    .then(() => request({ op, value }))
    .catch((e) => warn(e.message))
    .finally(() => busy--);
}
async function poll() {
  try {
    if (!busy) await request();
  } catch {
    offline();
  }
  setTimeout(poll, 90);
}
for (const tab of document.querySelectorAll('nav button')) {
  tab.onclick = () => {
    document.querySelectorAll('article').forEach((a) => (a.hidden = a.id !== tab.dataset.tab));
    document.querySelectorAll('nav button').forEach((b) => b.classList.toggle('selected', b === tab));
    if (state) draw(state);
  };
}
for (const [name, label] of Object.entries(faults)) {
  const el = document.createElement('label');
  el.textContent = label;
  const input = document.createElement('input');
  input.id = name;
  input.type = 'checkbox';
  input.onchange = () => send('fault', { name, on: input.checked });
  el.append(input);
  $('switches').append(el);
}
for (let i = 0; i < 5; i++) {
  const label = document.createElement('label');
  label.textContent = 'Точка ' + i;
  const input = $('start').cloneNode();
  input.id = 'z' + i;
  input.min = '0';
  label.append(input);
  $('points').append(label);
}
for (const btn of document.querySelectorAll('[data-h]')) {
  btn.onclick = () => {
    $('start').value = btn.dataset.h;
  };
}
$('config').onsubmit = (e) => {
  e.preventDefault();
  send('scene', {
    height: +$('start').value,
    zones: Array.from({ length: 5 }, (_, i) => +$('z' + i).value),
  });
};
for (const op of ['ack', 'stop', 'bind', 'step', 'heal', 'skip', 'restart'])
  $(op).onclick = () => send(op);
$('pause').onclick = () => send('pause', !state.paused);
$('speed').onchange = () => send('speed', +$('speed').value.replace('×', ''));
$('reset').onclick = () => send(!state.a.bound ? 'bind' : 'reset');
$('up').onclick = () => send('drive', +$('rate').value);
$('down').onclick = () => send('drive', -$('rate').value);
$('rate').oninput = () => text('rateOut', fmt(+$('rate').value, 1) + ' м/с');
$('rate').oninput();
$('rate').onchange = () => {
  if (state.cmd) send('drive', Math.sign(state.cmd) * +$('rate').value);
};
$('zero').onclick = () => send('pose', [0, 0, 0]);
const axes = ['left', 'right', 'extend'];
for (const id of axes) {
  $(id).oninput = () => {
    editing = true;
    text(id + 'Out', id === 'extend' ? fmt(+$(id).value, 2) + ' м' : $(id).value + '°');
  };
  $(id).onchange = () => {
    editing = false;
    send(
      'pose',
      axes.map((key) => +$(key).value),
    );
  };
  $(id).onblur = () => {
    editing = false;
  };
}
document.addEventListener('keydown', (e) => {
  if (e.code === 'Escape' && !e.repeat && state) send('stop');
});

function render(s) {
  const a = s.a,
    lost = s.linkError,
    blocked = !!a.blocked,
    bound = !!a.bound;
  if (!state || s.session !== state.session) {
    $('start').value = s.h.toFixed(3);
    s.zones.forEach((v, i) => ($('z' + i).value = v));
  }
  if ($('lock').textContent === 'Данные устарели')
    document.querySelectorAll('button,input,select').forEach((el) => (el.disabled = false));
  state = s;
  text('link', lost ? 'QEMU отключён' : 'QEMU подключён');
  $('link').className = 'lamp ' + (lost ? 'bad' : 'ok');
  text('clock', clock(a.tick));
  text('pause', s.paused ? '▶ Пуск' : 'Ⅱ Пауза');
  $('step').disabled = !s.paused || !!lost;
  $('pause').disabled = !!lost;
  $('speed').selectedIndex = [0.5, 1, 2, 4].indexOf(s.factor);
  text(
    'area',
    a.status !== 'OK'
      ? 'Нет оценки'
      : ['За границами', 'Участок 0–1', 'Зона 1–3', 'Участок 3–4'][a.area],
  );
  text('actual', metres(s.h));
  text('motion', s.paused ? 'Пауза' : s.v > 0 ? '↑ Подъём' : s.v < 0 ? '↓ Спуск' : 'Останов');
  text('height', fmt(a.height));
  text('velocity', fmt(a.velocity));
  const usable = a.status === 'OK' && [1, 3].includes(a.area);
  const both = (down, up) => (down == null ? '—' : '↓ ' + fmt(down) + '  ↑ ' + fmt(up) + ' м');
  text('distance', both(a.down, a.up));
  text('margin', usable ? both(a.below, a.above) : '—');
  const part = ['привод', 'штроп 1', 'штроп 2', 'элеватор'][a.part];
  text('gap', a.gap == null ? '—' : part + ' · ' + metres(a.gap));
  $('gap').className = a.hazards & 8 ? 'bad' : '';
  text('request', 'Задано ' + fmt(s.cmd, 1) + ' м/с');
  let reason = 'Ожидается ручной сброс';
  if (lost) reason = 'Потеря связи · перезапустите плату';
  else if (a.interlock && (s.v || !s.feedback))
    reason = !s.feedback ? 'Выход не подтверждён' : 'Превышено время останова';
  else if (!bound) reason = 'Восстановите сигнал и привязку';
  else if (a.status !== 'OK')
    reason =
      {
        STALE: 'Данные устарели',
        SENSOR_FAULT: 'Неисправен датчик',
        CYCLE_OVERRUN: 'Пропущен цикл',
        NEED_SAMPLE: 'Ожидание отсчёта',
      }[a.status] || a.status;
  else if (a.hazards) reason = hazards(a.hazards) + (s.v ? ' · торможение' : ' · смените сценарий');
  else if (blocked && s.v) reason = 'Идёт торможение';
  else if (blocked && !s.feedback) reason = 'Ожидание отклика выхода';
  else if (!blocked) reason = 'Угроз не обнаружено';
  else if (a.first) reason = hazards(a.first) + ' · останов';
  else if (a.fault !== 'OK' || a.interlock) reason = 'Проверьте отказы и выполните сброс';
  $('banner').className = !blocked
    ? 'clear'
    : lost || a.first || a.fault !== 'OK' || a.interlock
      ? 'alarm'
      : '';
  text('lock', lost ? 'Связь потеряна' : blocked ? 'Движение заблокировано' : 'Движение разрешено');
  text('reason', reason);
  text('reset', !bound ? 'Привязать' : 'Сбросить');
  $('reset').hidden = !blocked || !!lost;
  $('reset').disabled = !!s.v || !s.feedback || !!a.hazards;
  $('bind').disabled = !blocked || !!s.v || !s.feedback || !!lost;
  for (const id of ['up', 'down', 'zero', ...axes]) $(id).disabled = blocked;
  if (blocked) editing = false;
  if (!editing)
    axes.forEach((id, i) => {
      $(id).value = s.targets[i];
      text(id + 'Out', i === 2 ? fmt(s.x, 2) + ' м' : fmt(s.angles[i], 1) + '°');
    });
  text('raw', lost ? '—' : a.raw + ' / ' + a.counts);
  text('drum', fmt(s.turns, 2) + ' об · слой ' + s.layer);
  text('feedback', lost ? '—' : (blocked ? 'ВКЛ' : 'ВЫКЛ') + ' / ' + (s.feedback ? 'ВКЛ' : 'ВЫКЛ'));
  $('feedback').className = a.interlock ? 'bad' : '';
  text('bound', lost ? '—' : bound ? 'Есть' : 'Потеряна');
  text('halt', lost ? '—' : s.v ? (blocked ? 'Не подтверждён' : 'Идёт движение') : 'Подтверждён');
  $('halt').className = blocked && s.v ? 'bad' : '';
  $('ack').hidden = !!lost || s.ack || !(a.first || a.fault !== 'OK' || a.interlock);
  text('state', a.status);
  text('first', hazards(a.first));
  text('fault', a.fault === 'OK' ? '—' : a.fault);
  for (const name in faults) $(name).checked = s.faults.includes(name);
  text('amount', s.faults.length ? String(s.faults.length) : '');
  const key = JSON.stringify(s.log);
  if (lastLog !== key) {
    lastLog = key;
    $('log').replaceChildren(
      ...s.log.map(([session, tick, event, trip]) => {
        const row = document.createElement('div'),
          t = document.createElement('span');
        t.textContent = session + ' / ' + clock(tick);
        if (trip) t.className = 'warn';
        row.append(
          t,
          event.replace(/· (\w+)$/, (all, name) => (faults[name] ? '· ' + faults[name] : all)),
        );
        return row;
      }),
    );
  }
  text('detail', 'STM32F405 · USART1 · 32 Гц · PID ' + s.pid + ' · такт ' + a.tick);
  draw(s);
}

const mint = '#51dfcb',
  gold = '#f8bf68',
  muted = '#91a8ba',
  red = '#ff858b',
  grid = '#273845';
function canvas(id) {
  const el = $(id),
    w = el.clientWidth,
    h = el.clientHeight,
    d = window.devicePixelRatio || 1;
  if (el.width !== Math.round(w * d) || el.height !== Math.round(h * d)) {
    el.width = Math.round(w * d);
    el.height = Math.round(h * d);
  }
  const c = el.getContext('2d');
  c.setTransform(d, 0, 0, d, 0, 0);
  c.clearRect(0, 0, w, h);
  function line(x, y, r, b, color = grid, width = 1, dash = []) {
    c.strokeStyle = color;
    c.lineWidth = width;
    c.setLineDash(dash);
    c.beginPath();
    c.moveTo(x, y);
    c.lineTo(r, b);
    c.stroke();
  }
  function box(x, y, width, height, color) {
    c.fillStyle = color;
    c.fillRect(x, y, width, height);
  }
  function label(msg, x, y, color = muted, align = 'left', size = 11) {
    c.fillStyle = color;
    c.font = '500 ' + size + 'px -apple-system, sans-serif';
    c.textAlign = align;
    c.textBaseline = 'middle';
    c.fillText(msg, x, y);
  }
  function wheel(x, y, r, color) {
    c.fillStyle = color;
    c.beginPath();
    c.arc(x, y, r, 0, 2 * Math.PI);
    c.fill();
  }
  return { w, h, c, line, box, label, wheel };
}
function drawRig(s) {
  const { w, h, c, line, box, label, wheel } = canvas('mast');
  const scale = (h - 42) / 46,
    y = (m) => h - 18 - (m + 3.3) * scale;
  const mid = w * 0.51,
    dx = Math.min(24, w * 0.055),
    x = mid + s.x * dx;
  const floor = y(0),
    cap = y(41),
    drive = y(s.h);
  const a = s.a,
    z = s.zones;
  const left = 64,
    right = w - 25;
  for (let i = left; i <= right; i += 20) line(i, 18, i, floor, '#1b2b38');
  for (let i = 0; i <= 41; i++) line(left, y(i), right, y(i), i % 5 ? '#182632' : grid);
  for (const [low, high, tint] of [
    [0, 1, '#52d7b209'],
    [1, 3, '#ff61611c'],
    [3, 4, '#52d7b209'],
  ])
    box(left, y(z[high]), right - left, y(z[low]) - y(z[high]), tint);
  c.save();
  c.beginPath();
  c.rect(left, y(z[3]), right - left, y(z[1]) - y(z[3]));
  c.clip();
  for (let i = -h; i < w; i += 10) line(i, 0, i + h, h, '#fa858513');
  c.restore();
  for (const sign of [-1, 1]) {
    const col = (f) => mid + sign * w * (0.14 + 0.15 * f);
    for (let i = 0; i < 12; i++) {
      const lo = cap + ((floor - cap) * i) / 12,
        hi = cap + ((floor - cap) * (i + 1)) / 12;
      const a = col(i / 12),
        b = col((i + 1) / 12),
        t = sign * 16;
      line(a, lo, b, hi, '#486073', 2);
      line(a + t, lo, b + t, hi, '#40586a', 2);
      line(a, lo, b + t, hi, '#334d61', 1.5);
      line(a + t, lo, b, hi, '#334d61', 1.5);
      line(a, lo, a + t, lo, '#506c80', 2);
    }
    box(col(1) - 13 + sign * 7, floor - 3, 26, 6, '#71889b');
  }
  line(left, cap - 8, left, floor, '#496171');
  for (let i = 0; i <= 40; i++) line(left - (i % 5 ? 3 : 7), y(i), left, y(i), '#567182');
  label('H, м', 18, cap - 5);
  for (let i = 0; i < 5; i++) {
    const cy = y(z[i]),
      color = i === 0 || i === 4 ? muted : red;
    line(left, cy, right, cy, color, 1, [3, 5]);
    box(11, cy - 8, 16, 16, i === 0 || i === 4 ? '#283c4c' : '#472a34');
    label(i, 19, cy, color, 'center');
    label(+z[i].toFixed(2), 54, cy, color, 'right');
  }
  const edge = mid + dx * 1.55,
    end = mid + dx * 4;
  box(edge, y(21.5), end - edge, 3, '#e29487');
  box(edge, y(21.5) + 3, end - edge, 3 * scale - 3, '#553c44');
  for (let i = edge; i < end - 10; i += 10) line(i, y(18.5), i + 10, y(21.5), '#a16a6b', 1.5);
  line(edge, y(22.8), end, y(22.8), '#ee9d98', 2);
  for (let i = edge; i <= end; i += 10) line(i, y(21.5), i, y(22.8), '#ee9d98', 1.5);
  label('Балкон', end + 3, y(20.1), '#ffb4ad', 'left', 11);
  const top = Math.min(cap, drive - 36);
  box(mid - w * 0.14 - 20, top - 5, w * 0.28 + 40, 7, '#506c80');
  for (let i = -2; i <= 2; i++) {
    line(mid + i * 5, top, x + i * 4, drive - 18, '#8fa6b6', 1.1);
    wheel(mid + i * 7, top, 3.8, '#a4bac8');
    wheel(mid + i * 7, top, 1.7, '#223542');
  }
  box(x - 12, drive - 24, 24, 9, '#7190a4');
  for (let i = -1; i <= 1; i++) wheel(x + i * 7, drive - 20, 2.4, '#273b50');
  line(x, drive - 15, x, drive - 6, '#92aebe', 4);
  if (a.status === 'OK') {
    const hi = y(s.h + a.up + 0.02),
      lo = y(s.h - a.down - 0.02);
    line(x - 25, hi, x - 25, lo, gold, 2);
    line(x - 29, hi, x - 21, hi, gold, 2);
    line(x - 29, lo, x - 21, lo, gold, 2);
  }
  const tips = s.angles.map((angle, i) => {
    const t = (angle * Math.PI) / 180,
      start = x + (i ? 7 : -7),
      tx = start + 3 * dx * Math.sin(t),
      ty = y(s.h - 3 * Math.cos(t));
    line(start, drive, tx, ty, gold, 2.5);
    wheel(tx, ty, 3, gold);
    return [tx, ty];
  });
  line(...tips[0], ...tips[1], gold, 5);
  box(x - 15, drive - 8, 30, 16, '#163d41');
  box(x - 13, drive - 7, 26, 14, mint);
  box(x - 18, drive - 4, 5, 8, '#33a89e');
  box(x + 13, drive - 4, 5, 8, '#33a89e');
  for (let i = 0; i < 4; i++) box(x - 8 + i * 4, drive - 4, 2, 8, '#167971');
  const ly = Math.max(14, Math.min(h - 15, drive));
  line(x + 19, drive, w - 82, ly, mint, 1.4);
  box(w - 84, ly - 11, 78, 22, mint);
  label(metres(s.h), w - 45, ly, '#0e2429', 'center', 12);
  label('0', 51, floor, muted, 'right');
  line(left, floor, right, floor, '#8299a9', 2);
}
function draw(s) {
  drawRig(s);
  const { w, h, line, label } = canvas('plot'),
    y = (v) => h / 2 - (v * (h - 18)) / 4;
  const tx = (t) => 26 + (w - 27) * (1 + (t - s.a.tick) / 160);
  for (let i = 0; i <= 5; i++) line(tx(s.a.tick - i * 32), 7, tx(s.a.tick - i * 32), h - 7, grid);
  for (const v of [-2, 0, 2]) {
    label(v, 14, y(v), muted, 'right');
    line(25, y(v), w, y(v), v ? grid : '#475968');
  }
  let prev;
  for (const row of s.history) {
    const x = tx(row[0]);
    if (prev) {
      if (row[3] && !prev[3]) line(x, 0, x, h, red, 1.5, [3, 3]);
      for (const i of [1, 2])
        if (row[i] != null && prev[i] != null)
          line(
            tx(prev[0]),
            y(prev[i]),
            x,
            y(row[i]),
            i === 1 ? gold : mint,
            i === 1 ? 3 : 1.75,
            i === 1 ? [] : [3, 2],
          );
    }
    prev = row;
  }
  if ($('board').hidden) return;
  const chart = canvas('signal'),
    data = s.lines,
    step = (chart.w - 67) / data.length;
  for (let i = 0; i < 4; i++) {
    const cy = 16 + 27 * i,
      bit = [0, 2, 1, 3][i],
      color = i < 2 ? mint : gold;
    chart.label(['A', 'Ā', 'B', 'B̅'][i], 13, cy, color, 'left', 13);
    chart.line(34, cy, chart.w - 34, cy, grid);
    let last;
    data.forEach((value, k) => {
      const x = 34 + k * step,
        v = cy + ((value >> bit) & 1 ? -7 : 7);
      if (last != null) chart.line(x, last, x, v, color, 1.5);
      chart.line(x, v, x + step, v, color, 1.5);
      last = v;
    });
    chart.label((data.at(-1) >> bit) & 1, chart.w - 17, cy, color, 'center', 13);
  }
}
window.addEventListener('resize', () => {
  if (state) draw(state);
});
poll();
