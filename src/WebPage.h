#pragma once
// The dashboard page served by WebUi.cpp. Talks to /api/state, /api/settings,
// /api/show and /update.

#include <pgmspace.h>

static const char WEB_PAGE[] PROGMEM = R"html(<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Ultimate Clock</title>
<style>
  :root { --bg:#0e0f13; --card:#181a21; --line:#272a33; --text:#e8e9ed; --dim:#8b8f9c; --accent:#3ec7e0; --bad:#ff6b6b; }
  * { box-sizing:border-box; }
  body { margin:0; background:var(--bg); color:var(--text); font:15px/1.45 system-ui,-apple-system,Segoe UI,Roboto,sans-serif; }
  main { max-width:560px; margin:0 auto; padding:16px; }
  h1 { font-size:18px; font-weight:600; margin:4px 0 14px; letter-spacing:.02em; }
  h2 { font-size:13px; font-weight:600; color:var(--dim); text-transform:uppercase; letter-spacing:.08em; margin:0 0 10px; }
  section { background:var(--card); border:1px solid var(--line); border-radius:12px; padding:14px 16px; margin-bottom:12px; }
  .time { font-size:44px; font-weight:300; font-variant-numeric:tabular-nums; line-height:1.1; }
  .date { color:var(--dim); margin-bottom:12px; }
  .grid { display:grid; grid-template-columns:repeat(auto-fit,minmax(120px,1fr)); gap:8px 16px; }
  .stat span { display:block; color:var(--dim); font-size:12px; }
  .stat b { font-weight:500; font-variant-numeric:tabular-nums; }
  .row { display:flex; align-items:center; justify-content:space-between; gap:12px; padding:8px 0; }
  .row + .row { border-top:1px solid var(--line); }
  input[type=range] { width:100%; accent-color:var(--accent); }
  input[type=text] { flex:1; min-width:0; background:var(--bg); color:var(--text); border:1px solid var(--line); border-radius:8px; padding:8px 10px; font:inherit; }
  button { background:var(--line); color:var(--text); border:0; border-radius:8px; padding:8px 12px; font:inherit; cursor:pointer; }
  button.primary { background:var(--accent); color:#00151a; font-weight:600; }
  button:disabled { opacity:.5; cursor:default; }
  .seg { display:inline-flex; background:var(--bg); border:1px solid var(--line); border-radius:8px; padding:2px; }
  .seg button { background:none; padding:6px 12px; }
  .seg button.on { background:var(--line); }
  .pattern { display:flex; align-items:center; gap:10px; padding:7px 0; }
  .pattern + .pattern { border-top:1px solid var(--line); }
  .pattern label { flex:1; display:flex; align-items:center; gap:10px; cursor:pointer; }
  .pattern input { width:18px; height:18px; accent-color:var(--accent); }
  .pattern.current label { color:var(--accent); }
  .note { color:var(--dim); font-size:13px; margin:6px 0 0; }
  .msg { font-size:13px; margin-top:8px; min-height:1.2em; }
  .msg.bad { color:var(--bad); }
  progress { width:100%; height:8px; accent-color:var(--accent); margin-top:10px; }
  .offline { color:var(--bad); }
</style>
</head>
<body>
<main>
  <h1>Ultimate Clock</h1>

  <section>
    <div class="time" id="time">--:--</div>
    <div class="date" id="date">Connecting&hellip;</div>
    <div class="grid">
      <div class="stat"><span>Pattern</span><b id="pattern">-</b></div>
      <div class="stat"><span>Drawing</span><b id="fps">-</b></div>
      <div class="stat"><span>Panel refresh</span><b id="refresh">-</b></div>
      <div class="stat"><span>Up for</span><b id="uptime">-</b></div>
      <div class="stat"><span>WiFi signal</span><b id="rssi">-</b></div>
      <div class="stat"><span>Free memory</span><b id="heap">-</b></div>
      <div class="stat"><span>Weather</span><b id="weather">-</b></div>
    </div>
  </section>

  <section>
    <h2>Display</h2>
    <div class="row" style="display:block">
      <div style="display:flex;justify-content:space-between"><span>Brightness</span><span id="brightnessValue"></span></div>
      <input type="range" id="brightness" min="10" max="255">
      <p class="note">Very low settings lose the dimmest colours.</p>
    </div>
    <div class="row">
      <span>Time format</span>
      <div class="seg"><button id="h12">12 hour</button><button id="h24">24 hour</button></div>
    </div>
    <div class="row">
      <span>Minute change</span>
      <div class="seg"><button id="styleTetris">Falling blocks</button><button id="styleSand">Sand</button></div>
    </div>
    <div class="row">
      <span>Digit colours</span>
      <div style="display:flex;gap:8px;align-items:center">
        <input type="color" id="digitColour" hidden style="width:40px;height:32px;border:0;background:none;padding:0">
        <select id="digitTheme" style="background:var(--bg);color:var(--text);border:1px solid var(--line);border-radius:8px;padding:7px 8px;font:inherit"></select>
      </div>
    </div>
    <div class="row">
      <input type="text" id="timezone" placeholder="Europe/London" list="zones" autocomplete="off" spellcheck="false">
      <button id="saveTimezone">Set timezone</button>
    </div>
    <datalist id="zones">
      <option>Europe/London</option><option>Europe/Dublin</option><option>Europe/Paris</option>
      <option>Europe/Berlin</option><option>Europe/Madrid</option><option>America/New_York</option>
      <option>America/Chicago</option><option>America/Denver</option><option>America/Los_Angeles</option>
      <option>Australia/Sydney</option><option>Asia/Tokyo</option><option>Asia/Kolkata</option>
    </datalist>
    <div class="msg" id="displayMsg"></div>
  </section>

  <section>
    <h2>Location</h2>
    <div class="row">
      <input type="text" id="latitude" inputmode="decimal" placeholder="Latitude, e.g. 51.5">
      <input type="text" id="longitude" inputmode="decimal" placeholder="Longitude, e.g. -0.13">
      <button id="saveLocation">Set</button>
    </div>
    <div class="msg" id="locationMsg"></div>
    <p class="note">For the Sky pattern's sun, moon and stars, and the weather. Find yours by right-clicking a spot in Google Maps. Weather data by <a href="https://open-meteo.com/" style="color:var(--accent)">Open-Meteo.com</a>.</p>
  </section>

  <section>
    <div style="display:flex;justify-content:space-between;align-items:center;margin-bottom:10px">
      <h2 style="margin:0">Patterns</h2>
      <button class="primary" id="demo">Show off</button>
    </div>
    <div id="patterns"></div>
    <p class="note">Ticked patterns take turns, one per minute. "Show" switches to that pattern now and keeps it through the next minute if that's less than 20 seconds away. "Show off" plays a two-minute tour of the best ones, each with a random digit theme.</p>
  </section>

  <section>
    <h2>Firmware</h2>
    <div class="row" style="padding-top:0">
      <input type="file" id="firmware" accept=".bin">
      <button class="primary" id="upload" disabled>Upload</button>
    </div>
    <progress id="progress" max="100" value="0" hidden></progress>
    <div class="msg" id="firmwareMsg"></div>
    <p class="note">Use <code>.pio/build/esp-wrover-kit/firmware.bin</code> from a PlatformIO build. Running: <span id="version">-</span></p>
  </section>
</main>

<script>
const $ = id => document.getElementById(id);
let state = null, filled = false;

function post(url, data) {
  return fetch(url, { method:'POST', body:new URLSearchParams(data) })
    .then(r => r.json().catch(() => ({ ok:r.ok, error:'HTTP ' + r.status })));
}

function say(el, text, bad) { el.textContent = text; el.className = 'msg' + (bad ? ' bad' : ''); }

function duration(s) {
  const d = Math.floor(s / 86400), h = Math.floor(s % 86400 / 3600), m = Math.floor(s % 3600 / 60);
  return d ? d + 'd ' + h + 'h' : h ? h + 'h ' + m + 'm' : m + 'm ' + (s % 60) + 's';
}

function render() {
  $('time').textContent = state.time;
  $('date').textContent = state.date;
  $('date').classList.remove('offline');
  $('pattern').textContent = state.pattern;
  $('fps').textContent = state.fps + ' frames/s';
  $('refresh').textContent = state.imagesPerSec + ' images/s';
  $('uptime').textContent = duration(state.uptime);
  $('rssi').textContent = state.rssi + ' dBm';
  $('heap').textContent = Math.round(state.freeHeap / 1024) + ' KB';
  $('version').textContent = state.firmware;
  $('h12').classList.toggle('on', state.twelveHour);
  $('h24').classList.toggle('on', !state.twelveHour);
  $('demo').textContent = state.demo ? 'Stop' : 'Show off';
  $('styleTetris').classList.toggle('on', state.clockStyle === 0);
  $('styleSand').classList.toggle('on', state.clockStyle === 1);

  const themes = $('digitTheme');
  if (themes.options.length !== state.themes.length) {
    themes.innerHTML = '';
    state.themes.forEach((name, i) => themes.add(new Option(name, i)));
  }
  if (document.activeElement !== themes) themes.value = state.digitTheme;
  $('digitColour').hidden = state.themes[state.digitTheme] !== 'Colour';
  if (document.activeElement !== $('digitColour')) $('digitColour').value = state.digitColour.toLowerCase();

  const w = state.weather;
  $('weather').textContent = w.valid
    ? w.description + ', ' + Math.round(w.temperature) + '°C' + (w.ageSeconds > 1800 ? ' (old)' : '')
    : 'Waiting…';

  if (!filled) { // don't fight the user while they're editing
    $('brightness').value = state.brightness;
    $('brightnessValue').textContent = state.brightness;
    $('timezone').value = state.timezone;
    $('latitude').value = state.latitude;
    $('longitude').value = state.longitude;
    filled = true;
  }

  const list = $('patterns');
  if (list.children.length !== state.patterns.length) {
    list.innerHTML = '';
    state.patterns.forEach((p, i) => {
      const row = document.createElement('div');
      row.className = 'pattern';
      row.innerHTML = '<label><input type="checkbox"><span></span></label><button>Show</button>';
      row.querySelector('span').textContent = p.name;
      row.querySelector('input').onchange = saveEnabled;
      row.querySelector('button').onclick = () => post('/api/show', { pattern:i });
      list.appendChild(row);
    });
  }
  state.patterns.forEach((p, i) => {
    const row = list.children[i];
    row.classList.toggle('current', i === state.patternIndex);
    row.querySelector('input').checked = p.enabled;
  });
}

function refresh() {
  fetch('/api/state').then(r => r.json()).then(s => { state = s; render(); })
    .catch(() => { $('date').textContent = 'Clock not responding'; $('date').classList.add('offline'); });
}

function saveEnabled() {
  let mask = 0;
  [...$('patterns').children].forEach((row, i) => { if (row.querySelector('input').checked) mask |= 1 << i; });
  post('/api/settings', { patterns: mask >>> 0 }).then(refresh);
}

let brightnessTimer;
$('brightness').oninput = e => {
  $('brightnessValue').textContent = e.target.value;
  clearTimeout(brightnessTimer);
  brightnessTimer = setTimeout(() => post('/api/settings', { brightness:e.target.value }), 150);
};
$('h12').onclick = () => post('/api/settings', { twelveHour:1 }).then(refresh);
$('h24').onclick = () => post('/api/settings', { twelveHour:0 }).then(refresh);
$('demo').onclick = () => post('/api/demo', { on: state && state.demo ? 0 : 1 }).then(refresh);
$('digitTheme').onchange = e => post('/api/settings', { digitTheme:e.target.value }).then(refresh);
let colourTimer;
$('digitColour').oninput = e => {
  clearTimeout(colourTimer);
  colourTimer = setTimeout(() => post('/api/settings', { digitColour:e.target.value }), 150);
};
$('styleTetris').onclick = () => post('/api/settings', { clockStyle:0 }).then(refresh);
$('styleSand').onclick = () => post('/api/settings', { clockStyle:1 }).then(refresh);
$('saveTimezone').onclick = () => {
  say($('displayMsg'), 'Looking up timezone…');
  post('/api/settings', { timezone:$('timezone').value }).then(r => {
    say($('displayMsg'), r.ok ? 'Timezone set.' : r.error, !r.ok);
    refresh();
  });
};

$('saveLocation').onclick = () => {
  post('/api/settings', { latitude:$('latitude').value, longitude:$('longitude').value }).then(r => {
    say($('locationMsg'), r.ok ? 'Location set. Fetching the weather there…' : r.error, !r.ok);
    refresh();
  });
};

$('firmware').onchange = () => { $('upload').disabled = !$('firmware').files.length; };
$('upload').onclick = () => {
  const file = $('firmware').files[0];
  if (!file || !confirm('Upload ' + file.name + '? The clock goes dark for about 20 seconds, then restarts.')) return;
  const form = new FormData();
  form.append('firmware', file);
  const xhr = new XMLHttpRequest();
  $('progress').hidden = false;
  $('upload').disabled = true;
  xhr.upload.onprogress = e => { if (e.lengthComputable) $('progress').value = e.loaded / e.total * 100; };
  xhr.onload = () => {
    let r = {}; try { r = JSON.parse(xhr.responseText); } catch (e) {}
    if (xhr.status === 200 && r.ok) {
      say($('firmwareMsg'), 'Uploaded. Restarting…');
      const wait = setInterval(() => fetch('/api/state').then(() => { clearInterval(wait); location.reload(); }).catch(() => {}), 3000);
    } else {
      say($('firmwareMsg'), r.error || 'Upload failed (HTTP ' + xhr.status + '). The clock is restarting.', true);
    }
  };
  xhr.onerror = () => say($('firmwareMsg'), 'Upload failed: lost connection to the clock.', true);
  xhr.open('POST', '/update');
  xhr.send(form);
};

refresh();
setInterval(refresh, 2000);
</script>
</body>
</html>
)html";
