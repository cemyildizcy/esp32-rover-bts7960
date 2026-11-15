// Auto-generated embedded HTML header
#pragma once

const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!doctype html>
<html lang="tr">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>Mark 1 Rover</title>
  <link rel="icon" href="data:,">
  <style>
    :root {
      color-scheme: dark;
      font: 16px/1.5 "Inter", system-ui, sans-serif;
      --paper: #161b21;
      --line: #34404d;
      --muted: #b3bfcb;
      --accent: #ade6bd;
    }
    * { box-sizing: border-box; }
    body { margin: 0; padding: clamp(1rem, 5vw, 3rem); background: #0f1318; color: #edf2f7; }
    main { max-width: 58rem; margin: auto; }
    header { margin-bottom: 1.25rem; }
    h1 { margin: 0 0 .5rem; font-size: clamp(1.8rem, 5vw, 2.7rem); line-height: 1.15; }
    h2 { margin: 0 0 .5rem; font-size: 1.15rem; }
    p { margin: 0; }
    #status { color: var(--muted); }
    #status[data-state="ready"] { color: var(--accent); }
    #status[data-state="busy"] { color: #ffd294; }
    .grid { display: grid; grid-template-columns: repeat(2, minmax(0, 1fr)); gap: 1rem; }
    section { padding: 1.25rem; border: 1px solid var(--line); border-radius: .8rem; background: var(--paper); }
    .hint { color: var(--muted); font-size: .93rem; }
    dl { margin: .8rem 0 1rem; }
    dl div, .value { display: flex; justify-content: space-between; align-items: center; gap: .5rem; }
    dl div { padding: .35rem .55rem; border-radius: .35rem; }
    dl div[data-active] { background: #304a3b; color: #e4f9e9; }
    dd { margin: 0; white-space: nowrap; }
    kbd { display: inline-block; padding: 0 .4em; border: 1px solid #536171; border-radius: .28em; font: inherit; }
    button {
      width: 100%; padding: .55rem .8rem; font: inherit; font-weight: 650;
      border: 1px solid #a76863; border-radius: .45rem; background: #57322f; color: #fff;
      cursor: pointer;
    }
    button:hover { background: #703f3a; }
    .speed { margin-top: .85rem; }
    .value span { color: var(--accent); font-variant-numeric: tabular-nums; }
    input[type="range"] { display: block; width: 100%; height: 1.6rem; margin: .15rem 0 0; accent-color: var(--accent); cursor: pointer; }
    :focus-visible { outline: 2px solid #bde8ff; outline-offset: 4px; }
    @media (max-width: 42rem) { .grid { grid-template-columns: minmax(0, 1fr); } }
  </style>
</head>
<body>
  <main>
    <header>
      <h1>Mark 1 Rover</h1>
      <p id="status" role="status">Bağlanıyor…</p>
    </header>
    <div class="grid">
      <section aria-labelledby="driveTitle">
        <h2 id="driveTitle">Klavye</h2>
        <p class="hint">Hareket etmek için tuşu basılı tut. Bıraktığında komut kesilir.</p>
        <dl>
          <div id="driveForward"><dt>İleri</dt><dd><kbd>W</kbd> / <kbd>↑</kbd></dd></div>
          <div id="driveReverse"><dt>Geri</dt><dd><kbd>S</kbd> / <kbd>↓</kbd></dd></div>
          <div id="driveLeft"><dt>Sola dön</dt><dd><kbd>A</kbd> / <kbd>←</kbd></dd></div>
          <div id="driveRight"><dt>Sağa dön</dt><dd><kbd>D</kbd> / <kbd>→</kbd></dd></div>
        </dl>
        <button id="stop" type="button" aria-keyshortcuts="Space">Durdur · Boşluk</button>
      </section>
      <section aria-labelledby="speedTitle">
        <h2 id="speedTitle">Hız ayarları</h2>
        <p class="hint">Yüzdeler motorlara uygulanan PWM oranıdır. Ayardan çıkmak için Esc tuşuna bas.</p>
        <div class="speed">
          <label class="value" for="forward">İleri hız <span id="forwardValue" aria-hidden="true">%35</span></label>
          <input id="forward" type="range" min="0" max="100" value="35">
        </div>
        <div class="speed">
          <label class="value" for="reverse">Geri hız <span id="reverseValue" aria-hidden="true">%25</span></label>
          <input id="reverse" type="range" min="0" max="100" value="25">
        </div>
        <div class="speed">
          <label class="value" for="turn">Dönüş hızı <span id="turnValue" aria-hidden="true">%30</span></label>
          <input id="turn" type="range" min="0" max="100" value="30">
        </div>
      </section>
    </div>
  </main>
  <script>
    const status = document.getElementById('status');
    const speedInputs = ['forward', 'reverse', 'turn'].map(id => document.getElementById(id));
    const indicators = ['driveForward', 'driveReverse', 'driveLeft', 'driveRight']
      .map(id => document.getElementById(id));
    const driveCodes = new Set([
      'KeyW', 'KeyS', 'KeyA', 'KeyD', 'ArrowUp', 'ArrowDown', 'ArrowLeft', 'ArrowRight'
    ]);
    const held = new Set();
    const heartbeatMs = 100;
    const ackTimeoutMs = 350;
    const retryMs = 800;
    let socket = null;
    let pending = false;
    let sentNeutral = false;
    let ready = false;
    let dirty = true;
    let deadline;
    let retryAt = 0;

    function setStatus(state, message) {
      if (status.dataset.state === state) return;
      status.dataset.state = state;
      status.textContent = message;
    }

    function readKeyboard() {
      const forward = held.has('KeyW') || held.has('ArrowUp');
      const reverse = held.has('KeyS') || held.has('ArrowDown');
      const left = held.has('KeyA') || held.has('ArrowLeft');
      const right = held.has('KeyD') || held.has('ArrowRight');
      return {
        throttle: 100 * (Number(forward) - Number(reverse)),
        steering: 100 * (Number(right) - Number(left))
      };
    }

    function showDirection({ throttle, steering }) {
      const directions = [throttle > 0, throttle < 0, steering < 0, steering > 0];
      indicators.forEach((indicator, index) => {
        indicator.toggleAttribute('data-active', directions[index]);
      });
    }

    function clearKeys() {
      held.clear();
      showDirection(readKeyboard());
    }

    function activePage() {
      return document.visibilityState === 'visible' && document.hasFocus();
    }

    function sendCommand(heartbeat = false) {
      if (!socket || socket.readyState !== WebSocket.OPEN || pending || (!dirty && !heartbeat)) return;
      if (!activePage()) return;
      const axes = ready ? readKeyboard() : { throttle: 0, steering: 0 };
      const speeds = speedInputs.map(input => input.valueAsNumber);
      const command = Uint8Array.of(100 + axes.throttle, 100 + axes.steering, ...speeds);
      socket.send(command);
      sentNeutral = axes.throttle === 0 && axes.steering === 0;
      pending = true;
      dirty = false;
      deadline = setTimeout(connectionLost, ackTimeoutMs);
    }

    function changed() {
      dirty = true;
      showDirection(readKeyboard());
      sendCommand();
    }

    function stop() {
      ready = false;
      clearKeys();
      changed();
    }

    function disconnect() {
      const previous = socket;
      socket = null;
      clearTimeout(deadline);
      pending = false;
      ready = false;
      dirty = true;
      clearKeys();
      if (previous) previous.close();
    }

    function connectionLost() {
      disconnect();
      retryAt = performance.now() + retryMs;
      setStatus('offline', 'Bağlantı kesildi. Yeniden bağlanılıyor…');
    }

    function connect() {
      if (socket || !activePage() || performance.now() < retryAt) return;
      const protocol = location.protocol === 'https:' ? 'wss:' : 'ws:';
      const connection = new WebSocket(protocol + '//' + location.host + '/drive');
      socket = connection;
      setStatus('connecting', 'Bağlanıyor…');
      deadline = setTimeout(connectionLost, 2000);
      connection.addEventListener('open', () => {
        if (socket !== connection) return;
        clearTimeout(deadline);
        sendCommand();
      });
      connection.addEventListener('message', event => {
        if (socket !== connection || !pending) return;
        clearTimeout(deadline);
        pending = false;
        if (event.data === 'ok') {
          if (sentNeutral) ready = true;
          if (ready) setStatus('ready', 'Bağlı · Sürüşe hazır');
          sendCommand();
          return;
        }
        if (event.data === 'busy' || event.data === 'neutral') {
          ready = false;
          clearKeys();
          setStatus(event.data, event.data === 'busy' ? 'Kontrol başka bir sekmede' : 'Sürüş durdu. Tuşu bırakıp yeniden bas.');
          return;
        }
        connectionLost();
      });
      connection.addEventListener('error', () => {
        if (socket === connection) connectionLost();
      });
      connection.addEventListener('close', () => {
        if (socket === connection) connectionLost();
      });
    }

    function pause() {
      disconnect();
      setStatus('paused', 'Sürüş durdu. Bu pencereye dön.');
    }

    speedInputs.forEach(input => {
      const valueLabel = document.getElementById(input.id + 'Value');
      const refresh = () => { valueLabel.textContent = '%' + input.value; };
      refresh();
      input.addEventListener('input', () => {
        refresh();
        changed();
      });
      input.addEventListener('focus', stop);
    });
    document.getElementById('stop').addEventListener('click', stop);

    window.addEventListener('keydown', event => {
      if (event.code === 'Space') {
        event.preventDefault();
        if (!event.repeat) stop();
        return;
      }
      if (speedInputs.includes(document.activeElement)) {
        if (event.code === 'Escape') document.activeElement.blur();
        return;
      }
      if (!driveCodes.has(event.code) || event.altKey || event.ctrlKey || event.metaKey) return;
      event.preventDefault();
      if (!ready || event.repeat || held.has(event.code)) return;
      held.add(event.code);
      changed();
    });
    window.addEventListener('keyup', event => {
      if (held.delete(event.code)) changed();
    });
    window.addEventListener('blur', pause);
    window.addEventListener('focus', connect);
    window.addEventListener('pagehide', pause);
    window.addEventListener('pageshow', connect);
    document.addEventListener('visibilitychange', () => {
      if (document.visibilityState === 'hidden') pause();
      else connect();
    });
    setInterval(() => {
      if (socket) sendCommand(true);
      else connect();
    }, heartbeatMs);
    connect();
  </script>
</body>
</html>
)rawliteral";
