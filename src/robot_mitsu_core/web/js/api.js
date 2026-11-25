// api.js - OWNER: UI implementer A. The API client (docs/WEB.md section 4,
// docs/API.md sections 2-3). The exported names and signatures are FROZEN
// (B and the mock rely on them); A may replace bodies.
//
// const api = new ApiClient({ transportFactory, http });
//   transportFactory()  -> a WebSocket-like object { send, close, readyState,
//                          onopen, onmessage, onclose, onerror } - the real
//                          WebSocket by default, the mock's transport in mock mode
//   http                -> { get(path), post(path, body) } returning parsed JSON
//                          (fetch by default, the mock's fake in mock mode)
// api.connect()                         start (and keep) the connection
// api.reconnect()                       drop the socket and open a new one NOW
//                                       (after login / logout: identity is per socket)
// api.close()                           stop for good
// api.command(cmd, args?, opts?)        -> Promise<data>; rejects with ApiError
// api.stop()                            -> Promise<{stop_sent, text}>: THE stop
//                                       (WebSocket when open, POST /api/stop otherwise)
// api.on('state'|'event'|'status'|'hello'|'stale', fn) -> unsubscribe function
// api.status   'connecting' | 'open' | 'closed' | 'login_required' | 'version_mismatch'
// api.closeReason                       close-reason string of the last 1008 close ('' otherwise)
// api.hello                             data of the last `hello`, or null
// api.stale                             true while the socket is open but the state frames are overdue
//                                       (STALE_STATE_MS): what the screen shows is old. Every command
//                                       except stop / jog.stop / jog.keepalive (and the client's own
//                                       `hello`) is then refused with code 'stale' - a command must not
//                                       be queued in a socket the core is not reading and fire late.
// api.staleAgeMs()                      ms since the last state frame while stale, else 0
//
// Rules this client keeps (docs/WEB.md 4):
//   * replies are matched by id, never by their order;
//   * a command is NEVER queued while disconnected and NEVER re-sent after a
//     reconnect - a motion command must not fire late;
//   * before every connection attempt it asks GET /api/session (a browser
//     cannot see why a WebSocket upgrade failed); `login_required` stops the
//     retries until reconnect() is called;
//   * every wait is bounded: commands (timeoutMs), the session question, the
//     socket's opening, the `hello`, and the stream itself - an open socket
//     that delivers nothing for STALE_STREAM_MS is treated as lost (a pulled
//     network cable does not close a WebSocket by itself, and a panel must
//     not show a frozen robot as if it were live).
export class ApiError extends Error {
  constructor(code, text, cmd) { super(text || code); this.name = 'ApiError'; this.code = code; this.text = text || code; this.cmd = cmd; }
}

export const API_MAJOR = 1;
/** A WebSocket `stop` that is not answered within this many ms is repeated over HTTP. */
export const STOP_FALLBACK_MS = 300;
/** The core sends 20 state frames a second; nothing at all for this long = the connection is dead. */
export const STALE_STREAM_MS = 3000;
/** State frames come every 50 ms. None for this long with the socket open = what is shown is OLD: api.stale. */
export const STALE_STATE_MS = 600;
/** The only commands that are still sent while the state frames are overdue (plus the client's own `hello`). */
export const STALE_ALLOWED = ['stop', 'jog.stop', 'jog.keepalive'];
const STALE_CHECK_MS = 100;
const BACKOFF_MS = [500, 1000, 2000, 5000];
const DEFAULT_TIMEOUT_MS = 5000;
const SESSION_TIMEOUT_MS = 4000;
const OPEN_TIMEOUT_MS = 8000;
const HTTP_TIMEOUT_MS = 8000;
const STOP_HTTP_TIMEOUT_MS = 3000;

export function defaultTransportFactory() {
  const proto = location.protocol === 'https:' ? 'wss:' : 'ws:';
  return new WebSocket(`${proto}//${location.host}/ws`);
}

async function fetchJson(path, init, timeoutMs) {
  const ctl = typeof AbortController === 'function' ? new AbortController() : null;
  const timer = ctl ? setTimeout(() => ctl.abort(), timeoutMs) : null;
  try {
    const r = await fetch(path, { credentials: 'same-origin', cache: 'no-store', ...init, signal: ctl ? ctl.signal : undefined });
    let body = null;
    try { body = await r.json(); } catch (e) { body = null; }
    if (body === null || typeof body !== 'object') {
      if (r.ok) throw new Error(`${path}: the answer is not JSON`);
      body = { ok: false, error: { code: `http_${r.status}`, text: r.statusText || `HTTP ${r.status}` } };
    }
    if (!r.ok && body.error && typeof body.error === 'object') {
      const retry = parseFloat(r.headers.get('Retry-After') || '');
      if (Number.isFinite(retry)) body.error.retry_after_s = retry;
    }
    return body;
  } finally {
    if (timer) clearTimeout(timer);
  }
}

/** REST helper: JSON in, parsed JSON out. A non-2xx answer of the core is its
 *  JSON error body `{ok:false, error:{code, text}}` (docs/API.md 2); an answer
 *  that is not JSON becomes one with code `http_<status>`; a network failure
 *  or a time-out rejects. */
export const defaultHttp = {
  get(path, opts = {}) { return fetchJson(path, { method: 'GET' }, opts.timeoutMs || HTTP_TIMEOUT_MS); },
  post(path, body, opts = {}) {
    return fetchJson(path, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body || {}) },
                     opts.timeoutMs || HTTP_TIMEOUT_MS);
  },
};

const withTimeout = (promise, ms) => new Promise((resolve, reject) => {
  const timer = setTimeout(() => reject(new Error('timeout')), ms);
  promise.then((v) => { clearTimeout(timer); resolve(v); }, (e) => { clearTimeout(timer); reject(e); });
});

export class ApiClient {
  constructor({ transportFactory = defaultTransportFactory, http = defaultHttp } = {}) {
    this._factory = transportFactory;
    this.http = http;
    this._ws = null;
    this._gen = 0;                  // connection attempt counter: an attempt that is no longer the newest gives up
    this._nextId = 1;
    this._pending = new Map();      // id -> { resolve, reject, cmd, timer }
    this._handlers = { state: new Set(), event: new Set(), status: new Set(), hello: new Set(), stale: new Set() };
    this._attempt = 0;
    this._closedByUser = true;
    this._retryTimer = null;
    this._openTimer = null;
    this._watchTimer = null;
    this._lastRx = 0;
    this._lastState = 0;            // performance.now() of the last state frame (or of the open / of becoming visible)
    this._staleTimer = null;
    this.stale = false;
    this.status = 'closed';
    this.closeReason = '';
    this.hello = null;
    if (typeof document !== 'undefined') {
      // a hidden tab's timers are throttled: do not judge the stream by them, start afresh when visible again
      document.addEventListener('visibilitychange', () => { this._lastRx = Date.now(); this._lastState = performance.now(); this._checkStale(); });
    }
  }

  on(type, fn) {
    const set = this._handlers[type];
    if (!set) throw new Error(`ApiClient.on: unknown event '${type}'`);
    set.add(fn);
    return () => set.delete(fn);
  }
  _emit(type, arg) { for (const fn of [...this._handlers[type]]) { try { fn(arg); } catch (e) { console.error(e); } } }
  _setStatus(s) { if (this.status !== s) { this.status = s; this._emit('status', s); } }

  /** The state frames are overdue: socket open (also with a version mismatch), page visible, no state frame
   *  for more than STALE_STATE_MS. Measured NOW - never from a flag a late timer has not updated yet. */
  _isStale() {
    const ws = this._ws;
    if (!ws || ws.readyState !== 1 || (this.status !== 'open' && this.status !== 'version_mismatch')) return false;
    if (typeof document !== 'undefined' && document.hidden) return false;
    return performance.now() - this._lastState > STALE_STATE_MS;
  }
  _checkStale() {
    const v = this._isStale();
    if (v !== this.stale) { this.stale = v; this._emit('stale', v); }
  }
  staleAgeMs() { return this._isStale() ? performance.now() - this._lastState : 0; }

  connect() {
    if (!this._closedByUser && (this._ws || this.status === 'connecting')) return;      // already at it
    this._closedByUser = false;
    this._attempt = 0;
    this._open();
  }

  /** Drop the current socket (its control token and jog go with it) and open a new one at once. */
  reconnect() {
    this._closedByUser = false;
    this._attempt = 0;
    clearTimeout(this._retryTimer);
    this._drop('connection to the core closed');
    this._open();
  }

  close() {
    this._closedByUser = true;
    this._gen += 1;
    clearTimeout(this._retryTimer);
    this._drop('connection to the core closed');
    this._setStatus('closed');
  }

  /** Detach and close the socket (no reconnect is scheduled here) and fail what was waiting on it. */
  _drop(text) {
    clearTimeout(this._openTimer);
    clearInterval(this._watchTimer);
    this._watchTimer = null;
    clearInterval(this._staleTimer);
    this._staleTimer = null;
    const ws = this._ws;
    this._ws = null;
    this._checkStale();             // no socket: not "stale" but disconnected
    if (ws) {
      ws.onopen = ws.onmessage = ws.onclose = ws.onerror = null;
      try { ws.close(); } catch (e) { /* already closed */ }
    }
    this._failPending(text);
  }

  _failPending(text) {
    const pending = [...this._pending.values()];
    this._pending.clear();
    for (const p of pending) { clearTimeout(p.timer); p.reject(new ApiError('disconnected', text, p.cmd)); }
  }

  /** The connection is gone (closed by the peer, never opened, or silent): tidy up and try again. */
  _lost(text, ev) {
    this.closeReason = ev && ev.code === 1008 ? String(ev.reason || '') : '';
    this._drop(text);
    this._setStatus('closed');
    if (!this._closedByUser) this._scheduleReconnect();
  }

  /** Ask who we are before every (re)connect: a failed upgrade does not tell a browser why. */
  async _open() {
    const gen = ++this._gen;
    clearTimeout(this._retryTimer);
    this._setStatus('connecting');
    let session = null;
    try { session = await withTimeout(Promise.resolve().then(() => this.http.get('/api/session')), SESSION_TIMEOUT_MS); } catch (e) { session = null; }
    if (gen !== this._gen || this._closedByUser) return;
    if (session && session.login_required) { this._setStatus('login_required'); return; }   // no retry: the shell shows the form
    let ws;
    try { ws = this._factory(); } catch (e) { this._setStatus('closed'); this._scheduleReconnect(); return; }
    this._ws = ws;
    this._openTimer = setTimeout(() => { if (this._ws === ws && ws.readyState !== 1) this._lost('the core did not answer'); }, OPEN_TIMEOUT_MS);
    ws.onopen = () => {
      if (this._ws !== ws) return;
      clearTimeout(this._openTimer);
      this._attempt = 0;
      this.closeReason = '';
      this._lastRx = Date.now();
      this._lastState = performance.now();
      clearInterval(this._staleTimer);
      this._staleTimer = setInterval(() => { if (this._ws === ws) this._checkStale(); }, STALE_CHECK_MS);
      let suspect = false;
      this._watchTimer = setInterval(() => {
        if (this._ws !== ws) return;
        if (typeof document !== 'undefined' && document.hidden) { this._lastRx = Date.now(); suspect = false; return; }
        if (Date.now() - this._lastRx <= STALE_STREAM_MS) { suspect = false; return; }
        // Silent for too long. Judge it only at the NEXT tick: after a long
        // block of this page's own thread the frames are queued behind this timer.
        if (suspect) this._lost('no data from the core'); else suspect = true;
      }, 1000);
      this._setStatus('open');
      this.command('hello').then((data) => {
        if (this._ws !== ws) return;
        this.hello = data;
        if (parseInt(String(data.api).split('.')[0], 10) !== API_MAJOR) this._setStatus('version_mismatch');
        this._emit('hello', data);
      }).catch((e) => {
        if (this._ws !== ws) return;
        console.warn('hello failed', e);
        this._lost('the core did not answer hello');        // nothing works without it: start over
      });
    };
    ws.onmessage = (ev) => { if (this._ws === ws) this._onMessage(ev.data); };
    ws.onclose = (ev) => { if (this._ws === ws) this._lost('connection to the core closed', ev); };
    ws.onerror = () => {};          // a close event follows; the reason is not visible to a browser
  }

  _scheduleReconnect() {
    const delay = BACKOFF_MS[Math.min(this._attempt, BACKOFF_MS.length - 1)];
    this._attempt += 1;
    clearTimeout(this._retryTimer);
    this._retryTimer = setTimeout(() => { if (!this._closedByUser && !this._ws) this._open(); }, delay);
  }

  _onMessage(text) {
    this._lastRx = Date.now();
    let frame;
    try { frame = JSON.parse(text); } catch (e) { return; }
    if (!frame || typeof frame !== 'object') return;
    if (frame.type === 'state') {
      this._lastState = performance.now();
      if (this.stale) this._checkStale();          // live again BEFORE the frame is handed out
      this._emit('state', frame);
      return;
    }
    if (frame.type === 'event') { this._emit('event', frame); return; }
    if (frame.type === 'reply') {
      const p = this._pending.get(frame.id);
      if (!p) return;                       // replies are matched by id, never by order
      this._pending.delete(frame.id);
      clearTimeout(p.timer);
      if (frame.ok) p.resolve(frame.data && typeof frame.data === 'object' ? frame.data : {});
      else p.reject(new ApiError((frame.error && frame.error.code) || 'internal', (frame.error && frame.error.text) || 'the command failed', p.cmd));
    }
  }

  /** Send a command. opts.timeoutMs (default 5000): reject with code 'timeout' when no reply arrives.
   *  Commands are never queued while disconnected and never re-sent. */
  command(cmd, args = {}, opts = {}) {
    return new Promise((resolve, reject) => {
      const ws = this._ws;
      if (!ws || ws.readyState !== 1) { reject(new ApiError('disconnected', 'not connected to the core', cmd)); return; }
      if (this.status === 'version_mismatch' && cmd !== 'stop' && cmd !== 'jog.stop' && cmd !== 'hello') {
        reject(new ApiError('version_mismatch', 'UI and core versions do not match - reload', cmd)); return;
      }
      if (cmd !== 'hello' && !STALE_ALLOWED.includes(cmd) && this._isStale()) {
        this._checkStale();
        reject(new ApiError('stale', 'no data from the core - the command was not sent', cmd)); return;
      }
      const id = this._nextId++;
      const timer = setTimeout(() => {
        if (this._pending.delete(id)) reject(new ApiError('timeout', `no reply to ${cmd}`, cmd));
      }, opts.timeoutMs > 0 ? opts.timeoutMs : DEFAULT_TIMEOUT_MS);
      this._pending.set(id, { resolve, reject, cmd, timer });
      try {
        ws.send(JSON.stringify({ id, cmd, args: args || {} }));
      } catch (e) {
        clearTimeout(timer);
        this._pending.delete(id);
        reject(new ApiError('disconnected', 'not connected to the core', cmd));
      }
    });
  }

  /** THE stop (docs/WEB.md 6): the WebSocket command when the socket is open,
   *  and POST /api/stop whenever the socket is not open or the reply is not
   *  there within STOP_FALLBACK_MS. Resolves with {stop_sent, text}; rejects
   *  only when NEITHER way got an answer - the caller then shows "STOP NOT
   *  SENT - use the E-stop". */
  stop() {
    return new Promise((resolve, reject) => {
      let settled = false;
      let failures = 0;
      let httpStarted = false;
      const ok = (data) => { if (!settled) { settled = true; resolve(data || {}); } };
      const fail = (e) => {
        failures += 1;
        if (!settled && failures >= 2) { settled = true; reject(e instanceof ApiError ? e : new ApiError('disconnected', String((e && e.message) || e), 'stop')); }
      };
      const viaHttp = () => {
        if (httpStarted || settled) return;
        httpStarted = true;
        withTimeout(Promise.resolve().then(() => this.http.post('/api/stop', {}, { timeoutMs: STOP_HTTP_TIMEOUT_MS })), STOP_HTTP_TIMEOUT_MS + 500)
          .then((r) => (r && r.ok ? ok(r.data) : fail(new ApiError((r && r.error && r.error.code) || 'disconnected',
                                                                 (r && r.error && r.error.text) || 'STOP over HTTP failed', 'stop'))))
          .catch(fail);
      };
      if (this._ws && this._ws.readyState === 1) {
        const timer = setTimeout(viaHttp, STOP_FALLBACK_MS);
        this.command('stop', {}, { timeoutMs: 3000 }).then((d) => { clearTimeout(timer); ok(d); })
          .catch((e) => { clearTimeout(timer); viaHttp(); fail(e); });
      } else {
        failures = 1;       // the WebSocket way is not available
        viaHttp();
      }
    });
  }
}
