// Read Assistant 2's live simulator stream without changing its flight settings.
import fs from 'node:fs';
import crypto from 'node:crypto';
import http from 'node:http';

const archive = process.env.DJI_ASSISTANT_ASAR ||
  '/Applications/DJI Assistant 2 (Enterprise Series).app/Contents/DJIApp/app.asar';
const bytes = fs.readFileSync(archive);
const directory = JSON.parse(bytes.subarray(16, 16 + bytes.readUInt32LE(12)));
const entry = directory.files.build.files['ws.js'];
const offset = 8 + bytes.readUInt32LE(4) + Number(entry.offset);
const source = bytes.subarray(offset, offset + entry.size).toString();

function protocolKey(kind) {
  const match = source.match(new RegExp('secret_key_' + kind + '=o\\("([^"]+)"\\)'));
  if (!match) throw new Error('Assistant 2 的本地接口版本暂不兼容。');
  const decoded = match[1].split('*$').map((part, index) => {
    const encoded = unescape(part);
    let value = String.fromCharCode(encoded.charCodeAt(0) - encoded.length - (2 * index + 1));
    for (let i = 1; i < encoded.length; i++) {
      value += String.fromCharCode(encoded.charCodeAt(i) - value.charCodeAt(i - 1));
    }
    return value;
  }).join('');
  return Buffer.from(decoded);
}

const encryptKey = protocolKey('enc');
const decryptKey = protocolKey('dec');
function encode(value) {
  const cipher = crypto.createCipheriv('aes-256-cbc', encryptKey, Buffer.alloc(16));
  return Buffer.concat([cipher.update(JSON.stringify(value)), cipher.final()]).toString('base64');
}
function decode(value) {
  const cipher = crypto.createDecipheriv('aes-256-cbc', decryptKey, Buffer.alloc(16));
  return JSON.parse(Buffer.concat([cipher.update(Buffer.from(value, 'base64')), cipher.final()]).toString());
}

let general, simulator, device, sessionId, frame, updatedAt = 0;
function clearSimulator() {
  frame = null;
  updatedAt = 0;
  device = null;
  sessionId = null;
  const previous = simulator;
  simulator = null;
  previous?.close();
}

function connectSimulator(candidate) {
  if (candidate.DEVICE_TYPE !== 'pm440' || simulator || !candidate.FILE) return;
  device = candidate.FILE;
  sessionId = crypto.randomUUID();
  const socket = new WebSocket('ws://127.0.0.1:19870/controller/simulator/' + encodeURIComponent(device));
  simulator = socket;
  socket.onopen = () => socket.send(encode({SEQ: 913701, CMD: 'init'}));
  socket.onmessage = event => {
    if (socket !== simulator) return;
    try {
      const value = decode(event.data);
      if (value.EVENT === 'lite_simulator_running_status_change' && !value.RUNNING) {
        frame = null;
        updatedAt = 0;
        sessionId = crypto.randomUUID();
        return;
      }
      if (value.EVENT !== 'sim_state' || value.ProductType !== 46) return;
      const fields = ['Time', 'WorldX', 'WorldY', 'WorldZ', 'WorldLatitude', 'WorldLongitude', 'Yaw'];
      if (!fields.every(key => Number.isFinite(value[key]))) return;
      if (frame && performance.now() - updatedAt >= 500) sessionId = crypto.randomUUID();
      if (frame && value.Time <= frame.Time) {
        if (value.Time < frame.Time) sessionId = crypto.randomUUID();
        else return;
      }
      frame = value;
      updatedAt = performance.now();
    } catch {
      frame = null;
      updatedAt = 0;
      sessionId = crypto.randomUUID();
    }
  };
  const disconnected = () => {
    if (socket !== simulator) return;
    clearSimulator();
    general?.close();
  };
  socket.onerror = disconnected;
  socket.onclose = disconnected;
}

function connectAssistant() {
  const socket = new WebSocket('ws://127.0.0.1:19870/general');
  general = socket;
  socket.onmessage = event => {
    try {
      const value = decode(event.data);
      if (value.EVENT === 'device_arrival') connectSimulator(value);
      if (value.EVENT === 'device_removed' && value.FILE === device) clearSimulator();
    } catch { clearSimulator(); }
  };
  socket.onerror = () => { clearSimulator(); socket.close(); };
  socket.onclose = () => {
    clearSimulator();
    if (general === socket) setTimeout(connectAssistant, 1000);
  };
}

http.createServer((request, response) => {
  if (request.method !== 'GET' || request.url !== '/state') {
    response.writeHead(404).end();
    return;
  }
  const age = performance.now() - updatedAt;
  const ready = Boolean(frame && age < 500 && simulator?.readyState === WebSocket.OPEN);
  const value = {
    ready, reason: ready ? 'ready' : 'assistant_simulator_unavailable',
    aircraft: 'pm440', session_id: ready ? sessionId : null, age_ms: Math.round(age),
    state: ready ? {
      time: frame.Time, x_m: frame.WorldX, y_m: frame.WorldY, height_m: frame.WorldZ,
      latitude_deg: frame.WorldLatitude, longitude_deg: frame.WorldLongitude,
      yaw_deg: frame.Yaw, flying: frame.FlyingState !== 0, motors_running: frame.MotorStarted !== 0,
    } : null,
  };
  response.writeHead(200, {'Content-Type': 'application/json', 'Cache-Control': 'no-store'});
  response.end(JSON.stringify(value));
}).listen(18106, '127.0.0.1');
connectAssistant();
console.log('Assistant 2 simulation status bridge listening on 127.0.0.1:18106');
