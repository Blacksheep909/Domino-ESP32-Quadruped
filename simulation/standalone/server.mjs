import {
  appendFileSync,
  createReadStream,
  existsSync,
  mkdirSync,
  readFileSync,
  statSync,
  writeFileSync,
} from "node:fs";
import { createServer } from "node:http";
import path from "node:path";
import { fileURLToPath } from "node:url";
import { WebSocketServer } from "ws";
import { isTrustedLocalRequest } from "./local-origin.mjs";

import { CrsfTransmitterHidInput } from "./boxer-hid.mjs";
import { CompanionService } from "./companion-service.mjs";
import { FirmwareService } from "./firmware-service.mjs";
import { PolicyLabService } from "./policy-lab-service.mjs";
import { FirmwareLinkCoordinator } from "./firmware-link.mjs";
import {
  clientControlIsFresh,
  hasActiveClient,
  radioInputIsFresh,
  releaseClientControl,
} from "./control-state.mjs";
import {
  validCalibrationAcknowledgement,
  validCalibrationCommand,
} from "./web/src/live-calibration-protocol.js";
import {
  validLiveGaitAcknowledgement,
  validLiveGaitCommand,
} from "./web/src/live-gait-protocol.js";
import {
  validLivePersonalityAcknowledgement,
  validLivePersonalityCommand,
} from "./web/src/live-personality-protocol.js";
import { validLiveFaceAcknowledgement, validLiveFaceCommand } from "./web/src/live-face-protocol.js";
import {
  validLiveAdapterAnnouncement,
  validLiveConnectionAcknowledgement,
  validLiveConnectionCommand,
  validLiveTelemetryPacket,
  validSessionEnvelope,
} from "./web/src/live-connection-protocol.js";
import {
  validLiveNavigationAcknowledgement,
  validLiveNavigationCommand,
} from "./web/src/live-navigation-protocol.js";
import {
  validLiveSafetyAcknowledgement,
  validLiveSafetyCommand,
  validLiveSafetyHeartbeat,
  validLiveSafetyHeartbeatAcknowledgement,
} from "./web/src/live-safety-protocol.js";
import {
  validLiveManualAuthorityAcknowledgement,
  validLiveManualAuthorityCommand,
  validLiveManualControlFrame,
} from "./web/src/live-manual-control-protocol.js";

const here = path.dirname(fileURLToPath(import.meta.url));
const repoRoot = path.resolve(process.env.DOMINO_PROJECT_ROOT || path.resolve(here, "../.."));
const distRoot = path.resolve(process.env.DOMINO_DIST_ROOT || path.join(here, "dist"));
const runtimeRoot = path.resolve(process.env.DOMINO_RUNTIME_ROOT || path.join(here, "runtime"));
const cadRoot = path.resolve(
  process.env.DOMINO_CAD_ROOT || path.join(
    repoRoot,
    "simulation",
    "urdf",
    "generated",
    "Domino_URDF_Parts_Combined_Final_description",
    "meshes",
  ),
);
const statePath = path.join(runtimeRoot, "state.json");
const stateSlotPaths = [`${statePath}.0`, `${statePath}.1`];
const controlPath = path.join(runtimeRoot, "controls.txt");
const debugStartedAt = new Date();
const debugStamp = debugStartedAt.toISOString().replaceAll(":", "-").replaceAll(".", "-");
const debugLogPath = path.join(runtimeRoot, `debug-session-${debugStamp}.jsonl`);
const port = Number(process.env.DOMINO_STANDALONE_PORT || 8770);
const maxDebugBytes = 64 * 1024 * 1024;
let appUpdateCheck = null;
// Trained Isaac Lab policies installed from Studio overlay the bundled
// src/policy_weights.h in every firmware build (see policy-lab-service.mjs).
const policyOverlayRoot = path.join(runtimeRoot, "policy-overlay");
const firmwareService = new FirmwareService({
  projectRoot: repoRoot,
  runtimeRoot,
  overlayRoot: policyOverlayRoot,
  buildRoot: process.env.DOMINO_FIRMWARE_BUILD_ROOT || repoRoot,
  onJobFinished: (job) => {
    if (job.status === "success") appUpdateCheck?.(`firmware-${job.type}-complete`);
    if (job.type === "upload") return firmwareLink.finish(job);
  },
});
const companionService = new CompanionService({
  firmwareService,
  relayUrl: `ws://127.0.0.1:${port}/control`,
  adapterEntry: path.resolve(process.env.DOMINO_COMPANION_ENTRY || path.join(here, "live-companion-adapter.mjs")),
});
const firmwareLink = new FirmwareLinkCoordinator({
  firmware: firmwareService,
  companion: companionService,
  pairedAdapter: () => {
    const record = liveAdapters.get("domino-physical-1");
    return record?.socket.liveSessionId ? {
      adapterId: "domino-physical-1", robotState: record.robotState,
      calibrationPending: [...(record.socket.livePendingRequests?.values() || [])]
        .some(request => request.kind === "calibration") || record.socket.liveCalibrationSavePending === true,
    } : null;
  },
  notify: (state) => broadcast({ type: "firmware-link-state", ...state }),
});

export function setAppUpdateCheck(checker) {
  appUpdateCheck = typeof checker === "function" ? checker : null;
}

mkdirSync(runtimeRoot, { recursive: true });
writeFileSync(
  debugLogPath,
  `${JSON.stringify({ type: "session", started_at: debugStartedAt.toISOString(), format: 1 })}\n`,
  "utf8",
);
let debugBytes = statSync(debugLogPath).size;

const channels = Array(16).fill(1500);
channels[4] = 1000;
// CRSF CH3 is the transmitter left-stick vertical and owns ride-height selection.
channels[2] = 2000;
channels[6] = 1000;
channels[7] = 1000;

function writeControls(nextChannels = channels) {
  const safeChannels = nextChannels.map((value) =>
    Math.max(1000, Math.min(2000, Math.round(Number(value) || 1500))),
  );
  writeFileSync(controlPath, `${safeChannels.join(" ")}\n`, "utf8");
}

writeControls();

let radioInput = {
  connected: false,
  name: "CRSF TRANSMITTER NOT FOUND",
  channels: null,
  axes: null,
  battery: null,
  buttonBits: 0,
  layout: null,
  updatedAt: 0,
};

const mimeTypes = {
  ".css": "text/css; charset=utf-8",
  ".html": "text/html; charset=utf-8",
  ".js": "text/javascript; charset=utf-8",
  ".json": "application/json; charset=utf-8",
  ".jsonl": "application/x-ndjson; charset=utf-8",
  ".map": "application/json; charset=utf-8",
  ".stl": "model/stl",
  ".svg": "image/svg+xml",
};

function sendFile(response, filePath) {
  if (!existsSync(filePath) || !statSync(filePath).isFile()) {
    response.writeHead(404);
    response.end("Not found");
    return;
  }
  response.writeHead(200, {
    "Cache-Control": filePath.endsWith(".stl") ? "public, max-age=3600" : "no-store",
    "Content-Type": mimeTypes[path.extname(filePath).toLowerCase()] || "application/octet-stream",
  });
  createReadStream(filePath).pipe(response);
}

function readLatestFirmwareState() {
  let latest = null;
  for (const slotPath of stateSlotPaths) {
    try {
      const candidate = JSON.parse(readFileSync(slotPath, "utf8"));
      if (!latest || Number(candidate.elapsed_ms) > Number(latest.elapsed_ms)) {
        latest = candidate;
      }
    } catch {
      // One slot may be observed while the firmware is rewriting it.
    }
  }
  return latest;
}

function sendFirmwareState(response) {
  const state = readLatestFirmwareState();
  if (!state) {
    response.writeHead(503, { "Content-Type": "application/json; charset=utf-8" });
    response.end(JSON.stringify({ error: "Firmware state unavailable" }));
    return;
  }
  response.writeHead(200, {
    "Cache-Control": "no-store",
    "Content-Type": "application/json; charset=utf-8",
  });
  response.end(JSON.stringify(state));
}

function safeJoinedPath(root, requestPath) {
  const candidate = path.resolve(root, `.${requestPath}`);
  const relative = path.relative(path.resolve(root), candidate);
  return relative === "" || (!relative.startsWith("..") && !path.isAbsolute(relative))
    ? candidate
    : null;
}

function sendJson(response, status, payload) {
  response.writeHead(status, {
    "Cache-Control": "no-store",
    "Content-Type": "application/json; charset=utf-8",
  });
  response.end(JSON.stringify(payload));
}

class RequestBodyError extends Error {
  constructor(message, statusCode = 400) {
    super(message);
    this.name = "RequestBodyError";
    this.statusCode = statusCode;
  }
}

function readJsonBody(request, limit = 32 * 1024) {
  return new Promise((resolve, reject) => {
    let body = "";
    let receivedBytes = 0;
    let settled = false;
    const fail = (error) => {
      if (settled) return;
      settled = true;
      // Drain the request after rejecting so the HTTP connection can be
      // reused, but never append more data after the limit is exceeded.
      request.resume();
      reject(error);
    };

    const declaredLength = Number(request.headers["content-length"]);
    if (Number.isFinite(declaredLength) && declaredLength > limit) {
      fail(new RequestBodyError("Request body is too large.", 413));
      return;
    }

    request.setEncoding("utf8");
    request.on("data", (chunk) => {
      if (settled) return;
      receivedBytes += Buffer.byteLength(chunk, "utf8");
      if (receivedBytes > limit) {
        fail(new RequestBodyError("Request body is too large.", 413));
        return;
      }
      body += chunk;
    });
    request.on("end", () => {
      if (settled) return;
      settled = true;
      try {
        resolve(body ? JSON.parse(body) : {});
      } catch {
        reject(new RequestBodyError("Request body must be valid JSON."));
      }
    });
    request.on("aborted", () => fail(new RequestBodyError("Request body was aborted.")));
    request.on("error", (error) => fail(error));
  });
}

async function handleFirmwareApi(request, response, url) {
  try {
    if (request.method === "GET" && url.pathname === "/api/firmware/status") {
      sendJson(response, 200, firmwareService.status());
      return;
    }
    if (request.method === "GET" && url.pathname === "/api/firmware/ports") {
      sendJson(response, 200, { ports: await firmwareService.ports() });
      return;
    }
    if (request.method === "GET" && url.pathname === "/api/firmware/file") {
      const file = firmwareService.file(url.searchParams.get("path") || "");
      sendJson(response, file ? 200 : 404, file || { error: "Firmware file not found." });
      return;
    }
    if (request.method === "POST" && url.pathname === "/api/firmware/build") {
      if (firmwareLink.busy) throw new Error("Wait for the firmware upload and robot reconnection to finish.");
      sendJson(response, 202, { job: firmwareService.startBuild() });
      return;
    }
    if (request.method === "POST" && url.pathname === "/api/firmware/upload") {
      sendJson(response, 202, { job: await firmwareLink.startUpload(await readJsonBody(request)) });
      return;
    }
    if (request.method === "POST" && url.pathname === "/api/firmware/cancel") {
      sendJson(response, 200, { cancelled: firmwareService.cancel() });
      return;
    }
    sendJson(response, 404, { error: "Firmware endpoint not found." });
  } catch (error) {
    sendJson(response, error.statusCode || 409, { error: error.message || "Firmware operation failed." });
  }
}

const policyLab = new PolicyLabService({
  repoRoot,
  runtimeRoot,
  overlayRoot: policyOverlayRoot,
  firmwareService,
});

async function handlePolicyApi(request, response, url) {
  try {
    const route = url.pathname.slice("/api/policy/".length);
    const runMatch = /^runs\/([^/]+)\/(metrics|config)$/.exec(route);
    if (request.method === "GET" && route === "status") {
      sendJson(response, 200, policyLab.status());
      return;
    }
    if (request.method === "GET" && route === "config") {
      sendJson(response, 200, { config: policyLab.config() });
      return;
    }
    if (request.method === "PUT" && route === "config") {
      const body = await readJsonBody(request);
      sendJson(response, 200, { config: policyLab.saveConfig(body.config) });
      return;
    }
    if (request.method === "POST" && route === "settings") {
      sendJson(response, 200, { settings: policyLab.saveSettings(await readJsonBody(request)) });
      return;
    }
    if (request.method === "GET" && runMatch) {
      const name = decodeURIComponent(runMatch[1]);
      sendJson(response, 200, runMatch[2] === "metrics"
        ? policyLab.metrics(name, url.searchParams.get("from"))
        : { config: policyLab.runConfig(name) });
      return;
    }
    if (request.method === "GET" && route === "log") {
      sendJson(response, 200, { job: policyLab.job, lines: policyLab.log() });
      return;
    }
    if (request.method === "POST" && route === "train") {
      sendJson(response, 202, { job: policyLab.startTraining(await readJsonBody(request)) });
      return;
    }
    if (request.method === "POST" && route === "play") {
      sendJson(response, 202, { job: policyLab.startPlayback(await readJsonBody(request)) });
      return;
    }
    if (request.method === "POST" && route === "stop") {
      sendJson(response, 200, { stopped: policyLab.stop() });
      return;
    }
    if (request.method === "POST" && route === "export") {
      sendJson(response, 200, { export: policyLab.exportPolicy(await readJsonBody(request)) });
      return;
    }
    if (request.method === "POST" && route === "install") {
      sendJson(response, 200, { installed: policyLab.install(await readJsonBody(request)) });
      return;
    }
    if (request.method === "POST" && route === "uninstall") {
      sendJson(response, 200, { installed: policyLab.uninstall() });
      return;
    }
    sendJson(response, 404, { error: "Policy Lab endpoint not found." });
  } catch (error) {
    sendJson(response, error.statusCode || 409, { error: error.message || "Policy Lab operation failed." });
  }
}

async function handleCompanionApi(request, response, url) {
  try {
    if (request.method === "GET" && url.pathname === "/api/companion/status") {
      sendJson(response, 200, companionService.status());
      return;
    }
    if (request.method === "POST" && url.pathname === "/api/companion/discover") {
      if (firmwareLink.busy) throw new Error("The uploader is using the robot port. Pairing resumes after it finishes.");
      const body = await readJsonBody(request);
      sendJson(response, 200, await companionService.discover(String(body.transport || "auto"), {
        protocol: body.protocol,
        host: body.host,
        port: body.port,
      }));
      return;
    }
    if (request.method === "POST" && url.pathname === "/api/companion/stop") {
      await companionService.stop();
      sendJson(response, 200, companionService.status());
      return;
    }
    sendJson(response, 404, { error: "Companion endpoint not found." });
  } catch (error) {
    sendJson(response, error.statusCode || 409, { error: error.message || "Companion operation failed." });
  }
}

const server = createServer(async (request, response) => {
  if (!isTrustedLocalRequest(request.headers)) {
    response.writeHead(403, { "Content-Type": "text/plain; charset=utf-8" });
    response.end("Domino Studio only accepts requests from its own window.");
    return;
  }
  const url = new URL(request.url || "/", `http://${request.headers.host || "127.0.0.1"}`);
  if (url.pathname.startsWith("/api/firmware/")) {
    await handleFirmwareApi(request, response, url);
    return;
  }
  if (url.pathname.startsWith("/api/companion/")) {
    await handleCompanionApi(request, response, url);
    return;
  }
  if (url.pathname.startsWith("/api/policy/")) {
    await handlePolicyApi(request, response, url);
    return;
  }
  if (url.pathname === "/api" || url.pathname.startsWith("/api/")) {
    sendJson(response, 404, { error: "API endpoint not found." });
    return;
  }
  if (url.pathname === "/runtime/state.json") {
    sendFirmwareState(response);
    return;
  }
  if (url.pathname === "/runtime/debug/latest.jsonl") {
    sendFile(response, debugLogPath);
    return;
  }
  if (url.pathname.startsWith("/cad/")) {
    const cadPath = safeJoinedPath(cadRoot, url.pathname.slice(4));
    if (!cadPath) {
      response.writeHead(403);
      response.end("Forbidden");
      return;
    }
    sendFile(response, cadPath);
    return;
  }

  const requestedPath = url.pathname === "/" ? "/index.html" : url.pathname;
  const staticPath = safeJoinedPath(distRoot, requestedPath);
  if (staticPath && existsSync(staticPath) && statSync(staticPath).isFile()) {
    sendFile(response, staticPath);
    return;
  }
  sendFile(response, path.join(distRoot, "index.html"));
});

const sockets = new WebSocketServer({
  server,
  path: "/control",
  verifyClient: ({ req }) => isTrustedLocalRequest(req.headers),
});
let activeControlSocket = null;
let browserInput = { source: "none", name: "", axes: [], physics: null };
let controlsSource = "safe";
const liveAdapters = new Map();

function broadcast(message) {
  const payload = JSON.stringify(message);
  for (const socket of sockets.clients) {
    if (socket.readyState === socket.OPEN) socket.send(payload);
  }
}

function sendSocket(socket, message) {
  if (socket?.readyState === socket?.OPEN) socket.send(JSON.stringify(message));
}

function liveAdapterList() {
  return [...liveAdapters.values()].map(({ announcement }) => announcement);
}

function liveAdapterForSession(message) {
  if (!validSessionEnvelope(message)) return null;
  const record = liveAdapters.get(message.adapterId);
  if (!record || record.socket.liveSessionId !== message.sessionId) return null;
  return record;
}

function rememberAdapterRequest(socket, message, kind) {
  socket.livePendingRequests ??= new Map();
  socket.livePendingRequests.set(message.requestId, {
    action: message.action,
    kind,
    sessionId: message.sessionId || "",
    sentAt: Date.now(),
    timeoutMs: (kind === "calibration" && ["save-profile", "save-smoothing"].includes(message.action)) ||
      (kind === "gait" && ["apply-profile", "revert-profile"].includes(message.action))
      ? 12_000 : 5_000,
  });
}

function consumeAdapterRequest(socket, message, kind) {
  const pending = socket?.livePendingRequests?.get(message.requestId);
  if (
    !pending ||
    pending.kind !== kind ||
    pending.action !== message.action ||
    (pending.sessionId && pending.sessionId !== message.sessionId)
  ) return false;
  socket.livePendingRequests.delete(message.requestId);
  return true;
}

function removeLiveAdapter(socket, reason = "offline") {
  if (!socket?.liveAdapterId) return;
  const record = liveAdapters.get(socket.liveAdapterId);
  if (record?.socket !== socket) return;
  const adapterId = socket.liveAdapterId;
  liveAdapters.delete(adapterId);
  // Expiration is a security boundary. Clear every session-bound field before
  // allowing this socket to announce again so stale commands cannot be
  // accepted after a heartbeat timeout.
  socket.liveAdapterId = "";
  socket.liveSessionId = "";
  socket.liveManualAuthority = null;
  socket.livePendingRequests?.clear();
  socket.liveCalibrationSavePending = false;
  broadcast({
    type: "live-adapter-removed",
    adapterId,
    reason,
    timestampMs: Date.now(),
  });
}

setInterval(() => {
  const now = Date.now();
  for (const { socket, receivedAt } of liveAdapters.values()) {
    if (now - receivedAt > 5_000) removeLiveAdapter(socket, "heartbeat-timeout");
    if (socket.livePendingRequests) {
      for (const [requestId, request] of socket.livePendingRequests) {
        if (now - request.sentAt > request.timeoutMs) socket.livePendingRequests.delete(requestId);
      }
    }
  }
}, 1_000);

function demoClientIsActive() {
  return hasActiveClient(sockets.clients, (socket) => socket.controlMode === "demo");
}

function manualClientIsActive() {
  return hasActiveClient(sockets.clients, (socket) => socket.manualOverride === true);
}

function writeSafeControls() {
  channels.fill(1500);
  channels[2] = 2000;
  channels[4] = 1000;
  channels[6] = 1000;
  channels[7] = 1000;
  writeControls(channels);
  controlsSource = "safe";
}

const radio = new CrsfTransmitterHidInput((state) => {
  const connectionChanged = state.connected !== radioInput.connected;
  radioInput = state;
  if (connectionChanged) broadcast({ type: "input", input: radioInput });
});
radio.start();

setInterval(() => {
  if (activeControlSocket && !clientControlIsFresh(activeControlSocket)) {
    releaseClientControl(activeControlSocket);
    activeControlSocket = null;
  }
  if (demoClientIsActive() || manualClientIsActive()) return;
  if (!radioInputIsFresh(radioInput)) {
    if (controlsSource !== "safe" && !activeControlSocket) writeSafeControls();
    return;
  }

  for (let index = 0; index < 8; index += 1) {
    channels[index] = radioInput.channels[index];
  }
  writeControls(channels);
  controlsSource = "radio";
  broadcast({ type: "input", input: radioInput });
}, 25);

setInterval(() => {
  if (debugBytes >= maxDebugBytes) return;

  let firmware = null;
  firmware = readLatestFirmwareState();

  const record = {
    type: "sample",
    t_ms: Date.now() - debugStartedAt.getTime(),
    source: demoClientIsActive()
      ? "demo"
      : manualClientIsActive()
        ? "browser_override"
        : radioInput.connected
          ? "crsf_transmitter_hid"
          : "browser",
    hid: {
      connected: radioInput.connected,
      axes: radioInput.axes,
      channels_us: radioInput.channels,
      buttons: radioInput.buttonBits,
      battery_percent: radioInput.battery,
      updated_at: radioInput.updatedAt,
    },
    browser: browserInput,
    controls_us: [...channels],
    firmware,
  };
  const line = `${JSON.stringify(record)}\n`;
  appendFileSync(debugLogPath, line, "utf8");
  debugBytes += Buffer.byteLength(line);
}, 100);

sockets.on("connection", (socket) => {
  releaseClientControl(socket);
  socket.send(JSON.stringify({ type: "ready", channels, input: radioInput }));
  socket.send(JSON.stringify({ type: "live-adapter-list", adapters: liveAdapterList() }));
  if (firmwareLink.busy) socket.send(JSON.stringify({ type: "firmware-link-state", busy: true, stage: "Firmware upload in progress" }));
  socket.on("close", () => {
    releaseClientControl(socket);
    if (activeControlSocket === socket) activeControlSocket = null;
    removeLiveAdapter(socket);
  });
  socket.on("message", (payload) => {
    try {
      const message = JSON.parse(payload.toString());
      if (message.type === "heartbeat") {
        const sequence = Number(message.sequence);
        const clientSentAt = Number(message.clientSentAt);
        if (Number.isSafeInteger(sequence) && Number.isFinite(clientSentAt) && clientSentAt > 0) {
          socket.send(JSON.stringify({
            type: "heartbeat-ack",
            sequence,
            clientSentAt,
            serverAt: Date.now(),
          }));
        }
        return;
      }
      if (message.type === "live-adapter-announce") {
        if (Buffer.byteLength(payload) > 8 * 1024 || !validLiveAdapterAnnouncement(message)) return;
        const existing = liveAdapters.get(message.adapterId);
        if (existing && existing.socket !== socket && Date.now() - existing.receivedAt <= 5_000) return;
        if (socket.liveAdapterId && socket.liveAdapterId !== message.adapterId) {
          removeLiveAdapter(socket, "identity-changed");
        }
        socket.liveAdapterId = message.adapterId;
        const announcement = { ...message, serverReceivedAt: Date.now() };
        liveAdapters.set(message.adapterId, {
          socket,
          announcement,
          receivedAt: Date.now(),
          lastTelemetrySequence: -1,
          robotState: existing?.robotState || "unknown",
        });
        broadcast(announcement);
        return;
      }
      if (message.type === "live-connection-command") {
        if (Buffer.byteLength(payload) > 8 * 1024 || !validLiveConnectionCommand(message)) return;
        if ((firmwareLink.busy || companionService.stopping) && message.action !== "disconnect") {
          sendSocket(socket, { type: "live-connection-ack", action: message.action, requestId: message.requestId,
            adapterId: message.adapterId, accepted: false, reason: "The robot port is being released or used for firmware upload. Try again when it finishes." });
          return;
        }
        if (message.action === "discover") {
          for (const { socket: adapterSocket } of liveAdapters.values()) sendSocket(adapterSocket, message);
          sendSocket(socket, {
            type: "live-connection-ack",
            action: "discover",
            requestId: message.requestId,
            accepted: true,
          });
          return;
        }
        const record = liveAdapters.get(message.adapterId);
        if (!record || (message.action === "disconnect" && record.socket.liveSessionId !== message.sessionId)) {
          sendSocket(socket, {
            type: "live-connection-ack",
            action: message.action,
            requestId: message.requestId,
            accepted: false,
            adapterId: message.adapterId,
            sessionId: message.sessionId,
            reason: "The selected adapter or session is no longer available.",
          });
          return;
        }
        rememberAdapterRequest(record.socket, message, "connection");
        sendSocket(record.socket, message);
        return;
      }
      if (message.type === "live-connection-ack") {
        if (
          Buffer.byteLength(payload) > 8 * 1024 ||
          !validLiveConnectionAcknowledgement(message) ||
          !socket.liveAdapterId ||
          (message.adapterId && message.adapterId !== socket.liveAdapterId) ||
          !consumeAdapterRequest(socket, message, "connection")
        ) return;
        if (message.action === "connect" && message.accepted) {
          socket.liveSessionId = message.sessionId;
          const record = liveAdapters.get(socket.liveAdapterId);
          if (record?.socket === socket) {
            record.lastTelemetrySequence = -1;
            record.robotState = message.robotState;
          }
        }
        if (
          message.action === "disconnect" &&
          message.accepted &&
          message.sessionId === socket.liveSessionId
        ) socket.liveSessionId = "";
        if (message.action === "disconnect" && message.accepted) {
          socket.liveManualAuthority = null;
          socket.liveCalibrationSavePending = false;
          socket.livePendingRequests?.clear();
        }
        const releasePort = message.action === "disconnect" && message.accepted &&
          socket.liveAdapterId === "domino-physical-1" && companionService.status().running;
        if (releasePort) broadcast({ type: "companion-port-state", busy: true });
        broadcast(message);
        if (releasePort) companionService.stop().then(() => {
          broadcast({ type: "companion-port-state", busy: false });
        }).catch((error) => {
          broadcast({ type: "companion-port-state", busy: false, error: error.message });
        });
        return;
      }
      if (message.type === "live-telemetry") {
        // Only a registered adapter may publish telemetry, and every packet is
        // bound to the engineering session negotiated by the browser.
        const record = liveAdapterForSession(message);
        if (
          record?.socket === socket &&
          Buffer.byteLength(payload) <= 64 * 1024 &&
          validLiveTelemetryPacket(message) &&
          Number(message.sequence) > record.lastTelemetrySequence
        ) {
          record.lastTelemetrySequence = Number(message.sequence);
          if (message.robotState) record.robotState = message.robotState;
          broadcast(message);
        }
        return;
      }
      if (message.type === "live-calibration-command") {
        // Calibration commands are relayed only as the canonical, bounded
        // browser-to-adapter contract. The robot adapter must refuse motion
        // until it has entered bench mode and must enforce the supplied speed
        // and jog limits independently of this browser.
        const record = liveAdapterForSession(message);
        if (
          Buffer.byteLength(payload) <= 32 * 1024 &&
          validCalibrationCommand(message) &&
          record
        ) {
          if (message.action !== "keepalive") rememberAdapterRequest(record.socket, message, "calibration");
          if (message.action === "save-profile") record.socket.liveCalibrationSavePending = true;
          sendSocket(record.socket, message);
        }
        return;
      }
      if (message.type === "live-calibration-ack") {
        // A future wired/Wi-Fi/Bluetooth adapter publishes this response after
        // robot-side bench-mode and persistence checks have actually passed.
        const record = liveAdapterForSession(message);
        if (
          Buffer.byteLength(payload) <= 8 * 1024 &&
          validCalibrationAcknowledgement(message) &&
          record?.socket === socket &&
          consumeAdapterRequest(socket, message, "calibration")
        ) {
          if (message.action === "save-profile" && (!message.accepted || message.persisted !== true)) {
            socket.liveCalibrationSavePending = false;
          }
          if (message.action === "request-profile" && message.accepted && message.profile) {
            socket.liveCalibrationSavePending = false;
          }
          broadcast(message);
        }
        return;
      }
      if (message.type === "live-gait-command") {
        // The browser only publishes versioned profiles after local preview.
        // A robot adapter must independently require DISARMED state, validate
        // every parameter, store atomically, and acknowledge the applied hash.
        const record = liveAdapterForSession(message);
        if (Buffer.byteLength(payload) <= 16 * 1024 && validLiveGaitCommand(message) && record) {
          rememberAdapterRequest(record.socket, message, "gait");
          sendSocket(record.socket, message);
        }
        return;
      }
      if (message.type === "live-gait-ack") {
        const record = liveAdapterForSession(message);
        if (
          Buffer.byteLength(payload) <= 16 * 1024 &&
          validLiveGaitAcknowledgement(message) &&
          record?.socket === socket &&
          consumeAdapterRequest(socket, message, "gait")
        ) {
          broadcast(message);
        }
        return;
      }
      if (message.type === "live-personality-command") {
        const record = liveAdapterForSession(message);
        if (Buffer.byteLength(payload) <= 4 * 1024 && validLivePersonalityCommand(message) && record) {
          rememberAdapterRequest(record.socket, message, "personality");
          sendSocket(record.socket, message);
        }
        return;
      }
      if (message.type === "live-personality-ack") {
        const record = liveAdapterForSession(message);
        if (
          Buffer.byteLength(payload) <= 4 * 1024 &&
          validLivePersonalityAcknowledgement(message) &&
          record?.socket === socket &&
          consumeAdapterRequest(socket, message, "personality")
        ) {
          broadcast(message);
        }
        return;
      }
      if (message.type === "live-face-command") {
        const record = liveAdapterForSession(message);
        if (Buffer.byteLength(payload) <= 4 * 1024 && validLiveFaceCommand(message) && record) {
          rememberAdapterRequest(record.socket, message, "face");
          sendSocket(record.socket, message);
        }
        return;
      }
      if (message.type === "live-face-ack") {
        const record = liveAdapterForSession(message);
        if (
          Buffer.byteLength(payload) <= 4 * 1024 &&
          validLiveFaceAcknowledgement(message) &&
          record?.socket === socket &&
          consumeAdapterRequest(socket, message, "face")
        ) {
          broadcast(message);
        }
        return;
      }
      if (message.type === "live-navigation-command") {
        const record = liveAdapterForSession(message);
        if (Buffer.byteLength(payload) <= 64 * 1024 && validLiveNavigationCommand(message) && record) {
          rememberAdapterRequest(record.socket, message, "navigation");
          sendSocket(record.socket, message);
        }
        return;
      }
      if (message.type === "live-navigation-ack") {
        const record = liveAdapterForSession(message);
        if (
          Buffer.byteLength(payload) <= 64 * 1024 &&
          validLiveNavigationAcknowledgement(message) &&
          record?.socket === socket &&
          consumeAdapterRequest(socket, message, "navigation")
        ) broadcast(message);
        return;
      }
      if (message.type === "live-safety-command") {
        const record = liveAdapterForSession(message);
        if (Buffer.byteLength(payload) <= 8 * 1024 && validLiveSafetyCommand(message) && record) {
          rememberAdapterRequest(record.socket, message, "safety");
          sendSocket(record.socket, message);
        }
        return;
      }
      if (message.type === "live-safety-ack") {
        const record = liveAdapterForSession(message);
        if (
          Buffer.byteLength(payload) <= 8 * 1024 &&
          validLiveSafetyAcknowledgement(message) &&
          record?.socket === socket &&
          consumeAdapterRequest(socket, message, "safety")
        ) broadcast(message);
        return;
      }
      if (message.type === "live-safety-heartbeat") {
        const record = liveAdapterForSession(message);
        if (Buffer.byteLength(payload) <= 4 * 1024 && validLiveSafetyHeartbeat(message) && record) {
          sendSocket(record.socket, message);
        }
        return;
      }
      if (message.type === "live-safety-heartbeat-ack") {
        const record = liveAdapterForSession(message);
        if (
          Buffer.byteLength(payload) <= 4 * 1024 &&
          validLiveSafetyHeartbeatAcknowledgement(message) &&
          record?.socket === socket
        ) broadcast(message);
        return;
      }
      if (message.type === "live-manual-authority-command") {
        const record = liveAdapterForSession(message);
        if (
          Buffer.byteLength(payload) <= 8 * 1024 &&
          validLiveManualAuthorityCommand(message) &&
          record &&
          (message.action !== "release-authority" || record.socket.liveManualAuthority?.token === message.authorityToken)
        ) {
          rememberAdapterRequest(record.socket, message, "manual-authority");
          sendSocket(record.socket, message);
        }
        return;
      }
      if (message.type === "live-manual-authority-ack") {
        const record = liveAdapterForSession(message);
        if (
          Buffer.byteLength(payload) <= 8 * 1024 &&
          validLiveManualAuthorityAcknowledgement(message) &&
          record?.socket === socket &&
          consumeAdapterRequest(socket, message, "manual-authority")
        ) {
          if (message.action === "request-authority" && message.accepted) {
            socket.liveManualAuthority = {
              token: message.authorityToken,
              sessionId: message.sessionId,
              expiresAt: Date.now() + message.leaseMs,
            };
          }
          if (message.action === "release-authority" && message.accepted) socket.liveManualAuthority = null;
          broadcast(message);
        }
        return;
      }
      if (message.type === "live-manual-control-frame") {
        const record = liveAdapterForSession(message);
        const authority = record?.socket.liveManualAuthority;
        if (
          Buffer.byteLength(payload) <= 8 * 1024 &&
          validLiveManualControlFrame(message) &&
          record &&
          authority?.token === message.authorityToken &&
          authority.sessionId === message.sessionId &&
          Date.now() < authority.expiresAt
        ) sendSocket(record.socket, message);
        return;
      }
      if (message.type !== "control" || !Array.isArray(message.channels) || message.channels.length !== 16) {
        return;
      }
      // Multiple open sandbox tabs used to race on controls.txt. Only the
      // visible tab may own the bridge; hidden tabs continue receiving state
      // but cannot overwrite the active tab's RC command.
      if (message.active !== true) {
        if (activeControlSocket === socket) activeControlSocket = null;
        releaseClientControl(socket);
        return;
      }
      if (activeControlSocket && activeControlSocket !== socket) {
        if (message.claimControl !== true) return;
        activeControlSocket = socket;
      }
      activeControlSocket = socket;
      socket.controlActive = true;
      socket.lastControlAt = Date.now();
      socket.controlMode = message.mode;
      socket.manualOverride = message.manualOverride === true;
      if (message.clientInput && typeof message.clientInput === "object") {
        browserInput = {
          source: String(message.clientInput.source || "unknown").slice(0, 32),
          name: String(message.clientInput.name || "").slice(0, 160),
          axes: Array.isArray(message.clientInput.axes)
            ? message.clientInput.axes.slice(0, 16).map((value) =>
              Number.isFinite(Number(value)) ? Number(value) : 0)
            : [],
          physics: message.physics && typeof message.physics === "object"
            ? {
                engine: String(message.physics.engine || "").slice(0, 32),
                body_height_m: Number(message.physics.bodyHeight) || 0,
                contact_count: Number(message.physics.contactCount) || 0,
                foot_contacts: Array.isArray(message.physics.footContacts)
                  ? message.physics.footContacts.slice(0, 4).map(Boolean)
                  : [],
                reset_count: Number(message.physics.resetCount) || 0,
              }
            : null,
        };
      }
      if (radioInputIsFresh(radioInput) && message.mode !== "demo" && !socket.manualOverride) return;
      for (let index = 0; index < 16; index += 1) {
        channels[index] = message.channels[index];
      }
      writeControls(channels);
      controlsSource = "browser";
    } catch {
      // Ignore malformed local control packets.
    }
  });
});

export const serverReady = new Promise((resolve, reject) => {
  server.once("error", reject);
  server.listen(port, "127.0.0.1", () => {
    server.off("error", reject);
    console.log(`Domino Virtual Lab: http://127.0.0.1:${port}`);
    console.log(`CAD source: ${cadRoot}`);
    console.log(`Control file: ${controlPath}`);
    console.log("Debug log: /runtime/debug/latest.jsonl");
    resolve({ host: "127.0.0.1", port });
  });
});

export function shutdown() {
  const stopped = companionService.stop().catch((error) => console.error(error.message));
  radio.stop();
  server.close();
  return stopped;
}

// Run on its own (npm start, tests), the process must also exit: the polling
// timers above keep Node alive after the server closes, so SIGINT/SIGTERM used
// to leave it running on macOS and Linux (Windows kills processes outright).
// The desktop app shuts down in-process and exits itself.
function shutdownAndExit() {
  const backstop = setTimeout(() => process.exit(0), 2_000);
  Promise.resolve(shutdown()).finally(() => {
    clearTimeout(backstop);
    process.exit(0);
  });
}

if (process.env.DOMINO_EMBEDDED_DESKTOP !== "1") {
  process.once("SIGINT", shutdownAndExit);
  process.once("SIGTERM", shutdownAndExit);
}
