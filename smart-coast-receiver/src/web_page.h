#pragma once

const char WEB_PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="UTF-8">
  <title>Smart Coast Guard Receiver</title>
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <style>
    * { box-sizing: border-box; }
    body {
      margin: 0;
      font-family: Arial, Helvetica, sans-serif;
      background: #0b1220;
      color: #e8f0ff;
    }
    .wrap {
      max-width: 1200px;
      margin: 0 auto;
      padding: 18px;
    }
    .title {
      font-size: 28px;
      font-weight: 700;
      margin-bottom: 8px;
    }
    .sub {
      color: #9eb0d1;
      margin-bottom: 18px;
    }
    .grid {
      display: grid;
      grid-template-columns: 1.25fr 1fr;
      gap: 16px;
    }
    .card {
      background: #121b2e;
      border: 1px solid #24304c;
      border-radius: 16px;
      padding: 16px;
      box-shadow: 0 10px 24px rgba(0,0,0,0.20);
    }
    .card h3 {
      margin: 0 0 14px 0;
    }
    .stats {
      display: grid;
      grid-template-columns: repeat(2, minmax(0, 1fr));
      gap: 10px;
    }
    .stat {
      background: #0f1728;
      border: 1px solid #24304c;
      border-radius: 12px;
      padding: 12px;
    }
    .label {
      font-size: 12px;
      color: #8ea1c6;
      margin-bottom: 6px;
    }
    .value {
      font-size: 20px;
      font-weight: 700;
      word-break: break-word;
    }
    .value.small {
      font-size: 15px;
      font-weight: 600;
      line-height: 1.4;
    }
    .muted {
      color: #8ea1c6;
      font-size: 13px;
    }
    .pill {
      display: inline-block;
      padding: 8px 12px;
      border-radius: 999px;
      font-size: 12px;
      font-weight: 700;
      margin-right: 8px;
      margin-bottom: 8px;
    }
    .ok   { background: #153d29; color: #9df6c1; }
    .bad  { background: #4a2028; color: #ffb8c4; }
    .idle { background: #243758; color: #d4e2ff; }
    .busy { background: #513d12; color: #ffe186; }

    .box {
      background: #0f1728;
      border: 1px solid #24304c;
      border-radius: 12px;
      padding: 12px;
      margin-top: 12px;
    }

    .logWrap {
      max-height: 460px;
      overflow: auto;
      padding-right: 4px;
    }
    .logItem {
      background: #0f1728;
      border: 1px solid #24304c;
      border-radius: 10px;
      padding: 10px;
      margin-bottom: 8px;
      white-space: pre-wrap;
      word-break: break-word;
      font-family: Consolas, Monaco, monospace;
      font-size: 13px;
      line-height: 1.45;
    }

    .mono {
      font-family: Consolas, Monaco, monospace;
      font-size: 13px;
      line-height: 1.5;
      white-space: pre-wrap;
      word-break: break-word;
    }

    .hint {
      margin-top: 10px;
      font-size: 13px;
      color: #9eb0d1;
    }

    .statusLine {
      margin-top: 6px;
      color: #9eb0d1;
      font-size: 13px;
    }

    @media (max-width: 900px) {
      .grid {
        grid-template-columns: 1fr;
      }
      .stats {
        grid-template-columns: 1fr;
      }
    }
  </style>
</head>
<body>
  <div class="wrap">
    <div class="title">Smart Coast Guard Receiver</div>
    <div class="sub">
      Receives encrypted LoRa feature packets, verifies them, queues them for API upload, and shows live receiver diagnostics.
    </div>

    <div class="grid">
      <div class="card">
        <h3>Live Status</h3>
        <div id="pills"></div>

        <div class="stats">
          <div class="stat">
            <div class="label">AP SSID</div>
            <div class="value" id="ssid">smartcoastguard-receiver</div>
          </div>
          <div class="stat">
            <div class="label">IP Address</div>
            <div class="value" id="ip">-</div>
          </div>

          <div class="stat">
            <div class="label">Receiver Active</div>
            <div class="value" id="active">-</div>
          </div>
          <div class="stat">
            <div class="label">Upload In Progress</div>
            <div class="value" id="uploadBusy">-</div>
          </div>

          <div class="stat">
            <div class="label">Expected Size</div>
            <div class="value" id="expectedSize">-</div>
          </div>
          <div class="stat">
            <div class="label">Bytes Received</div>
            <div class="value" id="bytesReceived">-</div>
          </div>

          <div class="stat">
            <div class="label">Expected Seq</div>
            <div class="value" id="expectedSeq">-</div>
          </div>
          <div class="stat">
            <div class="label">Total Chunks</div>
            <div class="value" id="totalChunks">-</div>
          </div>

          <div class="stat">
            <div class="label">RSSI</div>
            <div class="value" id="rssi">-</div>
          </div>
          <div class="stat">
            <div class="label">SNR</div>
            <div class="value" id="snr">-</div>
          </div>

          <div class="stat">
            <div class="label">Completed Files</div>
            <div class="value" id="completed">-</div>
          </div>
          <div class="stat">
            <div class="label">Upload Queue Count</div>
            <div class="value" id="queueCount">-</div>
          </div>

          <div class="stat">
            <div class="label">Last HTTP Code</div>
            <div class="value" id="httpCode">-</div>
          </div>
          <div class="stat">
            <div class="label">Last Upload OK</div>
            <div class="value" id="uploadOk">-</div>
          </div>

          <div class="stat">
            <div class="label">Last Explosion</div>
            <div class="value" id="lastExplosion">-</div>
          </div>
          <div class="stat">
            <div class="label">Last Confidence</div>
            <div class="value" id="lastConfidence">-</div>
          </div>
        </div>

        <div class="box">
          <div class="label">Latest AI Result</div>
          <div class="value small" id="latestAiResult">No AI response yet.</div>
        </div>

        <div class="box">
          <div class="label">Receiver behavior</div>
          <div class="value" style="font-size:16px;">Receiver keeps accepting LoRa while API upload is running.</div>
          <div class="hint">
            If API upload fails, the queued feature file remains for retry. This page reflects the same logs used for serial debugging.
          </div>
        </div>
      </div>

      <div class="card">
        <h3>Receiver Snapshot</h3>
        <div class="muted">
          Helpful for tracing stuck uploads, queue saturation, and packet flow.
        </div>

        <div class="box mono" id="snapshot">
Waiting for status...
        </div>

        <div class="statusLine" id="lastRefresh">
Last refresh: -
        </div>
      </div>

      <div class="card" style="grid-column: 1 / -1;">
        <h3>Live Logs</h3>
        <div class="muted">
          These logs come from the receiver log buffer and should match the same messages you see in the serial monitor.
        </div>
        <div class="logWrap" id="logs"></div>
      </div>
    </div>
  </div>

  <script>
    function byId(id) { return document.getElementById(id); }

    function formatBytes(bytes) {
      const n = Number(bytes || 0);
      if (n < 1024) return n + " B";
      if (n < 1024 * 1024) return (n / 1024).toFixed(1) + " KB";
      return (n / (1024 * 1024)).toFixed(2) + " MB";
    }

    function yesNo(v) {
      return v ? "YES" : "NO";
    }

    function esc(v) {
      return String(v ?? "")
        .replace(/&/g, "&amp;")
        .replace(/</g, "&lt;")
        .replace(/>/g, "&gt;");
    }

    function renderPills(data) {
      const out = [];

      // AP is always intended to be up on receiver boot, so reflect IP presence
      if (data.ip && data.ip !== "-") out.push('<span class="pill ok">AP READY</span>');
      else out.push('<span class="pill bad">AP NOT READY</span>');

      if (data.active) out.push('<span class="pill busy">RECEIVING</span>');
      else out.push('<span class="pill idle">IDLE</span>');

      if (data.fileReady) out.push('<span class="pill ok">FILE READY</span>');
      if (data.uploadInProgress) out.push('<span class="pill busy">UPLOADING</span>');
      if ((data.uploadQueueCount || 0) > 0) out.push('<span class="pill busy">QUEUE ' + esc(data.uploadQueueCount) + '</span>');

      if (data.lastReceiveOk) out.push('<span class="pill ok">LAST RX OK</span>');
      else out.push('<span class="pill bad">LAST RX NOT OK</span>');

      if (data.lastUploadOk) out.push('<span class="pill ok">LAST UPLOAD OK</span>');
      else out.push('<span class="pill bad">LAST UPLOAD NOT OK</span>');

      byId("pills").innerHTML = out.join("");
    }

    function renderSnapshot(data) {
      const lines = [
        "IP: " + (data.ip || "-"),
        "active: " + yesNo(data.active),
        "fileReady: " + yesNo(data.fileReady),
        "lastReceiveOk: " + yesNo(data.lastReceiveOk),
        "uploadInProgress: " + yesNo(data.uploadInProgress),
        "uploadQueueCount: " + (data.uploadQueueCount ?? 0),
        "expectedSize: " + (data.expectedSize ?? 0),
        "bytesReceived: " + (data.bytesReceived ?? 0),
        "expectedSeq: " + (data.expectedSeq ?? 0),
        "totalChunks: " + (data.totalChunks ?? 0),
        "sampleRate: " + (data.sampleRate ?? 0),
        "fftSize: " + (data.fftSize ?? 0),
        "hopSize: " + (data.hopSize ?? 0),
        "timeFrames: " + (data.timeFrames ?? 0),
        "melBins: " + (data.melBins ?? 0),
        "lastRssi: " + (data.lastRssi ?? 0),
        "lastSnr: " + (data.lastSnr ?? 0),
        "totalCompleted: " + (data.totalCompleted ?? 0),
        "lastExplosion: " + yesNo(data.lastExplosion),
        "lastLabel: " + (data.lastLabel || "-"),
        "lastConfidence: " + (data.lastConfidence ?? 0),
        "lastHttpCode: " + (data.lastHttpCode ?? 0),
        "receiveStartMs: " + (data.receiveStartMs ?? 0),
        "lastPacketMs: " + (data.lastPacketMs ?? 0)
      ];

      byId("snapshot").textContent = lines.join("\n");
    }

    function renderLatestAi(data) {
      const label = data.lastLabel || "-";
      const conf = (typeof data.lastConfidence === "number") ? data.lastConfidence.toFixed(4) : "0.0000";
      const explosion = yesNo(data.lastExplosion);
      const code = data.lastHttpCode ?? "-";

      byId("latestAiResult").textContent =
        "explosion=" + explosion +
        " | label=" + label +
        " | confidence=" + conf +
        " | http=" + code;
    }

    function renderLogs(logs) {
      const el = byId("logs");

      if (!logs || !logs.length) {
        el.innerHTML = '<div class="logItem">No logs yet.</div>';
        return;
      }

      el.innerHTML = logs.slice().reverse().map(line => {
        return `<div class="logItem">${esc(line)}</div>`;
      }).join("");
    }

    async function fetchJson(url) {
      const res = await fetch(url + '?_=' + Date.now(), { cache: 'no-store' });
      if (!res.ok) throw new Error("HTTP " + res.status + " for " + url);
      return await res.json();
    }

    async function refresh() {
      try {
        const [statusData, logsData] = await Promise.all([
          fetchJson('/status'),
          fetchJson('/logs')
        ]);

        const data = statusData || {};
        const logs = Array.isArray(logsData) ? logsData : [];

        byId("ssid").textContent = "smartcoastguard-receiver";
        byId("ip").textContent = data.ip || "192.168.4.1";
        byId("active").textContent = yesNo(data.active);
        byId("uploadBusy").textContent = yesNo(data.uploadInProgress);
        byId("expectedSize").textContent = formatBytes(data.expectedSize || 0);
        byId("bytesReceived").textContent = formatBytes(data.bytesReceived || 0);
        byId("expectedSeq").textContent = data.expectedSeq ?? 0;
        byId("totalChunks").textContent = data.totalChunks ?? 0;
        byId("rssi").textContent = data.lastRssi ?? "-";
        byId("snr").textContent = data.lastSnr ?? "-";
        byId("completed").textContent = data.totalCompleted ?? 0;
        byId("queueCount").textContent = data.uploadQueueCount ?? 0;
        byId("httpCode").textContent = data.lastHttpCode ?? "-";
        byId("uploadOk").textContent = yesNo(data.lastUploadOk);
        byId("lastExplosion").textContent = yesNo(data.lastExplosion);
        byId("lastConfidence").textContent =
          (typeof data.lastConfidence === "number") ? data.lastConfidence.toFixed(4) : "0.0000";

        renderPills(data);
        renderLatestAi(data);
        renderSnapshot(data);
        renderLogs(logs);

        const now = new Date();
        byId("lastRefresh").textContent = "Last refresh: " + now.toLocaleTimeString();
      } catch (err) {
        console.error(err);
        byId("lastRefresh").textContent = "Last refresh failed: " + err.message;
      }
    }

    refresh();
    setInterval(refresh, 1000);
  </script>
</body>
</html>
)rawliteral";