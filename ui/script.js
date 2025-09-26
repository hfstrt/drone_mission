
/* ---------------------- Global State ---------------------- */
let missionMap = null;
let droneMarker = null;
let dronePosition = { lat: 0, lon: 0 };
let waypointMarkers = [];
let missionWaypoints = []; // [{lat, lon, alt, action, speed}]
let autoScrollEnabled = true;

/* ---------------------- UI Utilities ---------------------- */
function showResult(data, ok = true) {
  const el = document.getElementById('result');
  if (!el) return;
  const time = new Date().toLocaleTimeString();
  const msg = typeof data === 'string' ? data : (data.message || JSON.stringify(data));
  const prefix = ok ? '✅' : '❌';
  el.textContent += `\n[${time}] ${prefix} ${msg}`;
  if (autoScrollEnabled) {
    el.scrollTop = el.scrollHeight;
  }
}

function toggleAutoScroll() {
  autoScrollEnabled = !autoScrollEnabled;
  const span = document.getElementById('auto-scroll-status');
  if (span) span.textContent = autoScrollEnabled ? 'ON' : 'OFF';
  showResult({ status: 'info', message: `Auto-Scroll ${autoScrollEnabled ? 'enabled' : 'disabled'}` }, true);
}

function clearResults() {
  const el = document.getElementById('result');
  if (el) el.textContent = 'Console cleared.';
}

function exportResults() {
  const el = document.getElementById('result');
  if (!el) return;
  const blob = new Blob([el.textContent], { type: 'text/plain' });
  const url = URL.createObjectURL(blob);
  const a = document.createElement('a');
  a.href = url; a.download = `drone_console_${Date.now()}.log`;
  document.body.appendChild(a);
  a.click();
  document.body.removeChild(a);
  URL.revokeObjectURL(url);
  showResult({ status: 'success', message: 'Console exported' }, true);
}

/* ---------------------- Fetch Helpers ---------------------- */
async function apiGet(path) {
  const r = await fetch(path);
  return r.json();
}

async function apiPost(path, body = {}) {

  const r = await fetch(path, {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: Object.keys(body).length ? JSON.stringify(body) : null
  });
  const data = await r.json().catch(() => ({}));
  if (!r.ok) {
    throw new Error(data?.message || `HTTP ${r.status}`);
  }
  return data;
}

/* ---------------------- Tab Management ---------------------- */
function switchTab(tabName) {
  document.querySelectorAll('.tab-content').forEach(t => t.classList.remove('active'));
  document.querySelectorAll('.tab-btn').forEach(b => b.classList.remove('active'));
  const target = document.getElementById(`${tabName}-tab`);
  const btn = Array.from(document.querySelectorAll('.tab-btn')).find(b => b.textContent.toLowerCase().includes(tabName.split('-')[0]));
  if (target) target.classList.add('active');
  if (btn) btn.classList.add('active');
}

/* ---------------------- Connection ---------------------- */
async function connectDrone() {
  try {

    const connStr = (document.getElementById('connection-string')?.value || '').trim();
    console.log("click Connect Drone Function" + connStr);
    const data = await apiPost('/connect/open', { connection_string: connStr || undefined });
    setConnectionIndicator(true);
    showResult(data, true);
    await refreshStatus();
  } catch (e) {
    setConnectionIndicator(false);
    showResult({ status: 'error', message: `Connect failed: ${e.message}` }, false);
  }
}

async function disconnectDrone() {
  try {
    const data = await apiPost('/connect/close');
    setConnectionIndicator(false);
    showResult(data, true);
  } catch (e) {
    showResult({ status: 'error', message: `Disconnect failed: ${e.message}` }, false);
  }
}

function setConnectionIndicator(connected) {
  const indicator = document.getElementById('connection-indicator');
  const status = document.getElementById('connection-status');
  if (indicator) {
    indicator.textContent = connected ? '🟢 CONNECTED' : '🔴 DISCONNECTED';
    indicator.classList.toggle('connected', connected);
    indicator.classList.toggle('disconnected', !connected);
  }
  if (status) {
    status.textContent = connected ? '✅ ONLINE' : '❌ OFFLINE';
  }
}

/* ---------------------- Arming & Disarm ---------------------- */
async function smartArm() {
  try {
    const data = await apiPost('/arm/smart');
    showResult(data, true);
    await getQuickStatus();
  } catch (e) {
    showResult({ status: 'error', message: `Smart ARM failed: ${e.message}` }, false);
  }
}

async function simpleArm() {
  try {
    const data = await apiPost('/arm/simple');
    showResult(data, true);
    await getQuickStatus();
  } catch (e) {
    showResult({ status: 'error', message: `Simple ARM failed: ${e.message}` }, false);
  }
}

async function forceArm() {
  try {
    // Prefer the dedicated forcearm router if present
    const data = await apiPost('/forcearm/force', { bypass_all_safety: false }).catch(async () => {
      // Fallback to /arm/force if /forcearm is not present
      return apiPost('/arm/force');
    });
    showResult(data, true);
    await getQuickStatus();
  } catch (e) {
    showResult({ status: 'error', message: `Force ARM failed: ${e.message}` }, false);
  }
}

async function disarmDrone() {
  try {
    // Prefer safe disarm from disarm module; fallback to /arm/disarm
    const data = await apiPost('/disarm/safe').catch(async () => apiPost('/arm/disarm'));
    showResult(data, true);
    await getQuickStatus();
  } catch (e) {
    showResult({ status: 'error', message: `Disarm failed: ${e.message}` }, false);
  }
}

async function emergencyStop() {
  try {
    // Cut throttle first, then emergency disarm
    await apiPost('/throttle/cut').catch(() => {});
    const data = await apiPost('/disarm/emergency');
    showResult(data, true);
    await getQuickStatus();
  } catch (e) {
    showResult({ status: 'error', message: `Emergency stop failed: ${e.message}` }, false);
  }
}

/* ---------------------- Modes & Sequences ---------------------- */
async function setMode() {
  try {
    const modeSel = document.getElementById('flight-mode');
    const mode = (modeSel?.value || 'LOITER').toUpperCase();
    const data = await apiPost('/mode/set', { mode });
    showResult(data, true);
    await getQuickStatus();
  } catch (e) {
    showResult({ status: 'error', message: `Set mode failed: ${e.message}` }, false);
  }
}

async function returnToLaunch() {
  try {
    const data = await apiPost('/mode/emergency', { mode: 'RTL' });
    showResult(data, true);
  } catch (e) {
    showResult({ status: 'error', message: `RTL failed: ${e.message}` }, false);
  }
}

async function emergencyLand() {
  try {
    const data = await apiPost('/mode/set', { mode: 'LAND' });
    showResult(data, true);
  } catch (e) {
    showResult({ status: 'error', message: `Emergency land failed: ${e.message}` }, false);
  }
}

async function takeoffSequence() {
  try {
    // Enter GUIDED then send takeoff command
    await apiPost('/guided/enter');
    const alt = parseFloat(document.getElementById('wp-alt')?.value || 10);
    const data = await apiPost('/guided/takeoff', { speed: alt }); // using 'speed' field to pass altitude per router signature
    showResult(data, true);
  } catch (e) {
    showResult({ status: 'error', message: `Takeoff failed: ${e.message}` }, false);
  }
}

async function landingSequence() {
  try {
    const data = await apiPost('/guided/land').catch(async () => apiPost('/mode/set', { mode: 'LAND' }));
    showResult(data, true);
  } catch (e) {
    showResult({ status: 'error', message: `Landing failed: ${e.message}` }, false);
  }
}

/* ---------------------- Throttle ---------------------- */
function updateThrottleDisplay() {
  const slider = document.getElementById('throttle-slider');
  const box = document.getElementById('throttle-value');
  const disp = document.getElementById('throttle-display');
  if (!slider || !box || !disp) return;
  box.value = slider.value;
  const pct = ((parseInt(slider.value) - 1000) / 10).toFixed(1);
  disp.textContent = `${slider.value} (${pct}%)`;
}

function updateThrottleSlider() {
  const slider = document.getElementById('throttle-slider');
  const box = document.getElementById('throttle-value');
  const disp = document.getElementById('throttle-display');
  if (!slider || !box || !disp) return;
  slider.value = box.value;
  const pct = ((parseInt(box.value) - 1000) / 10).toFixed(1);
  disp.textContent = `${box.value} (${pct}%)`;
}

async function setThrottle() {
  try {
    const val = parseInt(document.getElementById('throttle-value')?.value || '1500', 10);
    const data = await apiPost('/throttle/set', { throttle: val });
    showResult(data, true);
  } catch (e) {
    showResult({ status: 'error', message: `Throttle failed: ${e.message}` }, false);
  }
}

/* ---------------------- Status & Health ---------------------- */
async function getQuickStatus() {
  try {
    const data = await apiGet('/status/quick');
    setConnectionIndicator(!!data.connected);
    updateStatusFields(data);
    showResult({ status: 'success', message: 'Quick status updated' }, true);
  } catch (e) {
    showResult({ status: 'error', message: `Quick status failed: ${e.message}` }, false);
  }
}

async function getFullStatus() {
  try {
    const s = await apiPost('/status/complete');
    setConnectionIndicator(!!s.system?.connected);
    // Flight
    document.getElementById('armed-status').textContent = s.flight?.armed ? '✅ ARMED' : '❌ DISARMED';
    document.getElementById('mode-status').textContent = s.flight?.mode || 'UNKNOWN';
    // GPS
    document.getElementById('gps-status').textContent = `${s.gps?.satellites_visible || 0} SAT`;
    // Battery
    document.getElementById('battery-status').textContent = `${(s.battery?.voltage || 0).toFixed(1)}V`;
    // Position
    const lat = s.location?.latitude || 0;
    const lon = s.location?.longitude || 0;
    if (lat && lon) {
      document.getElementById('position-status').textContent = `${lat.toFixed(6)}, ${lon.toFixed(6)}`;
      dronePosition = { lat, lon };
    } else {
      document.getElementById('position-status').textContent = 'No Fix';
    }
    // Pre-arm checks
    renderPreArmChecks(s.pre_arm_checks || {});
    updateStatusInfo('Full status fetched');
    showResult({ status: 'success', message: 'Full status updated' }, true);
  } catch (e) {
    showResult({ status: 'error', message: `Full status failed: ${e.message}` }, false);
  }
}

async function refreshStatus() {
  await getQuickStatus();
  await getFullStatus();
}

async function getPreArmChecks() {
  try {
    const s = await apiGet('/status/prearm');
    renderPreArmChecks(s);
    showResult({ status: 'success', message: 'Pre-arm checks updated' }, true);
  } catch (e) {
    showResult({ status: 'error', message: `Pre-arm checks failed: ${e.message}` }, false);
  }
}

async function getHealthCheck() {
  try {
    const s = await apiGet('/status/health');
    showResult({ status: 'success', message: `Health: ${s.overall}` }, true);
  } catch (e) {
    showResult({ status: 'error', message: `Health check failed: ${e.message}` }, false);
  }
}

function updateStatusFields(q) {
  document.getElementById('armed-status').textContent = q.armed ? '✅ ARMED' : '❌ DISARMED';
  document.getElementById('mode-status').textContent = q.mode || 'UNKNOWN';
  if (typeof q.gps_sats === 'number') document.getElementById('gps-status').textContent = `${q.gps_sats} SAT`;
  if (typeof q.battery_voltage === 'number') document.getElementById('battery-status').textContent = `${q.battery_voltage.toFixed(1)}V`;
  updateStatusInfo('Quick status fetched');
}

function updateStatusInfo(text) {
  const el = document.getElementById('status-update-info');
  if (el) {
    el.textContent = `Status: ${text} | Mode: On-Demand Only`;
  }
}

function renderPreArmChecks(checks) {
  const holder = document.getElementById('pre-arm-checks');
  if (!holder) return;
  holder.innerHTML = '';
  Object.entries(checks).forEach(([k, info]) => {
    const status = info.status || 'UNKNOWN';
    const msg = info.message || '';
    const div = document.createElement('div');
    div.className = `check-item ${status.toLowerCase()}`;
    div.textContent = `${k.toUpperCase()}: ${status} - ${msg}`;
    holder.appendChild(div);
  });
}

/* ---------------------- Mission (AUTO) ---------------------- */
async function addWaypoint() {
  try {
    const lat = parseFloat(document.getElementById('wp-lat').value);
    const lon = parseFloat(document.getElementById('wp-lon').value);
    const alt = parseFloat(document.getElementById('wp-alt').value || 10);
    const action = document.getElementById('wp-action').value || 'WAYPOINT';
    const data = await apiPost('/mission/waypoint', { lat, lon, alt, action });
    showResult(data, true);
    await getMissionStatus();
  } catch (e) {
    showResult({ status: 'error', message: `Add waypoint failed: ${e.message}` }, false);
  }
}

async function uploadMission() {
  try {
    const data = await apiPost('/mission/upload');
    showResult(data, true);
    await getMissionStatus();
  } catch (e) {
    showResult({ status: 'error', message: `Upload mission failed: ${e.message}` }, false);
  }
}

async function startMission() {
  try {
    const data = await apiPost('/mission/start');
    showResult(data, true);
    await getMissionStatus();
  } catch (e) {
    showResult({ status: 'error', message: `Start mission failed: ${e.message}` }, false);
  }
}

async function pauseMission() {
  try {
    const data = await apiPost('/mission/pause');
    showResult(data, true);
    await getMissionStatus();
  } catch (e) {
    showResult({ status: 'error', message: `Pause mission failed: ${e.message}` }, false);
  }
}

async function resumeMission() {
  try {
    const data = await apiPost('/mission/resume');
    showResult(data, true);
    await getMissionStatus();
  } catch (e) {
    showResult({ status: 'error', message: `Resume mission failed: ${e.message}` }, false);
  }
}

async function stopMission() {
  try {
    const data = await apiPost('/mission/stop');
    showResult(data, true);
    await getMissionStatus();
  } catch (e) {
    showResult({ status: 'error', message: `Stop mission failed: ${e.message}` }, false);
  }
}

async function clearMission() {
  try {
    const data = await apiPost('/mission/clear');
    showResult(data, true);
    await getMissionStatus();
  } catch (e) {
    showResult({ status: 'error', message: `Clear mission failed: ${e.message}` }, false);
  }
}

async function getMissionStatus() {
  try {
    const s = await apiGet('/mission/status');
    document.getElementById('mission-status').textContent = s.mission_status || 'UNKNOWN';
    document.getElementById('current-waypoint').textContent = (s.current_waypoint ?? '-') + '';
    document.getElementById('waypoint-count').textContent = (s.total_waypoints ?? 0) + '';
    showResult({ status: 'success', message: 'Mission status updated' }, true);
  } catch (e) {
    showResult({ status: 'error', message: `Get mission status failed: ${e.message}` }, false);
  }
}

/* ---------------------- Guided Control ---------------------- */
async function enterGuidedMode() {
  try {
    const data = await apiPost('/guided/enter');
    showResult(data, true);
    await getGuidedStatus();
  } catch (e) {
    showResult({ status: 'error', message: `Enter GUIDED failed: ${e.message}` }, false);
  }
}

async function exitGuidedMode() {
  try {
    const data = await apiPost('/guided/exit');
    showResult(data, true);
    await getGuidedStatus();
  } catch (e) {
    showResult({ status: 'error', message: `Exit GUIDED failed: ${e.message}` }, false);
  }
}

async function holdPosition() {
  try {
    const data = await apiPost('/guided/hold');
    showResult(data, true);
    await getGuidedStatus();
  } catch (e) {
    showResult({ status: 'error', message: `Hold position failed: ${e.message}` }, false);
  }
}

async function getGuidedStatus() {
  try {
    const s = await apiGet('/guided/status');
    document.getElementById('guided-status').textContent = s.guided_status || 'IDLE';
    document.getElementById('queue-length').textContent = (s.queue_length || 0) + '';
    // target distance shown when a target exists and live pos is known
    const distEl = document.getElementById('target-distance');
    if (s.current_target && dronePosition.lat && dronePosition.lon) {
      const d = await apiGet(`/guided/distance_to_target?lat=${dronePosition.lat}&lon=${dronePosition.lon}`);
      distEl.textContent = (d.distance_m || 0).toFixed(1) + ' m';
    } else {
      distEl.textContent = '-';
    }
    showResult({ status: 'success', message: 'Guided status updated' }, true);
  } catch (e) {
    showResult({ status: 'error', message: `Guided status failed: ${e.message}` }, false);
  }
}

async function gotoLocation() {
  try {
    const lat = parseFloat(document.getElementById('goto-lat').value);
    const lon = parseFloat(document.getElementById('goto-lon').value);
    const alt = parseFloat(document.getElementById('goto-alt').value || 10);
    const data = await apiPost('/guided/goto', { lat, lon, alt });
    showResult(data, true);
    await getGuidedStatus();
  } catch (e) {
    showResult({ status: 'error', message: `Goto failed: ${e.message}` }, false);
  }
}

async function addToQueue() {
  try {
    const lat = parseFloat(document.getElementById('goto-lat').value);
    const lon = parseFloat(document.getElementById('goto-lon').value);
    const alt = parseFloat(document.getElementById('goto-alt').value || 10);
    const data = await apiPost('/guided/queue/add', { lat, lon, alt });
    showResult(data, true);
    await getGuidedStatus();
  } catch (e) {
    showResult({ status: 'error', message: `Add to queue failed: ${e.message}` }, false);
  }
}

async function gotoRelative() {
  try {
    const north = parseFloat(document.getElementById('rel-north').value || 0);
    const east = parseFloat(document.getElementById('rel-east').value || 0);
    const down = parseFloat(document.getElementById('rel-down').value || 0);
    const data = await apiPost('/guided/goto_relative', { north, east, down });
    showResult(data, true);
    await getGuidedStatus();
  } catch (e) {
    showResult({ status: 'error', message: `Relative move failed: ${e.message}` }, false);
  }
}

async function executeQueue() {
  try {
    const data = await apiPost('/guided/queue/execute');
    showResult(data, true);
    await getGuidedStatus();
  } catch (e) {
    showResult({ status: 'error', message: `Execute queue failed: ${e.message}` }, false);
  }
}

async function clearQueue() {
  try {
    const data = await apiPost('/guided/queue/clear');
    showResult(data, true);
    await getGuidedStatus();
  } catch (e) {
    showResult({ status: 'error', message: `Clear queue failed: ${e.message}` }, false);
  }
}

/* ---------------------- Leaflet Map & Mission List ---------------------- */
function initializeMap() {
  if (missionMap) return;
  missionMap = L.map('mission-map').setView([17.407667, 78.508312], 14);
  L.tileLayer('https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png', {
    attribution: '&copy; OSM'
  }).addTo(missionMap);

  missionMap.on('click', (e) => {
    const lat = e.latlng.lat;
    const lon = e.latlng.lng;
    const alt = parseFloat(document.getElementById('quick-alt')?.value || 10);
    const action = (document.getElementById('quick-action')?.value || 'WAYPOINT').toUpperCase();
    const speed = parseFloat(document.getElementById('quick-speed')?.value || 5);
    pushMapWaypoint({ lat, lon, alt, action, speed });
    renderWaypointTable();
  });

  showResult({ status: 'success', message: 'Map initialized' }, true);
}

function pushMapWaypoint(wp) {
  missionWaypoints.push(wp);
  const marker = L.marker([wp.lat, wp.lon], { draggable: false }).addTo(missionMap);
  marker.bindPopup(`${wp.action} @ ${wp.lat.toFixed(6)}, ${wp.lon.toFixed(6)} alt ${wp.alt}m`);
  marker.on('contextmenu', () => {
    missionMap.removeLayer(marker);
    const idx = waypointMarkers.indexOf(marker);
    if (idx >= 0) waypointMarkers.splice(idx, 1);
    removeWaypointByCoord(wp.lat, wp.lon);
    renderWaypointTable();
  });
  waypointMarkers.push(marker);
  updateWaypointCountBadges();
}

function removeWaypointByCoord(lat, lon) {
  missionWaypoints = missionWaypoints.filter(w => !(Math.abs(w.lat - lat) < 1e-7 && Math.abs(w.lon - lon) < 1e-7));
  updateWaypointCountBadges();
}

function updateWaypointCountBadges() {
  const disp = document.getElementById('waypoint-count-display');
  const countTop = document.getElementById('waypoint-count');
  const len = missionWaypoints.length;
  if (disp) disp.textContent = `${len}`;
  if (countTop) countTop.textContent = `${len}`;
}

function renderWaypointTable() {
  const body = document.getElementById('waypoint-table-body');
  if (!body) return;
  body.innerHTML = '';
  if (missionWaypoints.length === 0) {
    const tr = document.createElement('tr');
    tr.className = 'empty-waypoints';
    tr.innerHTML = `<td colspan="6" style="text-align:center;color:#999;padding:20px;">No waypoints. Click on map to add.</td>`;
    body.appendChild(tr);
    return;
  }

  missionWaypoints.forEach((wp, idx) => {
    const tr = document.createElement('tr');
    tr.innerHTML = `
      <td>${idx + 1}</td>
      <td>${wp.action}</td>
      <td>${wp.lat.toFixed(6)}</td>
      <td>${wp.lon.toFixed(6)}</td>
      <td>${wp.alt}</td>
      <td>
        <button class="btn small danger" onclick="removeWaypointRow(${idx})">✖</button>
      </td>
    `;
    body.appendChild(tr);
  });
}

function removeWaypointRow(i) {
  const wp = missionWaypoints[i];
  if (wp) {
    const marker = waypointMarkers[i];
    if (marker && missionMap) missionMap.removeLayer(marker);
    missionWaypoints.splice(i, 1);
    waypointMarkers.splice(i, 1);
    renderWaypointTable();
    updateWaypointCountBadges();
  }
}

function clearWaypointList() {
  missionWaypoints = [];
  waypointMarkers.forEach(m => missionMap && missionMap.removeLayer(m));
  waypointMarkers = [];
  renderWaypointTable();
  updateWaypointCountBadges();
}

async function uploadMapMission() {
  try {
    if (missionWaypoints.length === 0) {
      showResult({ status: 'error', message: 'No waypoints to upload' }, false);
      return;
    }
    // Clear existing mission on FC
    await apiPost('/mission/clear').catch(() => {});
    // Push waypoints then upload
    for (const wp of missionWaypoints) {
      await apiPost('/mission/waypoint', {
        lat: wp.lat, lon: wp.lon, alt: wp.alt,
        action: wp.action || 'WAYPOINT',
        speed: wp.speed || 5.0
      });
    }
    const data = await apiPost('/mission/upload');
    showResult(data, true);
    await getMissionStatus();
  } catch (e) {
    showResult({ status: 'error', message: `Map mission upload failed: ${e.message}` }, false);
  }
}

function addQuickWaypoint() {
  const action = (document.getElementById('quick-action')?.value || 'WAYPOINT').toUpperCase();
  const lat = parseFloat(document.getElementById('quick-lat')?.value);
  const lon = parseFloat(document.getElementById('quick-lon')?.value);
  const alt = parseFloat(document.getElementById('quick-alt')?.value || 10);
  const speed = parseFloat(document.getElementById('quick-speed')?.value || 5);
  if (isNaN(lat) || isNaN(lon)) {
    showResult({ status: 'error', message: 'Enter valid lat/lon for Quick Add' }, false);
    return;
  }
  pushMapWaypoint({ lat, lon, alt, action, speed });
  renderWaypointTable();
}

function clearMapWaypoints() {
  clearWaypointList();
  showResult({ status: 'success', message: 'All map waypoints cleared' }, true);
}

/* ---------------------- Drone Marker Helpers ---------------------- */
async function getDroneLocation() {
  try {
    const s = await apiPost('/status/complete');
    const lat = s?.location?.latitude;
    const lon = s?.location?.longitude;
    if (typeof lat === 'number' && typeof lon === 'number' && !Number.isNaN(lat) && !Number.isNaN(lon)) {
      return { lat, lon };
    }
  } catch (_) {}
  return null;
}

async function addSimpleDroneMarker() {
  if (!missionMap) {
    showResult({ status: 'error', message: 'Map not initialized' }, false);
    return;
  }
  if (droneMarker) {
    missionMap.removeLayer(droneMarker);
  }
  const fresh = await getDroneLocation();
  const lat = fresh?.lat || dronePosition.lat || 17.407667;
  const lon = fresh?.lon || dronePosition.lon || 78.508312;

  dronePosition = { lat, lon };
  droneMarker = L.circleMarker([lat, lon], {
    radius: 15,
    fillColor: '#4caf50',
    color: 'white',
    weight: 3,
    opacity: 1,
    fillOpacity: 1,
    className: 'simple-drone-marker'
  }).addTo(missionMap);

  droneMarker.bindPopup(`
    <div style="color: black; font-weight: bold; text-align: center;">
      <h4 style="margin: 0 0 10px 0; color: #4caf50;">🚁 DRONE POSITION</h4>
      <p>Lat: ${lat.toFixed(6)}<br>Lon: ${lon.toFixed(6)}</p>
      <button onclick="centerOnDrone()" style="background:#2196f3;color:white;border:none;padding:5px 10px;border-radius:3px;margin:2px;cursor:pointer;">Center</button>
    </div>
  `);

  missionMap.setView([lat, lon], 16);
  showResult({ status: 'success', message: 'Simple drone marker added', details: `Position: (${lat}, ${lon})` }, true);
}

function centerOnDrone() {
  if (missionMap && dronePosition.lat && dronePosition.lon) {
    missionMap.setView([dronePosition.lat, dronePosition.lon], 16);
  }
}

function testDroneMarker() {
  if (!missionMap) {
    switchTab('map');
    setTimeout(() => testDroneMarker(), 600);
    return;
  }
  if (droneMarker) {
    missionMap.removeLayer(droneMarker);
  }
  const testLat = 17.407667;
  const testLon = 78.508312;
  droneMarker = L.marker([testLat, testLon], {
    icon: L.divIcon({
      className: 'test-drone-icon',
      html: '<div style="background: #ff0000; color: white; width: 30px; height: 30px; border-radius: 50%; display: flex; align-items: center; justify-content: center; font-size: 16px; border: 3px solid white; box-shadow: 0 0 10px rgba(255,0,0,0.8); animation: pulse 2s infinite;">🚁</div>',
      iconSize: [30, 30],
      iconAnchor: [15, 15]
    })
  }).addTo(missionMap);
  droneMarker.bindPopup(`
    <div style="text-align: center; color: black; font-weight: bold;">
      <h4 style="color: #ff0000;">🚁 TEST DRONE</h4>
      <p>Lat: ${testLat}<br>Lon: ${testLon}</p>
      <button onclick="centerOnDrone()" style="background:#2196f3;color:white;border:none;padding:5px 10px;border-radius:3px;cursor:pointer;">Center</button>
    </div>
  `).openPopup();
  dronePosition = { lat: testLat, lon: testLon };
  missionMap.setView([testLat, testLon], 16);
  showResult({ status: 'success', message: 'RED test drone marker added' }, true);
}

function forceMapRefresh() {
  if (missionMap) {
    try { missionMap.remove(); missionMap = null; } catch (_) {}
  }
  setTimeout(() => {
    initializeMap();
    setTimeout(() => testDroneMarker(), 500);
  }, 200);
}

/* ---------------------- Quick Add Buttons ---------------------- */
function addTakeoffWaypoint() {
  pushMapWaypoint({ action: 'TAKEOFF', lat: dronePosition.lat || 0, lon: dronePosition.lon || 0, alt: parseFloat(document.getElementById('quick-alt')?.value || 10), speed: 5 });
  renderWaypointTable();
}

function addLandWaypoint() {
  pushMapWaypoint({ action: 'LAND', lat: dronePosition.lat || 0, lon: dronePosition.lon || 0, alt: 0, speed: 0 });
  renderWaypointTable();
}

function addRTLWaypoint() {
  pushMapWaypoint({ action: 'RTL', lat: dronePosition.lat || 0, lon: dronePosition.lon || 0, alt: 0, speed: 0 });
  renderWaypointTable();
}

/* ---------------------- DOM Ready ---------------------- */
document.addEventListener('DOMContentLoaded', () => {
  try {
    initializeMap();
    updateThrottleDisplay();
    showResult({ status: 'info', message: 'Drone Controller v16.x - UI ready' }, true);
  } catch (e) {
    showResult({ status: 'error', message: `Initialization error: ${e.message}` }, false);
  }
});
