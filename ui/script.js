// Global variables for mission planning
let missionMap;
let droneMarker;
let waypoints = [];
let missionWaypoints = [];
let currentTab = 'status';
let dronePosition = { lat: 0, lon: 0 };
let isConnected = false;
let isArmed = false;
let autoScrollEnabled = true;
let resultHistory = [];

// Initialize mission planner
document.addEventListener('DOMContentLoaded', function() {
    updateThrottleDisplay();
    updateStatusInfo("System ready - Status monitoring: ON-DEMAND", "normal");

    // Auto-connect after 2 seconds
    setTimeout(connectDrone, 2000);

    showResult({
        status: 'info',
        message: 'Drone Controller v16.0 - Mission Planner loaded',
        details: 'Features: Auto Mission, Guided Mode, Interactive Map',
        recommendations: [
            'Connect to drone first',
            'Use Map tab for visual mission planning',
            'Auto Mission for autonomous flight',
            'Guided Mode for real-time control'
        ]
    }, true);

    console.log('🚁 Drone Mission Planner v16.0 Initialized');
});

// Tab Management
function switchTab(tabName) {
    // Hide all tabs
    document.querySelectorAll('.tab-content').forEach(tab => {
        tab.classList.remove('active');
    });

    document.querySelectorAll('.tab-btn').forEach(btn => {
        btn.classList.remove('active');
    });

    // Show selected tab
    document.getElementById(tabName + '-tab').classList.add('active');
    event.target.classList.add('active');

    currentTab = tabName;

    // Initialize map when map tab is accessed
    if (tabName === 'map' && !missionMap) {
        setTimeout(initializeMap, 100);
    }
}

// Map Management
function initializeMap() {
    if (missionMap) return;

    // Initialize map centered on default location (San Francisco)
    missionMap = L.map('mission-map').setView([37.7749, -122.4194], 13);

    // Add tile layer
    L.tileLayer('https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png', {
        attribution: '© OpenStreetMap contributors',
        maxZoom: 19
    }).addTo(missionMap);

    // Add click handler for adding waypoints
    missionMap.on('click', function(e) {
        addWaypointToMap(e.latlng.lat, e.latlng.lng);
    });

    // Add context menu for removing waypoints
    missionMap.on('contextmenu', function(e) {
        e.originalEvent.preventDefault();
        removeNearestWaypoint(e.latlng.lat, e.latlng.lng);
    });

    console.log('🗺️ Mission map initialized');
    showResult({status: 'success', message: 'Mission map initialized successfully'}, true);
}

function addWaypointToMap(lat, lon, alt = 10) {
    if (!missionMap) return;

    const waypoint = {
        seq: missionWaypoints.length,
        lat: lat,
        lon: lon,
        alt: alt,
        action: 'WAYPOINT'
    };

    missionWaypoints.push(waypoint);

    // Create marker
    const marker = L.circleMarker([lat, lon], {
        radius: 8,
        fillColor: '#2196f3',
        color: 'white',
        weight: 2,
        opacity: 1,
        fillOpacity: 0.8
    }).addTo(missionMap);

    // Add popup
    marker.bindPopup(`
        <div style="color: white; font-weight: bold;">
            <b>Waypoint ${waypoint.seq + 1}</b><br>
            Lat: ${lat.toFixed(6)}<br>
            Lon: ${lon.toFixed(6)}<br>
            Alt: ${alt}m<br>
            <button onclick="removeWaypointFromMap(${waypoint.seq})" style="background:#f44336;color:white;border:none;padding:5px;border-radius:3px;margin-top:5px;cursor:pointer;">Remove</button>
        </div>
    `);

    waypoint.marker = marker;

    // Draw line to previous waypoint
    if (missionWaypoints.length > 1) {
        const prevWP = missionWaypoints[missionWaypoints.length - 2];
        const line = L.polyline([
            [prevWP.lat, prevWP.lon],
            [lat, lon]
        ], {color: '#2196f3', weight: 3, opacity: 0.7}).addTo(missionMap);
        waypoint.line = line;
    }

    updateWaypointCount();
    showResult({
        status: 'success',
        message: `Waypoint ${waypoint.seq + 1} added to map`,
        details: `Location: (${lat.toFixed(6)}, ${lon.toFixed(6)}, ${alt}m)`
    }, true);

    console.log(`📍 Waypoint ${waypoint.seq + 1} added to map at (${lat.toFixed(6)}, ${lon.toFixed(6)})`);
}

function removeWaypointFromMap(seq) {
    const wpIndex = missionWaypoints.findIndex(wp => wp.seq === seq);
    if (wpIndex === -1) return;

    const waypoint = missionWaypoints[wpIndex];

    // Remove marker and line
    if (waypoint.marker) {
        missionMap.removeLayer(waypoint.marker);
    }
    if (waypoint.line) {
        missionMap.removeLayer(waypoint.line);
    }

    // Remove from array
    missionWaypoints.splice(wpIndex, 1);

    // Resequence remaining waypoints
    missionWaypoints.forEach((wp, index) => {
        wp.seq = index;
        if (wp.marker) {
            wp.marker.getPopup().setContent(`
                <div style="color: white; font-weight: bold;">
                    <b>Waypoint ${index + 1}</b><br>
                    Lat: ${wp.lat.toFixed(6)}<br>
                    Lon: ${wp.lon.toFixed(6)}<br>
                    Alt: ${wp.alt}m<br>
                    <button onclick="removeWaypointFromMap(${index})" style="background:#f44336;color:white;border:none;padding:5px;border-radius:3px;margin-top:5px;cursor:pointer;">Remove</button>
                </div>
            `);
        }
    });

    updateWaypointCount();
    showResult({
        status: 'success',
        message: `Waypoint ${seq + 1} removed from map`,
        details: `${missionWaypoints.length} waypoints remaining`
    }, true);

    console.log(`📍 Waypoint ${seq + 1} removed from map`);
}

function removeNearestWaypoint(lat, lon) {
    if (missionWaypoints.length === 0) return;

    let nearestIndex = 0;
    let minDistance = Number.MAX_VALUE;

    missionWaypoints.forEach((wp, index) => {
        const distance = Math.sqrt(
            Math.pow(wp.lat - lat, 2) + Math.pow(wp.lon - lon, 2)
        );
        if (distance < minDistance) {
            minDistance = distance;
            nearestIndex = index;
        }
    });

    // Remove if within reasonable distance (about 100m at zoom 13)
    if (minDistance < 0.001) {
        removeWaypointFromMap(nearestIndex);
    }
}

function clearMapWaypoints() {
    if (!missionMap) {
        showResult({status: 'error', message: 'Map not initialized'}, false);
        return;
    }

    const waypointCount = missionWaypoints.length;

    missionWaypoints.forEach(wp => {
        if (wp.marker) missionMap.removeLayer(wp.marker);
        if (wp.line) missionMap.removeLayer(wp.line);
    });

    missionWaypoints = [];
    updateWaypointCount();

    showResult({
        status: 'success',
        message: `Map waypoints cleared (${waypointCount} removed)`
    }, true);
}

// Enhanced drone marker with visual indicators
function updateDroneMarker(lat, lon, heading = 0) {
    if (!lat || !lon || lat === 0 || lon === 0) return;

    dronePosition = { lat: lat, lon: lon };

    if (!missionMap) return;

    // Remove existing drone marker
    if (droneMarker) {
        missionMap.removeLayer(droneMarker);
    }

    // Create custom drone icon with animation
    const droneIcon = L.divIcon({
        className: 'drone-icon',
        html: `
            <div class="drone-marker-container">
                <div class="drone-pulse-ring"></div>
                <div class="drone-pulse-ring-2"></div>
                <div class="drone-main-marker" style="transform: rotate(${heading}deg)">
                    <div class="drone-body">🚁</div>
                    <div class="drone-direction-arrow">▲</div>
                </div>
                <div class="drone-label">DRONE</div>
            </div>
        `,
        iconSize: [60, 60],
        iconAnchor: [30, 30]
    });

    droneMarker = L.marker([lat, lon], { icon: droneIcon }).addTo(missionMap);

    droneMarker.bindPopup(`
        <div style="color: white; font-weight: bold; text-align: center;">
            <h4 style="margin: 0 0 10px 0; color: #4caf50;">🚁 DRONE POSITION</h4>
            <div style="background: rgba(0,0,0,0.3); padding: 8px; border-radius: 5px; margin: 5px 0;">
                <strong>Coordinates:</strong><br>
                Lat: ${lat.toFixed(6)}<br>
                Lon: ${lon.toFixed(6)}
            </div>
            <div style="background: rgba(0,0,0,0.3); padding: 8px; border-radius: 5px; margin: 5px 0;">
                <strong>Heading:</strong> ${heading}°
            </div>
            <button onclick="centerOnDrone()" style="background:#2196f3;color:white;border:none;padding:8px 16px;border-radius:5px;margin:5px;cursor:pointer;font-weight:bold;">🎯 Center Map</button>
            <button onclick="addDroneWaypoint()" style="background:#4caf50;color:white;border:none;padding:8px 16px;border-radius:5px;margin:5px;cursor:pointer;font-weight:bold;">📍 Add Waypoint Here</button>
        </div>
    `);

    console.log(`🚁 Enhanced drone marker updated: ${lat.toFixed(6)}, ${lon.toFixed(6)}, heading: ${heading}°`);
}

// Add waypoint at drone's current position
function addDroneWaypoint() {
    if (dronePosition.lat && dronePosition.lon) {
        addWaypointToMap(dronePosition.lat, dronePosition.lon, 10);
        showResult({
            status: 'success',
            message: 'Waypoint added at drone position',
            details: `Location: (${dronePosition.lat.toFixed(6)}, ${dronePosition.lon.toFixed(6)})`
        }, true);
    }
}

// Enhanced center drone with visual feedback
function centerOnDrone() {
    if (!missionMap) {
        showResult({status: 'error', message: 'Map not initialized. Switch to Map tab first.'}, false);
        return;
    }

    if (!dronePosition.lat || dronePosition.lat === 0) {
        showResult({status: 'error', message: 'No drone position available. Connect and get status first.'}, false);
        return;
    }

    // Zoom level 20 gives approximately 4 meter view
    missionMap.setView([dronePosition.lat, dronePosition.lon], 20);

    // Flash the drone marker for visual feedback
    if (droneMarker) {
        const markerElement = droneMarker.getElement();
        if (markerElement) {
            markerElement.classList.add('drone-flash');
            setTimeout(() => {
                markerElement.classList.remove('drone-flash');
            }, 2000);
        }
    }

    showResult({
        status: 'success',
        message: 'Map centered on drone position',
        details: `Location: (${dronePosition.lat.toFixed(6)}, ${dronePosition.lon.toFixed(6)}) at 4m zoom`
    }, true);

    console.log(`🎯 Map centered on drone: ${dronePosition.lat}, ${dronePosition.lon}`);
}

function updateWaypointCount() {
    const countElement = document.getElementById('waypoint-count');
    if (countElement) {
        countElement.textContent = missionWaypoints.length;
    }
}

// FIXED: uploadMapMission function
async function uploadMapMission() {
    if (!missionMap) {
        showResult({status: 'error', message: 'Map not initialized'}, false);
        return;
    }

    if (missionWaypoints.length === 0) {
        showResult({status: 'error', message: 'No waypoints to upload. Click on map to add waypoints first.'}, false);
        return;
    }

    try {
        showResult({status: 'info', message: `Uploading ${missionWaypoints.length} waypoints from map...`}, true);

        // First, clear existing mission
        try {
            await fetch('/auto_mission/clear', { method: 'POST' });
        } catch (e) {
            console.log('Clear mission failed, continuing...');
        }

        // Add each waypoint to backend
        let successCount = 0;
        for (const wp of missionWaypoints) {
            try {
                const response = await fetch('/auto_mission/add_waypoint', {
                    method: 'POST',
                    headers: {'Content-Type': 'application/json'},
                    body: JSON.stringify({
                        lat: wp.lat,
                        lon: wp.lon,
                        alt: wp.alt,
                        action: wp.action || 'WAYPOINT'
                    })
                });

                if (response.ok) {
                    successCount++;
                } else {
                    console.log(`Failed to add waypoint ${wp.seq + 1}`);
                }
            } catch (error) {
                console.log(`Error adding waypoint ${wp.seq + 1}: ${error}`);
            }
        }

        if (successCount === 0) {
            showResult({status: 'error', message: 'Failed to add any waypoints to mission'}, false);
            return;
        }

        // Upload mission to drone
        const uploadResponse = await fetch('/auto_mission/upload', { method: 'POST' });
        const data = await uploadResponse.json();

        if (uploadResponse.ok) {
            const statusElement = document.getElementById('mission-status');
            if (statusElement) {
                statusElement.textContent = 'READY';
            }
            showResult({
                status: 'success',
                message: `Mission uploaded successfully!`,
                details: `${successCount}/${missionWaypoints.length} waypoints uploaded`,
                recommendations: ['Mission is ready to start', 'Switch to Auto Mission tab to control']
            }, true);
        } else {
            showResult(data, false);
        }

    } catch (error) {
        showResult({
            status: 'error',
            message: 'Mission upload failed',
            details: error.message
        }, false);
    }
}

// Auto Mission Functions
async function uploadMission() {
    if (missionWaypoints.length === 0) {
        showResult({status: 'error', message: 'No waypoints to upload. Use Map tab or add waypoints manually.'}, false);
        return;
    }

    // Use the map upload function
    return uploadMapMission();
}

async function startMission() {
    try {
        const response = await fetch('/auto_mission/start', { method: 'POST' });
        const data = await response.json();
        showResult(data, response.ok);

        if (response.ok) {
            const statusElement = document.getElementById('mission-status');
            if (statusElement) {
                statusElement.textContent = 'ACTIVE';
            }
        }
    } catch (error) {
        showResult({status: 'error', message: 'Start mission failed: ' + error.message}, false);
    }
}

async function pauseMission() {
    try {
        const response = await fetch('/auto_mission/pause', { method: 'POST' });
        const data = await response.json();
        showResult(data, response.ok);

        if (response.ok) {
            const statusElement = document.getElementById('mission-status');
            if (statusElement) {
                statusElement.textContent = 'PAUSED';
            }
        }
    } catch (error) {
        showResult({status: 'error', message: 'Pause mission failed: ' + error.message}, false);
    }
}

async function resumeMission() {
    try {
        const response = await fetch('/auto_mission/resume', { method: 'POST' });
        const data = await response.json();
        showResult(data, response.ok);

        if (response.ok) {
            const statusElement = document.getElementById('mission-status');
            if (statusElement) {
                statusElement.textContent = 'ACTIVE';
            }
        }
    } catch (error) {
        showResult({status: 'error', message: 'Resume mission failed: ' + error.message}, false);
    }
}

async function stopMission() {
    try {
        const response = await fetch('/auto_mission/stop', { method: 'POST' });
        const data = await response.json();
        showResult(data, response.ok);

        if (response.ok) {
            const statusElement = document.getElementById('mission-status');
            if (statusElement) {
                statusElement.textContent = 'ABORTED';
            }
        }
    } catch (error) {
        showResult({status: 'error', message: 'Stop mission failed: ' + error.message}, false);
    }
}

async function clearMission() {
    try {
        const response = await fetch('/auto_mission/clear', { method: 'POST' });
        const data = await response.json();
        showResult(data, response.ok);

        if (response.ok) {
            clearMapWaypoints();
            const statusElement = document.getElementById('mission-status');
            const currentWPElement = document.getElementById('current-waypoint');
            if (statusElement) {
                statusElement.textContent = 'IDLE';
            }
            if (currentWPElement) {
                currentWPElement.textContent = '-';
            }
        }
    } catch (error) {
        showResult({status: 'error', message: 'Clear mission failed: ' + error.message}, false);
    }
}

async function getMissionStatus() {
    try {
        const response = await fetch('/auto_mission/status');
        const data = await response.json();
        showResult(data, response.ok);

        if (response.ok) {
            const statusElement = document.getElementById('mission-status');
            const currentWPElement = document.getElementById('current-waypoint');
            if (statusElement) {
                statusElement.textContent = data.mission_status || 'UNKNOWN';
            }
            if (currentWPElement) {
                currentWPElement.textContent = data.current_waypoint || '-';
            }
        }
    } catch (error) {
        showResult({status: 'error', message: 'Get mission status failed: ' + error.message}, false);
    }
}

// Manual waypoint entry
async function addWaypoint() {
    const lat = parseFloat(document.getElementById('wp-lat').value);
    const lon = parseFloat(document.getElementById('wp-lon').value);
    const alt = parseFloat(document.getElementById('wp-alt').value) || 10;
    const action = document.getElementById('wp-action').value;

    if (isNaN(lat) || isNaN(lon)) {
        showResult({status: 'error', message: 'Invalid latitude or longitude'}, false);
        return;
    }

    try {
        const response = await fetch('/auto_mission/add_waypoint', {
            method: 'POST',
            headers: {'Content-Type': 'application/json'},
            body: JSON.stringify({
                lat: lat,
                lon: lon,
                alt: alt,
                action: action
            })
        });

        const data = await response.json();
        showResult(data, response.ok);

        if (response.ok) {
            // Add to map if map is initialized
            if (missionMap) {
                addWaypointToMap(lat, lon, alt);
            }

            // Clear input fields
            document.getElementById('wp-lat').value = '';
            document.getElementById('wp-lon').value = '';
            document.getElementById('wp-alt').value = '10';
        }
    } catch (error) {
        showResult({status: 'error', message: 'Add waypoint failed: ' + error.message}, false);
    }
}

// Guided Mode Functions
async function enterGuidedMode() {
    try {
        const response = await fetch('/guided_mission/enter_guided', { method: 'POST' });
        const data = await response.json();
        showResult(data, response.ok);

        if (response.ok) {
            const statusElement = document.getElementById('guided-status');
            if (statusElement) {
                statusElement.textContent = 'ACTIVE';
            }
        }
    } catch (error) {
        showResult({status: 'error', message: 'Enter guided mode failed: ' + error.message}, false);
    }
}

async function exitGuidedMode() {
    try {
        const response = await fetch('/guided_mission/exit_guided', { method: 'POST' });
        const data = await response.json();
        showResult(data, response.ok);

        if (response.ok) {
            const statusElement = document.getElementById('guided-status');
            if (statusElement) {
                statusElement.textContent = 'IDLE';
            }
        }
    } catch (error) {
        showResult({status: 'error', message: 'Exit guided mode failed: ' + error.message}, false);
    }
}

async function gotoLocation() {
    const lat = parseFloat(document.getElementById('goto-lat').value);
    const lon = parseFloat(document.getElementById('goto-lon').value);
    const alt = parseFloat(document.getElementById('goto-alt').value) || 10;

    if (isNaN(lat) || isNaN(lon)) {
        showResult({status: 'error', message: 'Invalid latitude or longitude'}, false);
        return;
    }

    try {
        const response = await fetch('/guided_mission/goto_location', {
            method: 'POST',
            headers: {'Content-Type': 'application/json'},
            body: JSON.stringify({
                lat: lat,
                lon: lon,
                alt: alt
            })
        });

        const data = await response.json();
        showResult(data, response.ok);

        if (response.ok) {
            const statusElement = document.getElementById('guided-status');
            if (statusElement) {
                statusElement.textContent = 'NAVIGATING';
            }
        }
    } catch (error) {
        showResult({status: 'error', message: 'Go to location failed: ' + error.message}, false);
    }
}

async function gotoRelative() {
    const north = parseFloat(document.getElementById('rel-north').value) || 0;
    const east = parseFloat(document.getElementById('rel-east').value) || 0;
    const down = parseFloat(document.getElementById('rel-down').value) || 0;

    try {
        const response = await fetch('/guided_mission/goto_relative', {
            method: 'POST',
            headers: {'Content-Type': 'application/json'},
            body: JSON.stringify({
                north: north,
                east: east,
                down: down
            })
        });

        const data = await response.json();
        showResult(data, response.ok);

        if (response.ok) {
            const statusElement = document.getElementById('guided-status');
            if (statusElement) {
                statusElement.textContent = 'NAVIGATING';
            }
        }
    } catch (error) {
        showResult({status: 'error', message: 'Relative movement failed: ' + error.message}, false);
    }
}

async function holdPosition() {
    try {
        const response = await fetch('/guided_mission/hold_position', { method: 'POST' });
        const data = await response.json();
        showResult(data, response.ok);

        if (response.ok) {
            const statusElement = document.getElementById('guided-status');
            if (statusElement) {
                statusElement.textContent = 'HOLDING';
            }
        }
    } catch (error) {
        showResult({status: 'error', message: 'Hold position failed: ' + error.message}, false);
    }
}

async function addToQueue() {
    const lat = parseFloat(document.getElementById('goto-lat').value);
    const lon = parseFloat(document.getElementById('goto-lon').value);
    const alt = parseFloat(document.getElementById('goto-alt').value) || 10;

    if (isNaN(lat) || isNaN(lon)) {
        showResult({status: 'error', message: 'Invalid latitude or longitude'}, false);
        return;
    }

    try {
        const response = await fetch('/guided_mission/add_to_queue', {
            method: 'POST',
            headers: {'Content-Type': 'application/json'},
            body: JSON.stringify({
                lat: lat,
                lon: lon,
                alt: alt
            })
        });

        const data = await response.json();
        showResult(data, response.ok);

        if (response.ok) {
            const queueElement = document.getElementById('queue-length');
            if (queueElement) {
                queueElement.textContent = data.queue_length || 0;
            }
        }
    } catch (error) {
        showResult({status: 'error', message: 'Add to queue failed: ' + error.message}, false);
    }
}

async function executeQueue() {
    try {
        const response = await fetch('/guided_mission/execute_queue', { method: 'POST' });
        const data = await response.json();
        showResult(data, response.ok);

        if (response.ok) {
            const statusElement = document.getElementById('guided-status');
            const queueElement = document.getElementById('queue-length');
            if (statusElement) {
                statusElement.textContent = 'NAVIGATING';
            }
            if (queueElement) {
                queueElement.textContent = data.queue_remaining || 0;
            }
        }
    } catch (error) {
        showResult({status: 'error', message: 'Execute queue failed: ' + error.message}, false);
    }
}

async function clearQueue() {
    try {
        const response = await fetch('/guided_mission/clear_queue', { method: 'POST' });
        const data = await response.json();
        showResult(data, response.ok);

        if (response.ok) {
            const queueElement = document.getElementById('queue-length');
            if (queueElement) {
                queueElement.textContent = '0';
            }
        }
    } catch (error) {
        showResult({status: 'error', message: 'Clear queue failed: ' + error.message}, false);
    }
}

async function getGuidedStatus() {
    try {
        const response = await fetch('/guided_mission/status');
        const data = await response.json();
        showResult(data, response.ok);

        if (response.ok) {
            const statusElement = document.getElementById('guided-status');
            const queueElement = document.getElementById('queue-length');
            if (statusElement) {
                statusElement.textContent = data.guided_status || 'UNKNOWN';
            }
            if (queueElement) {
                queueElement.textContent = data.queue_length || 0;
            }
        }
    } catch (error) {
        showResult({status: 'error', message: 'Get guided status failed: ' + error.message}, false);
    }
}

// Status Management Functions
async function getQuickStatus() {
    try {
        updateStatusInfo("Fetching quick status...", "updating");

        const response = await fetch('/quick_status');
        const data = await response.json();

        if (response.ok) {
            updateQuickStatusDisplay(data);
            showResult({
                status: 'success',
                message: 'Quick status updated',
                data: data
            }, true);
        } else {
            showResult(data, false);
        }

        updateStatusInfo(`Last quick status: ${new Date().toLocaleTimeString()}`, "updated");

    } catch (error) {
        showResult({status: 'error', message: 'Quick status failed: ' + error.message}, false);
        updateStatusInfo("Quick status failed", "error");
    }
}

async function getFullStatus() {
    try {
        updateStatusInfo("Fetching full status...", "updating");

        const response = await fetch('/status', { method: 'POST' });
        const data = await response.json();

        if (response.ok) {
            updateFullStatusDisplay(data);
            showResult({
                status: 'success',
                message: 'Full status updated',
                summary: {
                    connected: data.system?.connected,
                    armed: data.flight?.armed,
                    mode: data.flight?.mode,
                    battery: `${data.battery?.voltage?.toFixed(1)}V`,
                    gps_sats: data.gps?.satellites_visible
                }
            }, true);
        } else {
            showResult(data, false);
        }

        updateStatusInfo(`Last full status: ${new Date().toLocaleTimeString()}`, "updated");

    } catch (error) {
        showResult({status: 'error', message: 'Full status failed: ' + error.message}, false);
        updateStatusInfo("Full status failed", "error");
    }
}

async function refreshStatus() {
    // Try quick status first, then full if needed
    await getQuickStatus();

    // If connected, also get some additional info
    if (isConnected) {
        setTimeout(() => {
            getPreArmChecks();
        }, 500);
    }
}

function updateStatusInfo(message, type = "normal") {
    const statusInfo = document.getElementById('status-update-info');
    const statusControls = document.querySelector('.status-controls');

    if (statusInfo) {
        statusInfo.textContent = message;
    }

    // Update visual state
    if (statusControls) {
        statusControls.classList.remove('status-updating', 'status-updated');

        if (type === "updating") {
            statusControls.classList.add('status-updating');
        } else if (type === "updated") {
            statusControls.classList.add('status-updated');
            setTimeout(() => {
                statusControls.classList.remove('status-updated');
            }, 2000);
        }
    }
}

function updateQuickStatusDisplay(data) {
    // Update basic status displays
    updateConnectionIndicator(data.connected);
    isConnected = data.connected;
    isArmed = data.armed;

    const connElement = document.getElementById('connection-status');
    const armedElement = document.getElementById('armed-status');
    const modeElement = document.getElementById('mode-status');

    if (connElement) connElement.textContent = data.connected ? '✅ ONLINE' : '❌ OFFLINE';
    if (armedElement) armedElement.textContent = data.armed ? '✅ ARMED' : '❌ DISARMED';
    if (modeElement) modeElement.textContent = data.mode || 'UNKNOWN';

    // Update arming UI
    updateArmingUI({armed: data.armed});
}

function updateFullStatusDisplay(data) {
    // Update all status displays with full data
    if (data.system) {
        updateConnectionIndicator(data.system.connected);
        const connElement = document.getElementById('connection-status');
        if (connElement) connElement.textContent = data.system.connected ? '✅ ONLINE' : '❌ OFFLINE';
        isConnected = data.system.connected;
    }

    if (data.flight) {
        const armedElement = document.getElementById('armed-status');
        const modeElement = document.getElementById('mode-status');
        if (armedElement) armedElement.textContent = data.flight.armed ? '✅ ARMED' : '❌ DISARMED';
        if (modeElement) modeElement.textContent = data.flight.mode || 'UNKNOWN';
        isArmed = data.flight.armed;
        updateArmingUI({armed: data.flight.armed});
    }

    if (data.gps) {
        const gpsElement = document.getElementById('gps-status');
        if (gpsElement) gpsElement.textContent = `${data.gps.satellites_visible || 0} SAT`;
    }

    if (data.battery) {
        const batteryElement = document.getElementById('battery-status');
        if (batteryElement) batteryElement.textContent = `${(data.battery.voltage || 0).toFixed(1)}V`;
    }

    if (data.flight && data.flight.ground_speed !== undefined) {
        const speedElement = document.getElementById('speed-status');
        if (speedElement) speedElement.textContent = `${data.flight.ground_speed.toFixed(1)} m/s`;
    }

    // Update position and map with heading
    if (data.location && data.location.latitude && data.location.longitude) {
        const lat = data.location.latitude;
        const lon = data.location.longitude;
        const heading = data.location.heading || 0;

        const posElement = document.getElementById('position-status');
        if (posElement) posElement.textContent = `${lat.toFixed(6)}, ${lon.toFixed(6)}`;

        // Update drone marker with heading
        updateDroneMarker(lat, lon, heading);
    }

    // Update pre-arm checks if available
    if (data.pre_arm_checks) {
        updatePreArmChecks(data.pre_arm_checks);
    }
}

// Connection Management Functions
function updateConnectionIndicator(connected) {
    const indicator = document.getElementById('connection-indicator');
    if (indicator) {
        if (connected) {
            indicator.className = 'connection-status connected';
            indicator.textContent = '🟢 CONNECTED';
        } else {
            indicator.className = 'connection-status disconnected';
            indicator.textContent = '🔴 DISCONNECTED';
        }
    }
    isConnected = connected;
}

async function connectDrone() {
    const connectBtn = document.getElementById('connect-text');
    const connectionString = document.getElementById('connection-string').value;

    if (connectBtn) connectBtn.innerHTML = '<span class="loading"></span> Connecting...';

    try {
        const response = await fetch('/connect', {
            method: 'POST',
            headers: {'Content-Type': 'application/json'},
            body: JSON.stringify({
                connection_string: connectionString,
                timeout: 10
            })
        });
        const data = await response.json();
        showResult(data, response.ok);

        if (response.ok) {
            updateConnectionIndicator(true);
            if (connectBtn) connectBtn.textContent = '✅ Connected';

            // Get initial status after connection
            setTimeout(() => {
                getQuickStatus();
            }, 1000);

            updateStatusInfo("Connected - Status available on-demand", "updated");
        } else {
            updateConnectionIndicator(false);
            if (connectBtn) connectBtn.textContent = '❌ Connection Failed';
            updateStatusInfo("Connection failed", "error");
        }
    } catch (error) {
        updateConnectionIndicator(false);
        if (connectBtn) connectBtn.textContent = '❌ Connection Error';
        showResult({status: 'error', message: 'Connection failed: ' + error.message}, false);
        updateStatusInfo("Connection error", "error");
    }

    setTimeout(() => {
        if (connectBtn) connectBtn.textContent = '🔌 Connect Drone';
    }, 3000);
}

async function disconnectDrone() {
    try {
        const response = await fetch('/disconnect', { method: 'POST' });
        const data = await response.json();
        showResult(data, response.ok);
        updateConnectionIndicator(false);
    } catch (error) {
        showResult({status: 'error', message: 'Disconnect failed: ' + error.message}, false);
    }
}

// Arming Functions
async function smartArm() {
    if (!isConnected) {
        showResult({status: 'error', message: 'Please connect to drone first'}, false);
        return;
    }

    const armBtn = document.getElementById('smart-arm-btn');
    if (armBtn) armBtn.innerHTML = '<span class="loading"></span> Smart Arming...';

    try {
        const response = await fetch('/smart_arm', { method: 'POST' });
        const data = await response.json();
        showResult(data, response.ok);
        updateArmingUI(data);
    } catch (error) {
        showResult({status: 'error', message: 'Smart arm failed: ' + error.message}, false);
    }

    setTimeout(() => {
        if (armBtn) armBtn.textContent = '🔧 SMART ARM';
    }, 3000);
}

async function simpleArm() {
    if (!isConnected) {
        showResult({status: 'error', message: 'Please connect to drone first'}, false);
        return;
    }

    try {
        const response = await fetch('/simple_arm', { method: 'POST' });
        const data = await response.json();
        showResult(data, response.ok);
        updateArmingUI(data);
    } catch (error) {
        showResult({status: 'error', message: 'Simple arm failed: ' + error.message}, false);
    }
}

async function forceArm() {
    if (!isConnected) {
        showResult({status: 'error', message: 'Please connect to drone first'}, false);
        return;
    }

    const confirmed = confirm('⚠️ FORCE ARM WARNING ⚠️\n\nThis will bypass safety checks!\nProceed only if you understand the risks.');

    if (!confirmed) {
        showResult({status: 'info', message: 'Force arm cancelled by user'}, false);
        return;
    }

    try {
        const response = await fetch('/force_arm', { method: 'POST' });
        const data = await response.json();
        showResult(data, response.ok);
        updateArmingUI(data);
    } catch (error) {
        showResult({status: 'error', message: 'Force arm failed: ' + error.message}, false);
    }
}

async function disarmDrone() {
    try {
        const response = await fetch('/disarm', { method: 'POST' });
        const data = await response.json();
        showResult(data, response.ok);
        updateArmingUI({armed: false});
    } catch (error) {
        showResult({status: 'error', message: 'Disarm failed: ' + error.message}, false);
    }
}

// Flight Control Functions
async function setMode() {
    const modeSelect = document.getElementById('flight-mode');
    if (!modeSelect) return;

    const mode = modeSelect.value;
    try {
        const response = await fetch('/mode', {
            method: 'POST',
            headers: {'Content-Type': 'application/json'},
            body: JSON.stringify({mode: mode})
        });
        const data = await response.json();
        showResult(data, response.ok);
    } catch (error) {
        showResult({status: 'error', message: 'Mode change failed: ' + error.message}, false);
    }
}

async function takeoffSequence() {
    showResult({status: 'info', message: 'Starting takeoff sequence...'}, true);

    if (!isArmed) {
        showResult({status: 'error', message: 'Drone must be armed before takeoff'}, false);
        return;
    }

    try {
        // Set GUIDED mode
        await fetch('/mode', {
            method: 'POST',
            headers: {'Content-Type': 'application/json'},
            body: JSON.stringify({mode: 'GUIDED'})
        });

        // Gradually increase throttle
        await new Promise(resolve => setTimeout(resolve, 1000));
        await fetch('/throttle', {
            method: 'POST',
            headers: {'Content-Type': 'application/json'},
            body: JSON.stringify({throttle: 1600})
        });

        showResult({status: 'success', message: '🛫 Takeoff sequence initiated - Monitor drone carefully'}, true);
    } catch (error) {
        showResult({status: 'error', message: 'Takeoff sequence failed: ' + error.message}, false);
    }
}

async function landingSequence() {
    try {
        const response = await fetch('/mode', {
            method: 'POST',
            headers: {'Content-Type': 'application/json'},
            body: JSON.stringify({mode: 'LAND'})
        });
        showResult({status: 'success', message: '🛬 Landing sequence initiated'}, true);
    } catch (error) {
        showResult({status: 'error', message: 'Landing sequence failed: ' + error.message}, false);
    }
}

async function returnToLaunch() {
    try {
        const response = await fetch('/mode', {
            method: 'POST',
            headers: {'Content-Type': 'application/json'},
            body: JSON.stringify({mode: 'RTL'})
        });
        showResult({status: 'success', message: '🏠 Return to Launch activated'}, true);
    } catch (error) {
        showResult({status: 'error', message: 'RTL failed: ' + error.message}, false);
    }
}

async function emergencyLand() {
    const confirmed = confirm('🚨 EMERGENCY LANDING 🚨\n\nThis will force the drone to land immediately.\nConfirm emergency landing?');

    if (confirmed) {
        try {
            // Set minimum throttle and LAND mode
            await fetch('/throttle', {
                method: 'POST',
                headers: {'Content-Type': 'application/json'},
                body: JSON.stringify({throttle: 1200})
            });

            await fetch('/mode', {
                method: 'POST',
                headers: {'Content-Type': 'application/json'},
                body: JSON.stringify({mode: 'LAND'})
            });

            showResult({status: 'warning', message: '🚨 Emergency landing initiated'}, true);
        } catch (error) {
            showResult({status: 'error', message: 'Emergency landing failed: ' + error.message}, false);
        }
    }
}

async function emergencyStop() {
    const confirmed = confirm('🚨 EMERGENCY STOP 🚨\n\nThis will immediately:\n• Cut throttle to minimum\n• Disarm the drone\n• Stop all motors\n\nConfirm emergency stop?');

    if (confirmed) {
        try {
            const response = await fetch('/emergency_stop', { method: 'POST' });
            const data = await response.json();
            showResult(data, response.ok);
            updateArmingUI({armed: false});
        } catch (error) {
            showResult({status: 'error', message: 'Emergency stop failed: ' + error.message}, false);
        }
    }
}

// Information Functions
async function getPreArmChecks() {
    try {
        const response = await fetch('/pre_arm_checks');
        const data = await response.json();
        showResult(data, response.ok);
        if (response.ok && data.checks) {
            updatePreArmChecks(data.checks);
        }
    } catch (error) {
        showResult({status: 'error', message: 'Pre-arm checks failed: ' + error.message}, false);
    }
}

async function getHealthCheck() {
    try {
        const response = await fetch('/health');
        const data = await response.json();
        showResult(data, response.ok);
    } catch (error) {
        showResult({status: 'error', message: 'Health check failed: ' + error.message}, false);
    }
}

// Throttle Control
function updateThrottleDisplay() {
    const slider = document.getElementById('throttle-slider');
    const display = document.getElementById('throttle-display');
    const bar = document.getElementById('throttle-bar');
    const input = document.getElementById('throttle-value');

    if (!slider || !display) return;

    const value = parseInt(slider.value);
    const percentage = ((value - 1000) / 1000) * 100;

    display.textContent = `${value} (${percentage.toFixed(1)}%)`;
    if (bar) bar.style.width = `${percentage}%`;
    if (input) input.value = value;
}

function updateThrottleSlider() {
    const input = document.getElementById('throttle-value');
    const slider = document.getElementById('throttle-slider');
    if (input && slider) {
        slider.value = input.value;
        updateThrottleDisplay();
    }
}

// UI Helper Functions
function updateArmingUI(data) {
    const armBtn = document.getElementById('smart-arm-btn');
    if (!armBtn) return;

    if (data.armed) {
        armBtn.textContent = '✅ ARMED!';
        armBtn.className = 'btn success armed';
        isArmed = true;
    } else {
        armBtn.textContent = '🔧 SMART ARM';
        armBtn.className = 'btn success';
        isArmed = false;
    }
}

function updatePreArmChecks(checks) {
    const container = document.getElementById('pre-arm-checks');
    if (!container) return;

    container.innerHTML = '';

    for (const [check, info] of Object.entries(checks)) {
        const div = document.createElement('div');
        div.className = `check-item check-${info.status.toLowerCase()}`;
        div.innerHTML = `
            <strong>${check.toUpperCase()}</strong><br>
            <small>${info.status}: ${info.message}</small>
        `;
        container.appendChild(div);
    }
}

function showResult(data, isSuccess) {
    const resultDiv = document.getElementById('result');
    if (!resultDiv) return;

    const className = isSuccess ? 'success' : 'error';
    resultDiv.className = `result ${className}`;

    let resultText;
    if (typeof data === 'object') {
        resultText = JSON.stringify(data, null, 2);
    } else {
        resultText = data;
    }

    // Add timestamp
    const timestamp = new Date().toLocaleTimeString();
    resultText = `[${timestamp}] ${resultText}`;

    resultDiv.textContent = resultText;

    // Store in history
    resultHistory.push({
        timestamp: timestamp,
        data: data,
        isSuccess: isSuccess
    });

    // Keep only last 100 results
    if (resultHistory.length > 100) {
        resultHistory = resultHistory.slice(-100);
    }

    // Auto-scroll if enabled
    if (autoScrollEnabled) {
        resultDiv.scrollIntoView({ behavior: 'smooth', block: 'nearest' });
    }
}

function toggleAutoScroll() {
    autoScrollEnabled = !autoScrollEnabled;
    const statusElement = document.getElementById('auto-scroll-status');
    if (statusElement) {
        statusElement.textContent = autoScrollEnabled ? 'ON' : 'OFF';
    }
}

function clearResults() {
    const resultDiv = document.getElementById('result');
    if (resultDiv) {
        resultDiv.textContent = 'Results cleared...';
    }
    resultHistory = [];
}

function exportResults() {
    const dataStr = JSON.stringify(resultHistory, null, 2);
    const dataUri = 'data:application/json;charset=utf-8,'+ encodeURIComponent(dataStr);

    const exportFileDefaultName = `drone_log_${new Date().toISOString().slice(0,10)}.json`;

    const linkElement = document.createElement('a');
    linkElement.setAttribute('href', dataUri);
    linkElement.setAttribute('download', exportFileDefaultName);
    linkElement.click();
}

// Keyboard shortcuts
document.addEventListener('keydown', function(event) {
    if (event.ctrlKey) {
        switch(event.key) {
            case 'Enter':
                event.preventDefault();
                connectDrone();
                break;
            case ' ':
                event.preventDefault();
                if (isArmed) {
                    disarmDrone();
                } else {
                    smartArm();
                }
                break;
            case 'e':
                event.preventDefault();
                emergencyStop();
                break;
            case 'r':
                event.preventDefault();
                refreshStatus();
                break;
            case 's':
                event.preventDefault();
                getQuickStatus();
                break;
        }
    }

    if (event.ctrlKey && event.shiftKey) {
        switch(event.key) {
            case 'M':
                event.preventDefault();
                switchTab('auto-mission');
                break;
            case 'G':
                event.preventDefault();
                switchTab('guided');
                break;
            case 'P':
                event.preventDefault();
                switchTab('map');
                break;
        }
    }
});

console.log('🚁 Drone Mission Planner v16.0 Script Loaded');
console.log('🎯 Keyboard shortcuts:');
console.log('Ctrl+Enter = Connect | Ctrl+Space = Arm/Disarm | Ctrl+E = Emergency');
console.log('Ctrl+R = Refresh Status | Ctrl+S = Quick Status');
console.log('Ctrl+Shift+M = Auto Mission | Ctrl+Shift+G = Guided | Ctrl+Shift+P = Map');


// Debug Controls
function showDebugControls() {
    document.getElementById('debug-controls').style.display = 'block';
}

function toggleDebugControls() {
    document.getElementById('debug-controls').style.display = 'none';
}

// Simple drone marker fallback
function addSimpleDroneMarker() {
    if (!missionMap) {
        showResult({status: 'error', message: 'Map not initialized'}, false);
        return;
    }

    // Remove existing drone marker
    if (droneMarker) {
        missionMap.removeLayer(droneMarker);
    }

    // Use test coordinates
    const lat = dronePosition.lat || 17.407667;
    const lon = dronePosition.lon || 78.508312;

    // Create simple circular marker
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

    // Center map on drone
    missionMap.setView([lat, lon], 16);

    showResult({
        status: 'success',
        message: 'Simple drone marker added',
        details: `Position: (${lat}, ${lon})`
    }, true);
}

// Debug drone marker
function debugDroneMarker() {
    console.log('🧪 Debug Info:');
    console.log('Mission Map:', missionMap);
    console.log('Drone Position:', dronePosition);
    console.log('Existing Drone Marker:', droneMarker);

    if (!missionMap) {
        console.log('❌ Map not initialized');
        switchTab('map');
        setTimeout(debugDroneMarker, 1000);
        return;
    }

    // Force add simple marker
    addSimpleDroneMarker();
}

// Waypoint List Management
function updateWaypointTable() {
    const tableBody = document.getElementById('waypoint-table-body');
    if (!tableBody) return;

    if (missionWaypoints.length === 0) {
        tableBody.innerHTML = `
            <tr class="empty-waypoints">
                <td colspan="7" style="text-align: center; color: #999; font-style: italic;">
                    No waypoints added. Click on map to add waypoints.
                </td>
            </tr>
        `;
        return;
    }

    let html = '';
    missionWaypoints.forEach((wp, index) => {
        html += `
            <tr class="waypoint-row" id="waypoint-row-${index}" onclick="selectWaypoint(${index})">
                <td><strong>${index + 1}</strong></td>
                <td><span class="action-badge action-${wp.action.toLowerCase()}">${wp.action}</span></td>
                <td>${wp.lat.toFixed(6)}</td>
                <td>${wp.lon.toFixed(6)}</td>
                <td>${wp.alt}m</td>
                <td>${wp.speed || 5} m/s</td>
                <td class="waypoint-actions">
                    <button class="waypoint-btn edit" onclick="editWaypoint(${index})" title="Edit">✏️</button>
                    <button class="waypoint-btn move-up" onclick="moveWaypointUp(${index})" title="Move Up" ${index === 0 ? 'disabled' : ''}>⬆️</button>
                    <button class="waypoint-btn move-down" onclick="moveWaypointDown(${index})" title="Move Down" ${index === missionWaypoints.length - 1 ? 'disabled' : ''}>⬇️</button>
                    <button class="waypoint-btn delete" onclick="removeWaypointFromTable(${index})" title="Delete">🗑️</button>
                </td>
            </tr>
        `;
    });

    tableBody.innerHTML = html;
    updateWaypointCount();
}

// Enhanced waypoint addition with table update
function addWaypointToMap(lat, lon, alt = 10, action = 'WAYPOINT', speed = 5) {
    if (!missionMap) return;

    const waypoint = {
        seq: missionWaypoints.length,
        lat: lat,
        lon: lon,
        alt: alt,
        action: action,
        speed: speed
    };

    missionWaypoints.push(waypoint);

    // Create marker with different colors based on action
    let markerColor = '#2196f3';
    let markerIcon = '📍';

    switch(action) {
        case 'TAKEOFF':
            markerColor = '#4caf50';
            markerIcon = '🛫';
            break;
        case 'LAND':
            markerColor = '#ff9800';
            markerIcon = '🛬';
            break;
        case 'RTL':
            markerColor = '#9c27b0';
            markerIcon = '🏠';
            break;
        case 'LOITER':
            markerColor = '#607d8b';
            markerIcon = '⭕';
            break;
    }

    const marker = L.circleMarker([lat, lon], {
        radius: 8,
        fillColor: markerColor,
        color: 'white',
        weight: 2,
        opacity: 1,
        fillOpacity: 0.8
    }).addTo(missionMap);

    // Add popup with waypoint info
    marker.bindPopup(`
        <div style="color: white; font-weight: bold; text-align: center;">
            <h4 style="margin: 0 0 8px 0; color: ${markerColor};">${markerIcon} ${action} ${waypoint.seq + 1}</h4>
            <div style="background: rgba(0,0,0,0.3); padding: 6px; border-radius: 4px; font-size: 0.9em;">
                Lat: ${lat.toFixed(6)}<br>
                Lon: ${lon.toFixed(6)}<br>
                Alt: ${alt}m | Speed: ${speed}m/s
            </div>
            <button onclick="editWaypointFromPopup(${waypoint.seq})" style="background:#ff9800;color:white;border:none;padding:4px 8px;border-radius:3px;margin:3px;cursor:pointer;font-size:0.8em;">Edit</button>
            <button onclick="removeWaypointFromMap(${waypoint.seq})" style="background:#f44336;color:white;border:none;padding:4px 8px;border-radius:3px;margin:3px;cursor:pointer;font-size:0.8em;">Remove</button>
        </div>
    `);

    waypoint.marker = marker;

    // Draw line to previous waypoint
    if (missionWaypoints.length > 1) {
        const prevWP = missionWaypoints[missionWaypoints.length - 2];
        const line = L.polyline([
            [prevWP.lat, prevWP.lon],
            [lat, lon]
        ], {color: markerColor, weight: 3, opacity: 0.7}).addTo(missionMap);
        waypoint.line = line;
    }

    // Update the waypoint table
    updateWaypointTable();

    showResult({
        status: 'success',
        message: `${action} waypoint ${waypoint.seq + 1} added`,
        details: `Location: (${lat.toFixed(6)}, ${lon.toFixed(6)}, ${alt}m, ${speed}m/s)`
    }, true);

    console.log(`📍 ${action} waypoint ${waypoint.seq + 1} added to map at (${lat.toFixed(6)}, ${lon.toFixed(6)})`);
}

// Quick waypoint functions
function addQuickWaypoint() {
    const action = document.getElementById('quick-action').value;
    const lat = parseFloat(document.getElementById('quick-lat').value);
    const lon = parseFloat(document.getElementById('quick-lon').value);
    const alt = parseFloat(document.getElementById('quick-alt').value) || 10;
    const speed = parseFloat(document.getElementById('quick-speed').value) || 5;

    if (isNaN(lat) || isNaN(lon)) {
        showResult({status: 'error', message: 'Please enter valid latitude and longitude'}, false);
        return;
    }

    addWaypointToMap(lat, lon, alt, action, speed);

    // Clear form
    document.getElementById('quick-lat').value = '';
    document.getElementById('quick-lon').value = '';
    document.getElementById('quick-alt').value = '10';
    document.getElementById('quick-speed').value = '5';
}

// Predefined waypoint functions
function addTakeoffWaypoint() {
    const alt = prompt('Enter takeoff altitude (meters):', '10');
    if (alt && !isNaN(alt)) {
        // Use map center or default location
        const center = missionMap ? missionMap.getCenter() : {lat: 0, lng: 0};
        addWaypointToMap(center.lat, center.lng, parseFloat(alt), 'TAKEOFF', 5);
    }
}

function addLandWaypoint() {
    // Use map center or default location
    const center = missionMap ? missionMap.getCenter() : {lat: 0, lng: 0};
    addWaypointToMap(center.lat, center.lng, 0, 'LAND', 2);
}

function addRTLWaypoint() {
    // Use map center or default location
    const center = missionMap ? missionMap.getCenter() : {lat: 0, lng: 0};
    addWaypointToMap(center.lat, center.lng, 15, 'RTL', 5);
}

// Waypoint table functions
function selectWaypoint(index) {
    // Remove previous selection
    document.querySelectorAll('.waypoint-row').forEach(row => {
        row.classList.remove('selected');
    });

    // Select new waypoint
    const row = document.getElementById(`waypoint-row-${index}`);
    if (row) {
        row.classList.add('selected');

        // Highlight on map
        if (missionWaypoints[index] && missionWaypoints[index].marker) {
            missionWaypoints[index].marker.openPopup();
        }
    }
}

function editWaypoint(index) {
    const wp = missionWaypoints[index];
    if (!wp) return;

    const newLat = prompt('Enter latitude:', wp.lat);
    const newLon = prompt('Enter longitude:', wp.lon);
    const newAlt = prompt('Enter altitude (m):', wp.alt);
    const newSpeed = prompt('Enter speed (m/s):', wp.speed || 5);

    if (newLat && newLon && newAlt) {
        // Update waypoint
        wp.lat = parseFloat(newLat);
        wp.lon = parseFloat(newLon);
        wp.alt = parseFloat(newAlt);
        wp.speed = parseFloat(newSpeed) || 5;

        // Update marker position
        if (wp.marker) {
            wp.marker.setLatLng([wp.lat, wp.lon]);
        }

        // Update table
        updateWaypointTable();

        showResult({
            status: 'success',
            message: `Waypoint ${index + 1} updated`
        }, true);
    }
}

function moveWaypointUp(index) {
    if (index > 0) {
        // Swap waypoints
        [missionWaypoints[index], missionWaypoints[index - 1]] = [missionWaypoints[index - 1], missionWaypoints[index]];

        // Update sequence numbers
        missionWaypoints.forEach((wp, i) => {
            wp.seq = i;
        });

        updateWaypointTable();
        updateMapConnections();

        showResult({status: 'success', message: `Waypoint moved up`}, true);
    }
}

function moveWaypointDown(index) {
    if (index < missionWaypoints.length - 1) {
        // Swap waypoints
        [missionWaypoints[index], missionWaypoints[index + 1]] = [missionWaypoints[index + 1], missionWaypoints[index]];

        // Update sequence numbers
        missionWaypoints.forEach((wp, i) => {
            wp.seq = i;
        });

        updateWaypointTable();
        updateMapConnections();

        showResult({status: 'success', message: `Waypoint moved down`}, true);
    }
}

function removeWaypointFromTable(index) {
    removeWaypointFromMap(index);
}

function clearWaypointList() {
    clearMapWaypoints();
}

function updateMapConnections() {
    // Remove all existing lines
    missionWaypoints.forEach(wp => {
        if (wp.line) {
            missionMap.removeLayer(wp.line);
        }
    });

    // Redraw lines
    for (let i = 1; i < missionWaypoints.length; i++) {
        const prevWP = missionWaypoints[i - 1];
        const currentWP = missionWaypoints[i];

        const line = L.polyline([
            [prevWP.lat, prevWP.lon],
            [currentWP.lat, currentWP.lon]
        ], {color: '#2196f3', weight: 3, opacity: 0.7}).addTo(missionMap);

        currentWP.line = line;
    }
}

// Enhanced waypoint removal with table update
function removeWaypointFromMap(seq) {
    const wpIndex = missionWaypoints.findIndex(wp => wp.seq === seq);
    if (wpIndex === -1) return;

    const waypoint = missionWaypoints[wpIndex];

    // Remove marker and line
    if (waypoint.marker) {
        missionMap.removeLayer(waypoint.marker);
    }
    if (waypoint.line) {
        missionMap.removeLayer(waypoint.line);
    }

    // Remove from array
    missionWaypoints.splice(wpIndex, 1);

    // Resequence remaining waypoints
    missionWaypoints.forEach((wp, index) => {
        wp.seq = index;
    });

    // Update table and connections
    updateWaypointTable();
    updateMapConnections();

    showResult({
        status: 'success',
        message: `Waypoint ${seq + 1} removed`,
        details: `${missionWaypoints.length} waypoints remaining`
    }, true);
}

// Enhanced clear function with table update
function clearMapWaypoints() {
    if (!missionMap) {
        showResult({status: 'error', message: 'Map not initialized'}, false);
        return;
    }

    const waypointCount = missionWaypoints.length;

    missionWaypoints.forEach(wp => {
        if (wp.marker) missionMap.removeLayer(wp.marker);
        if (wp.line) missionMap.removeLayer(wp.line);
    });

    missionWaypoints = [];
    updateWaypointTable();
    updateWaypointCount();

    showResult({
        status: 'success',
        message: `Map waypoints cleared (${waypointCount} removed)`
    }, true);
}
