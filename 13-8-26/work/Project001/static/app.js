let ws;
let currentSettings = {};
let activeTab = 'telemetry';
let lcChart = null;
let lastRawVal = 0;
let currentFpCurvePos = [0,0,0,0,0,0,0,0,0];
let currentFpCurveNeg = [0,0,0,0,0,0,0,0,0];
let fpChartZoom = 1.0;
let stribeckChart = null;

// ═══════════════════════════════════════════
// PARAMETER INFO DESCRIPTIONS
// ═══════════════════════════════════════════

const PARAM_INFO = {
    'impedance-physics': {
        title: 'Impedance Physics',
        desc: 'Controls the virtual spring-mass-damper system that defines how the device feels. Spring Stiffness (K) sets centering force, Damping (B) adds velocity-dependent resistance, Virtual Mass (M) simulates inertia, and Virtual Center offsets the equilibrium point.'
    },
    'active-force-curve': {
        title: 'Active Force Curve',
        desc: 'A custom force profile mapped across the full travel range. Drag points on the graph to shape the force curve. Electronic Deadzone creates a zero-force band around center. Hardstop Stiffness controls how rigid the virtual end-stops feel. Toggle the switch to enable/disable.'
    },
    'hardware-hiding': {
        title: 'Hardware Hiding',
        desc: 'Compensates for physical imperfections in the drive system. Friction Coulomb sets the measured breakaway force. Friction Cancellation actively removes hardware friction. Inertia Compensation cancels the weight of the mechanism. Gravity Balance counters position-dependent gravity effects.'
    },
    'global-gains': {
        title: 'Global Gains & Safety',
        desc: 'Master controls for overall force output and safety limits. Output Gain is a global multiplier applied to all forces. Max Force clamps the peak output in Newtons. Max Velocity cuts force if the motor exceeds a safe speed. These protect against runaway conditions.'
    }
};

let activeInfoPopup = null;

function toggleParamInfo(event, btn) {
    event.stopPropagation();
    
    const key = btn.getAttribute('data-info');
    const info = PARAM_INFO[key];
    if (!info) return;
    
    // If this button already has an open popup, close it
    if (activeInfoPopup && activeInfoPopup._infoKey === key) {
        closeParamInfo();
        return;
    }
    
    // Close any existing popup first
    closeParamInfo();
    
    // Create popup
    const popup = document.createElement('div');
    popup.className = 'param-info-popup';
    popup._infoKey = key;
    popup.innerHTML = `<div class="info-title">${info.title}</div><div class="info-desc">${info.desc}</div>`;
    
    // Position relative to the button
    document.body.appendChild(popup);
    
    const btnRect = btn.getBoundingClientRect();
    let top = btnRect.bottom + 8;
    let left = btnRect.left - 120 + (btnRect.width / 2);
    
    // Keep inside viewport
    if (left < 8) left = 8;
    if (left + 260 > window.innerWidth - 8) left = window.innerWidth - 268;
    if (top + popup.offsetHeight > window.innerHeight - 8) {
        top = btnRect.top - popup.offsetHeight - 8;
    }
    
    popup.style.top = top + 'px';
    popup.style.left = left + 'px';
    
    activeInfoPopup = popup;
    
    // Close on click outside (delay to avoid immediate trigger)
    setTimeout(() => {
        document.addEventListener('click', closeParamInfo, { once: true });
    }, 10);
}

function closeParamInfo() {
    if (activeInfoPopup) {
        activeInfoPopup.remove();
        activeInfoPopup = null;
    }
}

// ═══════════════════════════════════════════
// INITIALIZATION
// ═══════════════════════════════════════════

function init() {
    connectWS();
    fetchSettings();
    initLcChart();
    initFpChart();
    initStribeckChart();
    initLiveCharts();
    refreshLcPoints();
}



function fetchSettings() {
    fetch('/api/settings')
        .then(res => res.json())
        .then(data => {
            currentSettings = data;
            syncSliders(data);
        });
}

function syncSliders(data) {
    const imp = data.impedance || {};
    const sys = data.system || {};
    const cal = data.calibration || {};
    
    const fric = data.impedance?.friction_comp_gain || 0;
    const iner = data.impedance?.inertia_comp_gain || 0;
    const grav = data.impedance?.gravity_comp_gain || 0;

    document.getElementById('slide-k').value = imp.stiffness || 0;
    document.getElementById('num-k').value = imp.stiffness || 0;
    const dampVal = imp.damping !== undefined ? imp.damping : 0;
    const slideB = document.getElementById('slide-b');
    if (slideB && dampVal > parseFloat(slideB.max)) {
        slideB.max = Math.max(dampVal, 10000);
    }
    if (slideB) slideB.value = dampVal;
    document.getElementById('num-b').value = dampVal;
    document.getElementById('slide-m').value = imp.mass || 1.0;
    document.getElementById('num-m').value = imp.mass || 1.0;
    document.getElementById('slide-coasting-decay').value = imp.coasting_decay_ms || 150.0;
    document.getElementById('num-coasting-decay').value = imp.coasting_decay_ms || 150.0;
    document.getElementById('check-enable-grounding').checked = imp.enable_grounding !== false;
    document.getElementById('check-enable-drift-clamp').checked = imp.enable_drift_clamp !== false;
    document.getElementById('check-enable-coasting').checked = imp.enable_coasting !== false;
    
    // Force Profile
    document.getElementById('check-fp').checked = data.force_profile?.enabled || false;
    document.getElementById('slide-deadzone').value = (data.force_profile?.deadzone_m || 0.0) * 1000.0;
    document.getElementById('num-deadzone').value = (data.force_profile?.deadzone_m || 0.0) * 1000.0;
    document.getElementById('slide-fp-hs').value = data.force_profile?.hardstop_stiffness || 8000;
    document.getElementById('num-fp-hs').value = data.force_profile?.hardstop_stiffness || 8000;
    
    // Virtual Center (Target)
    const vCenterMm = (data.virtual_center_target || 0.0) * 1000.0;
    document.getElementById('slide-vcenter').value = vCenterMm;
    document.getElementById('num-vcenter').value = vCenterMm;

    currentFpCurvePos = data.force_profile?.curve_pos || [0,0,0,0,0,0,0,0,0];
    currentFpCurveNeg = data.force_profile?.curve_neg || [0,0,0,0,0,0,0,0,0];
    
    if (window.fpChart) updateFpChart(currentFpCurvePos, currentFpCurveNeg);

    // Tracking & Stability

    // Tracking & Stability
    document.getElementById('slide-tracking-k').value = data.impedance?.tracking_kp || 4000;
    document.getElementById('num-tracking-k').value = data.impedance?.tracking_kp || 4000;
    document.getElementById('slide-tracking-d').value = data.impedance?.tracking_kd || 60;
    document.getElementById('num-tracking-d').value = data.impedance?.tracking_kd || 60;
    document.getElementById('slide-slew').value = data.slew_rate?.max_force_change_per_second || 800;
    document.getElementById('num-slew').value = data.slew_rate?.max_force_change_per_second || 800;
    document.getElementById('slide-force-kp').value = data.force_controller?.kp || 0.12;
    document.getElementById('num-force-kp').value = data.force_controller?.kp || 0.12;

    // Global Gains
    document.getElementById('slide-gain').value = data.system?.output_gain || 1.0;
    document.getElementById('num-gain').value = data.system?.output_gain || 1.0;
    document.getElementById('slide-maxf').value = data.system?.max_force_n || 200;
    document.getElementById('num-maxf').value = data.system?.max_force_n || 200;
    document.getElementById('slide-maxv').value = data.system?.max_velocity_ms || 0.12;
    document.getElementById('num-maxv').value = data.system?.max_velocity_ms || 0.12;


    const currSafety = data.safety?.current_safety || {};
    document.getElementById('check-curr-safety').checked = currSafety.enabled !== false;
    document.getElementById('slide-curr-thresh').value = currSafety.threshold_amps || 8.0;
    document.getElementById('num-curr-thresh').value = currSafety.threshold_amps || 8.0;
    document.getElementById('slide-curr-debounce').value = currSafety.debounce_ms || 30.0;
    document.getElementById('num-curr-debounce').value = currSafety.debounce_ms || 30.0;
    document.getElementById('select-curr-source').value = currSafety.source || 'SDO';
    document.getElementById('check-curr-autorecover').checked = currSafety.auto_recover !== false;

    document.getElementById('check-invert-lc').checked = data.load_cell?.invert || false;
    document.getElementById('slide-lc-deadband').value = data.load_cell?.deadband_n || 0.05;
    document.getElementById('num-lc-deadband').value = data.load_cell?.deadband_n || 0.05;
    document.getElementById('slide-fric').value = fric;
    document.getElementById('slide-fric-n').value = data.friction?.coulomb_n || 0.0;
    document.getElementById('num-fric-n').value = data.friction?.coulomb_n || 0.0;
    document.getElementById('slide-stribeck-ratio').value = data.friction?.stribeck_ratio || 1.8;
    document.getElementById('num-stribeck-ratio').value = data.friction?.stribeck_ratio || 1.8;
    document.getElementById('slide-iner').value = iner;
    document.getElementById('slide-grav').value = grav;
    
    // Hardware Wizard Current Config
    document.getElementById('cur-lead').innerText = (sys.screw_lead * 1000.0).toFixed(4);
    document.getElementById('cur-res').innerText = sys.encoder_resolution || 0;
    
    // Friction, Efficiency, Mass
    const fricObj = data.friction || {};
    document.getElementById('cur-fric').innerText = (fricObj.coulomb_n || 0).toFixed(2);
    if (document.getElementById('cur-stribeck-ratio')) {
        document.getElementById('cur-stribeck-ratio').innerText = (fricObj.stribeck_ratio || 1.8).toFixed(2);
    }
    document.getElementById('cur-eff').innerText = Math.round((sys.efficiency || 0) * 100);
    document.getElementById('cur-mass').innerText = (sys.physical_mass || 0).toFixed(3);

    if (cal.calibrated) {
        document.getElementById('cur-limits').innerText = `${cal.limit_left} to ${cal.limit_right}`;
    }

    updateTuneLabels();
}

// ═══════════════════════════════════════════
// WEBSOCKET
// ═══════════════════════════════════════════

function connectWS() {
    const protocol = window.location.protocol === 'https:' ? 'wss:' : 'ws:';
    ws = new WebSocket(`${protocol}//${window.location.host}/ws`);

    ws.onopen = () => {
        document.getElementById('status-dot').className = 'status-dot online';
        document.getElementById('status-text').innerText = 'CONNECTED';
        fetchSettings(); // Re-sync settings automatically upon connection/reconnect
    };

    ws.onclose = () => {
        document.getElementById('status-dot').className = 'status-dot offline';
        document.getElementById('status-text').innerText = 'OFFLINE (RETRYING)';
        setTimeout(connectWS, 2000);
    };

    ws.onmessage = (event) => {
        const data = JSON.parse(event.data);
        updateTelemetry(data);
    };
}

function updateTelemetry(data) {
    // Basic Telem
    document.getElementById('telem-pos').innerText = Math.round(data.pos);
    document.getElementById('telem-vel').innerText = data.vel.toFixed(1);
    document.getElementById('telem-tq').innerText = data.torque.toFixed(1);
    document.getElementById('telem-force').innerText = data.force.toFixed(1);
    if (document.getElementById('telem-current')) {
        document.getElementById('telem-current').innerText = (data.actual_current || 0.00).toFixed(2);
    }

    lastRawVal = data.lc_raw || 0;
    updateLiveTelemetryGraphs(data);

    // Drive Status
    const enableBtn = document.getElementById('btn-enable');
    const enableStatus = document.getElementById('enable-status');
    if (data.current_safety_fault) {
        enableBtn.classList.remove('active');
        enableBtn.classList.add('end-limit-stop');
        enableStatus.innerText = 'OVERCURRENT FAULT';
        enableStatus.style.color = '#ff3333';
    } else if (data.end_limit_stop) {
        enableBtn.classList.remove('active');
        enableBtn.classList.add('end-limit-stop');
        enableStatus.innerText = 'END-LIMIT STOP';
        enableStatus.style.color = '#ff4444';
    } else if (data.enabled) {
        enableBtn.classList.add('active');
        enableBtn.classList.remove('end-limit-stop');
        enableStatus.innerText = 'ENABLED';
        enableStatus.style.color = '';
    } else {
        enableBtn.classList.remove('active');
        enableBtn.classList.remove('end-limit-stop');
        enableStatus.innerText = data.faulted ? 'FAULTED' : 'READY';
        enableStatus.style.color = '';
    }

    // Position Calibration (Auto Center)
    const calStatus = document.getElementById('cal-status');
    const calProgCont = document.getElementById('cal-progress-container');
    const calProgFill = document.getElementById('cal-progress-fill');
    
    if (data.cal_state > 0 && data.cal_state < 4) {
        calStatus.innerText = data.cal_status || "In Progress";
        calProgCont.style.display = 'block';
        calProgFill.style.width = (data.cal_state / 4 * 100) + '%';
    } else {
        calStatus.innerText = data.cal_state === 4 ? "CALIBRATED" : "READY";
        calProgCont.style.display = 'none';
    }

    // Hardware Wizard
    const wizFooter = document.getElementById('hw-cal-footer');
    if (data.hw_cal_step > 0) {
        wizFooter.style.display = 'block';
        document.getElementById('hw-cal-percent').innerText = Math.round(data.hw_cal_progress * 100) + '%';
        document.getElementById('hw-cal-progress-fill').style.width = (data.hw_cal_progress * 100) + '%';
        document.getElementById('hw-cal-status').innerText = data.hw_cal_status;

        // Lead Discovery Results (Step 2)
        if (data.hw_cal_step === 2) {
            const resultsDiv = document.getElementById('lead-results');
            if (data.hw_cal_val_4 > 0) {
                resultsDiv.style.display = 'block';
                document.getElementById('res-lead-neg').innerText = Math.round(data.hw_cal_val_1);
                document.getElementById('res-lead-pos').innerText = Math.round(data.hw_cal_val_2);
                document.getElementById('res-lead-revs').innerText = data.hw_cal_val_3.toFixed(3);
                document.getElementById('res-lead-final').innerText = data.hw_cal_val_4.toFixed(4);
            } else { resultsDiv.style.display = 'none'; }
        }
        
        // Friction Results (Step 3)
        if (data.hw_cal_step === 3) {
            const resultsDiv = document.getElementById('fric-results');
            const sampleList = document.getElementById('fric-sample-list');
            
            // Handle Live Sample List
            if (data.hw_cal_val_3 > 0) {
                const currentCount = sampleList.children.length;
                if (data.hw_cal_val_3 > currentCount) {
                    const pill = document.createElement('span');
                    pill.style.background = 'rgba(255,255,255,0.05)';
                    pill.style.padding = '2px 8px';
                    pill.style.borderRadius = '4px';
                    pill.style.border = '1px solid var(--accent)';
                    pill.innerText = data.hw_cal_val_4.toFixed(1);
                    sampleList.appendChild(pill);
                }
            } else if (data.hw_cal_status.includes("Starting")) {
                sampleList.innerHTML = ''; // Reset only when starting fresh
            }

            // Show results if we are done
            if (data.hw_cal_done || data.hw_cal_status.includes("Identified")) {
                resultsDiv.style.display = 'block';
                document.getElementById('res-fric-nm').innerText = data.hw_cal_val_1.toFixed(3);
                document.getElementById('res-fric-n').innerText = data.hw_cal_val_2.toFixed(2);
            } else { 
                resultsDiv.style.display = 'none'; 
            }
        }

        // Efficiency Results (Step 4)
        if (data.hw_cal_step === 4) {
            const resultsDiv = document.getElementById('eff-results');
            if (data.hw_cal_val_1 > 0) {
                resultsDiv.style.display = 'block';
                document.getElementById('res-eff-pct').innerText = data.hw_cal_val_1.toFixed(1);
            } else { resultsDiv.style.display = 'none'; }
        }

        // Inertia Results (Step 5)
        if (data.hw_cal_step === 5) {
            const resultsDiv = document.getElementById('iner-results');
            if (data.hw_cal_val_1 > 0) {
                resultsDiv.style.display = 'block';
                document.getElementById('res-iner-kg').innerText = data.hw_cal_val_1.toFixed(3);
            } else { resultsDiv.style.display = 'none'; }
        }

        // Gravity Sweep Results (Step 6)
        if (data.hw_cal_step === 6) {
            const resultsDiv = document.getElementById('grav-results');
            if (data.hw_cal_val_1 > 0) {
                resultsDiv.style.display = 'block';
                document.getElementById('res-grav-pts').innerText = Math.round(data.hw_cal_val_1);
            } else { resultsDiv.style.display = 'none'; }
        }
    } else {
        wizFooter.style.display = 'none';
        document.getElementById('lead-results').style.display = 'none';
        document.getElementById('fric-results').style.display = 'none';
        document.getElementById('eff-results').style.display = 'none';
        document.getElementById('iner-results').style.display = 'none';
        document.getElementById('grav-results').style.display = 'none';
    }
}

// ═══════════════════════════════════════════
// COMMANDS
// ═══════════════════════════════════════════

function sendCommand(cmd, val = 0) {
    fetch('/api/command', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ command: cmd, value: val })
    });
}

function toggleEnable() {
    const isActive = document.getElementById('btn-enable').classList.contains('active');
    sendCommand(isActive ? 'disable' : 'enable');
}

function emergencyStop() {
    sendCommand('estop');
}

function saveHwCal() {
    sendCommand('save_hw_cal');
    // Refresh settings after a short delay to let the backend save to JSON
    setTimeout(() => {
        fetchSettings();
    }, 500);
}

function runHwCal(step, inputId = null) {
    let inputVal = 0;
    if (inputId) {
        const el = document.getElementById(inputId);
        inputVal = parseFloat(el.value) || 0;
    }
    
    // Check if required
    if (step === 2 && inputVal <= 0) {
        alert("Please enter physical travel distance in mm first!");
        return;
    }

    fetch('/api/command', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ 
            command: 'calibrate_hw', 
            value: step,
            input_val: inputVal 
        })
    });
}

let tuneDebounce = null;

function updateTune() {
    updateTuneLabels();
    
    // clear the previous timeout so we only send 300ms after user stops dragging
    clearTimeout(tuneDebounce);
    tuneDebounce = setTimeout(() => {
        commitTuneToBackend();
    }, 300);
}

function commitTuneToBackend() {
    const settings = {
        impedance: {
            stiffness: parseFloat(document.getElementById('slide-k').value),
            damping: parseFloat(document.getElementById('num-b').value) || parseFloat(document.getElementById('slide-b').value) || 0,
            mass: parseFloat(document.getElementById('slide-m').value),
            coasting_decay_ms: parseFloat(document.getElementById('slide-coasting-decay').value),
            enable_grounding: document.getElementById('check-enable-grounding').checked,
            enable_drift_clamp: document.getElementById('check-enable-drift-clamp').checked,
            enable_coasting: document.getElementById('check-enable-coasting').checked,
            friction_comp_gain: parseFloat(document.getElementById('slide-fric').value),
            inertia_comp_gain: parseFloat(document.getElementById('slide-iner').value),
            gravity_comp_gain: parseFloat(document.getElementById('slide-grav').value),
            tracking_kp: parseFloat(document.getElementById('slide-tracking-k').value),
            tracking_kd: parseFloat(document.getElementById('slide-tracking-d').value),
            force_controller_kp: parseFloat(document.getElementById('slide-force-kp').value)
        },
        system: {
            output_gain: parseFloat(document.getElementById('slide-gain').value),
            max_force_n: parseFloat(document.getElementById('slide-maxf').value),
            max_velocity_ms: parseFloat(document.getElementById('slide-maxv').value)
        },
        friction: {
            coulomb_n: parseFloat(document.getElementById('slide-fric-n').value),
            stribeck_ratio: parseFloat(document.getElementById('slide-stribeck-ratio').value)
        },
        virtual_center_target: parseFloat(document.getElementById('slide-vcenter').value) / 1000.0,
        slew_rate: {
            max_force_change_per_second: parseFloat(document.getElementById('slide-slew').value)
        },
        force_profile: {
            enabled: document.getElementById('check-fp').checked,
            deadzone_m: parseFloat(document.getElementById('slide-deadzone').value) / 1000.0,
            hardstop_stiffness: parseFloat(document.getElementById('slide-fp-hs').value),
            curve_pos: currentFpCurvePos,
            curve_neg: currentFpCurveNeg
        },
        load_cell: {
            invert: document.getElementById('check-invert-lc') ? document.getElementById('check-invert-lc').checked : false,
            deadband_n: parseFloat(document.getElementById('slide-lc-deadband')?.value || 0.08)
        },
        safety: {
            current_safety: {
                threshold_amps: parseFloat(document.getElementById('slide-curr-thresh')?.value || 1.0),
                debounce_ms: parseInt(document.getElementById('slide-curr-debounce')?.value || 5)
            }
        }
    };
    
    return fetch('/api/settings', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(settings)
    });
}

function tareLoadCell() {
    if (!confirm("Ensure nothing is touching the stick. Continue?")) return;
    fetch('/api/tare', { method: 'POST' })
        .then(() => alert("Tare command sent. Settling for 2 seconds..."));
}

function updateTuneLabels() {
    document.getElementById('num-k').value = document.getElementById('slide-k').value;
    document.getElementById('num-b').value = document.getElementById('slide-b').value;
    document.getElementById('num-m').value = document.getElementById('slide-m').value;

    document.getElementById('num-vcenter').value = document.getElementById('slide-vcenter').value;
    document.getElementById('num-deadzone').value = document.getElementById('slide-deadzone').value;
    document.getElementById('num-fp-hs').value = document.getElementById('slide-fp-hs').value;
    
    if (window.fpChart) {
        updateFpChart(currentFpCurvePos, currentFpCurveNeg);
    }
    
    document.getElementById('num-tracking-k').value = document.getElementById('slide-tracking-k').value;
    document.getElementById('num-tracking-d').value = document.getElementById('slide-tracking-d').value;
    document.getElementById('num-force-kp').value = document.getElementById('slide-force-kp').value;
    document.getElementById('num-slew').value = document.getElementById('slide-slew').value;
    
    document.getElementById('num-gain').value = document.getElementById('slide-gain').value;
    document.getElementById('num-maxf').value = document.getElementById('slide-maxf').value;
    document.getElementById('num-maxv').value = document.getElementById('slide-maxv').value;

    if (document.getElementById('slide-curr-thresh')) {
        document.getElementById('num-curr-thresh').value = document.getElementById('slide-curr-thresh').value;
        document.getElementById('num-curr-debounce').value = document.getElementById('slide-curr-debounce').value;
    }


    if (document.getElementById('slide-lc-deadband')) {
        document.getElementById('num-lc-deadband').value = document.getElementById('slide-lc-deadband').value;
    }

    document.getElementById('num-fric-n').value = document.getElementById('slide-fric-n').value;
    if (document.getElementById('slide-stribeck-ratio')) {
        document.getElementById('num-stribeck-ratio').value = document.getElementById('slide-stribeck-ratio').value;
    }
    document.getElementById('val-fric').innerText = Math.round(document.getElementById('slide-fric').value * 100) + '%';
    document.getElementById('val-iner').innerText = Math.round(document.getElementById('slide-iner').value * 100) + '%';
    document.getElementById('val-grav').innerText = Math.round(document.getElementById('slide-grav').value * 100) + '%';
    updateStribeckChart();
}

function syncSlideToNum(id) {
    document.getElementById('num-' + id).value = document.getElementById('slide-' + id).value;
    // Send virtual center via fast real-time command path (bypasses 300ms debounce)
    if (id === 'vcenter') {
        const mm = parseFloat(document.getElementById('slide-vcenter').value);
        sendCommand('set_center', mm / 1000.0);
    }
    updateTune();
}

function syncNumToSlide(id) {
    const numInput = document.getElementById('num-' + id);
    const slideElem = document.getElementById('slide-' + id);
    if (numInput && slideElem) {
        const val = parseFloat(numInput.value) || 0;
        if (id === 'b' && val > parseFloat(slideElem.max)) {
            slideElem.max = Math.max(val, 10000);
        }
        slideElem.value = val;
    }
    // Send virtual center via fast real-time command path (bypasses 300ms debounce)
    if (id === 'vcenter') {
        const mm = parseFloat(document.getElementById('num-vcenter').value);
        sendCommand('set_center', mm / 1000.0);
    }
    updateTune();
}

function saveSettings() {
    clearTimeout(tuneDebounce);
    commitTuneToBackend().then(res => {
        if (res && res.ok) {
            alert("Settings successfully saved to hardware permanent memory.");
        } else {
            alert("Warning: Saved with status " + (res ? res.status : "unknown"));
        }
    }).catch(err => {
        alert("Error saving settings: " + err);
    });
}

function updateFpChartVisibleRange() {
    if (!window.fpChart) return;
    
    const halfRange = 10.0 / fpChartZoom;
    let min = fpChartCenter - halfRange;
    let max = fpChartCenter + halfRange;
    
    // Boundary enforcement
    if (min < 0) {
        min = 0;
        max = 2 * halfRange;
    }
    if (max > 20) {
        max = 20;
        min = 20 - 2 * halfRange;
    }
    
    window.fpChart.options.scales.x.min = min;
    window.fpChart.options.scales.x.max = max;
    window.fpChart.update();
}

function adjustFpGraphZoom() {
    const slider = document.getElementById('fp-zoom-slider');
    if (!slider) return;
    
    fpChartZoom = parseFloat(slider.value);
    updateFpChartVisibleRange();
}

function panFpChart(direction) {
    if (!window.fpChart) return;
    
    const rangeWidth = 20.0 / fpChartZoom;
    const shift = direction * (rangeWidth * 0.25); // shift by 25% of visible range
    
    fpChartCenter += shift;
    
    // Clamp center so that we stay within boundaries
    const halfRange = 10.0 / fpChartZoom;
    if (fpChartCenter - halfRange < 0) {
        fpChartCenter = halfRange;
    }
    if (fpChartCenter + halfRange > 20) {
        fpChartCenter = 20 - halfRange;
    }
    
    updateFpChartVisibleRange();
}

function resetFpChartZoom() {
    const slider = document.getElementById('fp-zoom-slider');
    if (slider) {
        slider.value = 1.0;
    }
    fpChartZoom = 1.0;
    fpChartCenter = 10.0;
    updateFpChartVisibleRange();
}

// ═══════════════════════════════════════════
// NAVIGATION
// ═══════════════════════════════════════════

function showTab(tabId) {
    document.querySelectorAll('.tab-content').forEach(el => el.classList.remove('active'));
    document.querySelectorAll('.tab-btn').forEach(el => el.classList.remove('active'));
    
    document.getElementById('tab-' + tabId).classList.add('active');
    document.querySelector(`[onclick="showTab('${tabId}')"]`).classList.add('active');
    activeTab = tabId;
}

// ═══════════════════════════════════════════
// PRO LOAD CELL CALIBRATION
// ═══════════════════════════════════════════

function initLcChart() {
    const ctx = document.getElementById('lc-chart').getContext('2d');
    lcChart = new Chart(ctx, {
        type: 'scatter',
        data: {
            datasets: [{
                label: 'Linearity Plot',
                data: [],
                backgroundColor: '#d4af37',
                borderColor: '#d4af37',
                showLine: true,
                tension: 0
            }]
        },
        options: {
            responsive: true,
            maintainAspectRatio: false,
            scales: {
                x: { title: { display: true, text: 'Raw Value', color: '#9494a0' }, grid: { color: 'rgba(255,255,255,0.05)' } },
                y: { title: { display: true, text: 'Force (N)', color: '#9494a0' }, grid: { color: 'rgba(255,255,255,0.05)' } }
            },
            plugins: { legend: { display: false } }
        }
    });
}

function initFpChart() {
    const canvas = document.getElementById('fp-chart');
    if (!canvas) return;
    const ctx = canvas.getContext('2d');
    
    window.fpChart = new Chart(ctx, {
        type: 'line',
        data: {
            labels: ['-100%','-90%','-80%','-70%','-60%','-50%','-40%','-30%','-20%','-10%','0%','10%','20%','30%','40%','50%','60%','70%','80%','90%','100%'],
            datasets: [{
                label: 'Force Curve (N)',
                data: Array(21).fill(0),
                borderColor: '#00ffbb',
                backgroundColor: 'rgba(0, 255, 187, 0.1)',
                fill: true,
                tension: 0.0, // 🎯 LINEAR connections
                pointBackgroundColor: '#ffffff',
                pointBorderColor: '#00ffbb',
                pointBorderWidth: 2,
                pointRadius: 6,
                pointHoverRadius: 10,
                dragData: true
            }]
        },
        options: {
            responsive: true,
            maintainAspectRatio: false,
            scales: {
                x: { 
                    ticks: { font: {size: 10, weight: '700'}, color: '#9494a0' }, 
                    grid: { color: 'rgba(255,255,255,0.08)' } 
                },
                y: { 
                    min: 0,
                    max: 200, // 🎯 200N limit
                    ticks: { 
                        stepSize: 10, // 🎯 20 divisions for 200N
                        font: {size: 11}, 
                        color: '#9494a0' 
                    }, 
                    grid: { color: 'rgba(255,255,255,0.08)' }
                }
            },
            plugins: {
                legend: { display: false },
                dragData: {
                    round: 0,
                    showTooltip: true,
                    onDragStart: (e, datasetIndex, index) => {
                        if (index === 10) return false;
                    },
                    onDragEnd: (e, datasetIndex, index, value) => {
                        if (index < 10) {
                            if (index > 0) currentFpCurveNeg[9 - index] = value;
                        } else if (index > 10) {
                            if (index < 20) currentFpCurvePos[index - 11] = value;
                        }
                        updateTune();
                    }
                }
            }
        }
    });
}

function updateFpChart(cPos, cNeg) {
    if (!window.fpChart) return;
    const left = [...cNeg].reverse();
    const right = [...cPos];
    const f100neg = left[0] + (left[0] - left[1]);
    const f100pos = right[8] + (right[8] - right[7]);
    
    window.fpChart.data.datasets[0].data = [f100neg, ...left, 0, ...right, f100pos];
    window.fpChart.update('none');
}

function initStribeckChart() {
    const canvas = document.getElementById('stribeck-chart');
    if (!canvas) return;
    const ctx = canvas.getContext('2d');

    const velLabels = [];
    for (let v = -50; v <= 50; v += 2) {
        velLabels.push(v + ' mm/s');
    }

    stribeckChart = new Chart(ctx, {
        type: 'line',
        data: {
            labels: velLabels,
            datasets: [{
                label: 'Friction Force (N)',
                data: Array(velLabels.length).fill(0),
                borderColor: '#00ffbb',
                backgroundColor: 'rgba(0, 255, 187, 0.12)',
                fill: true,
                tension: 0.3,
                pointRadius: 0,
                pointHoverRadius: 4,
                borderWidth: 2
            }]
        },
        options: {
            responsive: true,
            maintainAspectRatio: false,
            animation: false,
            scales: {
                x: {
                    ticks: { font: { size: 9 }, color: '#9494a0', maxTicksLimit: 9 },
                    grid: { color: 'rgba(255,255,255,0.05)' }
                },
                y: {
                    ticks: { font: { size: 9 }, color: '#9494a0' },
                    grid: { color: 'rgba(255,255,255,0.05)' }
                }
            },
            plugins: {
                legend: { display: false },
                tooltip: {
                    callbacks: {
                        label: (ctx) => `Force: ${ctx.raw.toFixed(2)} N`
                    }
                }
            }
        }
    });

    updateStribeckChart();
}

function updateStribeckChart() {
    if (!stribeckChart) return;

    const coulombN = parseFloat(document.getElementById('slide-fric-n')?.value || 0);
    const ratio = parseFloat(document.getElementById('slide-stribeck-ratio')?.value || 1.8);
    const gain = parseFloat(document.getElementById('slide-fric')?.value || 0);
    const v_s = 0.010; // 10 mm/s transition velocity

    // Use actual Coulomb N if > 0, or reference 5.0 N for visual preview
    const baseCoulomb = coulombN > 0 ? coulombN : 5.0;
    const effectiveGain = gain > 0 ? gain : 1.0;

    const fKinetic = baseCoulomb * effectiveGain;
    const fStatic = fKinetic * ratio;

    const dataPoints = [];
    for (let v_mms = -50; v_mms <= 50; v_mms += 2) {
        if (v_mms === 0) {
            dataPoints.push(0);
            continue;
        }
        const v = v_mms / 1000.0;
        const stribeckFactor = Math.exp(-Math.pow(v / v_s, 2));
        const fMag = fKinetic + (fStatic - fKinetic) * stribeckFactor;
        const dir = v_mms > 0 ? 1 : -1;
        dataPoints.push(parseFloat((fMag * dir).toFixed(2)));
    }

    stribeckChart.data.datasets[0].data = dataPoints;
    stribeckChart.update('none');

    const legendEl = document.getElementById('stribeck-chart-legend');
    if (legendEl) {
        const previewTag = (coulombN === 0 || gain === 0) ? ' [Preview]' : '';
        legendEl.innerText = `Breakaway: ${fStatic.toFixed(1)} N | Kinetic: ${fKinetic.toFixed(1)} N (${Math.round(gain * 100)}% comp)${previewTag}`;
    }
}

function refreshLcPoints() {
    fetch('/api/loadcell/points')
        .then(res => res.json())
        .then(points => {
            const tbody = document.getElementById('lc-points-body');
            tbody.innerHTML = '';
            
            const chartData = [];
            points.forEach(p => {
                const row = `<tr><td>${p.force_n} N</td><td align="right">${Math.round(p.raw_val)}</td></tr>`;
                tbody.innerHTML += row;
                chartData.push({ x: p.raw_val, y: p.force_n });
            });
            
            lcChart.data.datasets[0].data = chartData;
            lcChart.update();
        });
}

function snapLcPoint() {
    const forceN = parseFloat(document.getElementById('in-lc-n').value);
    if (isNaN(forceN)) {
        alert("Enter a known force in Newtons first.");
        return;
    }
    
    fetch('/api/loadcell/snap', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ force_n: forceN, raw_val: lastRawVal })
    }).then(() => {
        document.getElementById('in-lc-n').value = '';
        refreshLcPoints();
    });
}

function clearLcPoints() {
    if (!confirm("Clear all calibration points?")) return;
    fetch('/api/loadcell/clear', { method: 'POST' })
        .then(() => refreshLcPoints());
}

function computeLcCal() {
    fetch('/api/loadcell/compute', { method: 'POST' })
        .then(res => res.json())
        .then(data => {
            if (data.status === 'ok') {
                document.getElementById('lc-cal-result').innerHTML = 
                    `✅ CALIBRATED: Scale=${data.scale.toFixed(8)} Offset=${data.offset.toFixed(0)}`;
                alert("Load Cell Calibrated and Saved!");
            } else {
                alert("Error: " + data.msg);
            }
        });
}



// ═══════════════════════════════════════════
// LIVE TELEMETRY GRAPHS (5 RELATIONAL PLOTS)
// ═══════════════════════════════════════════

let liveRecording = true;
let maxLivePoints = 500;
let liveDataHistory = [];
let liveCharts = {
    fv: null,
    fx: null,
    ft: null,
    tv: null,
    tx: null
};

function createLiveScatterChart(canvasId, xLabel, yLabel, color = '#00ffbb') {
    const canvas = document.getElementById(canvasId);
    if (!canvas) return null;
    const ctx = canvas.getContext('2d');
    
    return new Chart(ctx, {
        type: 'scatter',
        data: {
            datasets: [{
                label: `${yLabel} vs ${xLabel}`,
                data: [],
                borderColor: color,
                backgroundColor: color + '33',
                borderWidth: 1.5,
                pointRadius: 2,
                pointHoverRadius: 5,
                showLine: true,
                tension: 0.15
            }]
        },
        options: {
            responsive: true,
            maintainAspectRatio: false,
            animation: false,
            scales: {
                x: {
                    type: 'linear',
                    position: 'bottom',
                    title: { display: true, text: xLabel, color: '#a0a0a0', font: { size: 11 } },
                    grid: { color: 'rgba(255,255,255,0.05)' },
                    ticks: { color: '#a0a0a0', font: { size: 10 } }
                },
                y: {
                    title: { display: true, text: yLabel, color: '#a0a0a0', font: { size: 11 } },
                    grid: { color: 'rgba(255,255,255,0.05)' },
                    ticks: { color: '#a0a0a0', font: { size: 10 } }
                }
            },
            plugins: {
                legend: { display: false }
            }
        }
    });
}

function initLiveCharts() {
    liveCharts.fv = createLiveScatterChart('chart-f-v', 'Velocity (RPM)', 'Force (N)', '#00ffbb');
    liveCharts.fx = createLiveScatterChart('chart-f-x', 'Displacement (mm)', 'Force (N)', '#00e5ff');
    liveCharts.ft = createLiveScatterChart('chart-f-t', 'Motor Torque (%)', 'Force (N)', '#ffcc00');
    liveCharts.tv = createLiveScatterChart('chart-t-v', 'Velocity (RPM)', 'Motor Torque (%)', '#ff3366');
    liveCharts.tx = createLiveScatterChart('chart-t-x', 'Displacement (mm)', 'Motor Torque (%)', '#b57edc');
}

function updateLiveTelemetryGraphs(data) {
    if (!liveRecording) return;

    // Calculate displacement (mm) relative to center
    const sys = currentSettings?.system || {};
    const cal = currentSettings?.calibration || {};
    const lead_m = sys.screw_lead || 0.014049;
    const enc_res = sys.encoder_resolution || 131072;
    const center = cal.center || 0;
    
    const disp_mm = parseFloat((((data.pos - center) / enc_res) * lead_m * 1000.0).toFixed(2));
    const force_n = parseFloat((data.force || 0).toFixed(2));
    const vel_rpm = parseFloat((data.vel || 0).toFixed(1));
    const torque_pct = parseFloat((data.torque || 0).toFixed(1));
    const timestamp = (new Date()).toLocaleTimeString();

    // Append to live buffer
    liveDataHistory.push({
        time: timestamp,
        f: force_n,
        v: vel_rpm,
        x: disp_mm,
        t: torque_pct
    });

    if (liveDataHistory.length > maxLivePoints) {
        liveDataHistory.shift();
    }

    const countEl = document.getElementById('live-point-count');
    if (countEl) countEl.innerText = `Buffer: ${liveDataHistory.length} pts`;

    // Only redraw chart datasets if LIVE GRAPHS tab is visible
    if (activeTab === 'graphs') {
        const pts_fv = liveDataHistory.map(p => ({ x: p.v, y: p.f }));
        const pts_fx = liveDataHistory.map(p => ({ x: p.x, y: p.f }));
        const pts_ft = liveDataHistory.map(p => ({ x: p.t, y: p.f }));
        const pts_tv = liveDataHistory.map(p => ({ x: p.v, y: p.t }));
        const pts_tx = liveDataHistory.map(p => ({ x: p.x, y: p.t }));

        if (liveCharts.fv) { liveCharts.fv.data.datasets[0].data = pts_fv; liveCharts.fv.update('none'); }
        if (liveCharts.fx) { liveCharts.fx.data.datasets[0].data = pts_fx; liveCharts.fx.update('none'); }
        if (liveCharts.ft) { liveCharts.ft.data.datasets[0].data = pts_ft; liveCharts.ft.update('none'); }
        if (liveCharts.tv) { liveCharts.tv.data.datasets[0].data = pts_tv; liveCharts.tv.update('none'); }
        if (liveCharts.tx) { liveCharts.tx.data.datasets[0].data = pts_tx; liveCharts.tx.update('none'); }
    }
}

function toggleLiveRecord() {
    liveRecording = !liveRecording;
    const btn = document.getElementById('btn-toggle-rec');
    const dot = document.getElementById('live-rec-dot');
    if (liveRecording) {
        if (btn) btn.innerHTML = '⏸️ PAUSE RECORDING';
        if (dot) dot.style.background = '#00ffbb';
    } else {
        if (btn) btn.innerHTML = '▶️ RESUME RECORDING';
        if (dot) dot.style.background = '#ffcc00';
    }
}

function clearLiveBuffer() {
    liveDataHistory = [];
    const countEl = document.getElementById('live-point-count');
    if (countEl) countEl.innerText = 'Buffer: 0 pts';
    Object.values(liveCharts).forEach(chart => {
        if (chart) {
            chart.data.datasets[0].data = [];
            chart.update();
        }
    });
}

function exportLiveCSV() {
    if (liveDataHistory.length === 0) {
        alert("No data recorded in buffer yet.");
        return;
    }
    let csvContent = "data:text/csv;charset=utf-8,Time,Force_N,Velocity_RPM,Displacement_mm,Torque_pct\n";
    liveDataHistory.forEach(p => {
        csvContent += `${p.time},${p.f},${p.v},${p.x},${p.t}\n`;
    });
    const encodedUri = encodeURI(csvContent);
    const link = document.createElement("a");
    link.setAttribute("href", encodedUri);
    link.setAttribute("download", `live_telemetry_${Date.now()}.csv`);
    document.body.appendChild(link);
    link.click();
    document.body.removeChild(link);
}

function exportLivePNG() {
    const canvas = document.getElementById('chart-f-v');
    if (!canvas) return;
    const imageURI = canvas.toDataURL("image/png");
    const link = document.createElement('a');
    link.download = `live_graphs_${Date.now()}.png`;
    link.href = imageURI;
    document.body.appendChild(link);
    link.click();
    document.body.removeChild(link);
}

// Start
window.onload = init;
