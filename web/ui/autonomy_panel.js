/**
 * autonomy_panel.js — Hardware view panel for the ring-based autonomy layer:
 *   • ADAS / AEB status + live 3-ring occupancy view
 *   • GPS mission planner (click the map to drop waypoints, then Start)
 *   • Place memory (remembered tiles: export to this device, import, forget)
 *
 * Talks to python/waverover_bridge.py (/api/adas, /api/nav, /api/map, /api/memory)
 * through window.BridgeAPI, which also handles back-off when no bridge runs.
 */
(function () {
    'use strict';
    const $ = (id) => document.getElementById(id);
    const B = () => window.BridgeAPI;
    const state = { waypoints: [], map: null, markers: [], line: null, roverMarker: null,
                    watchId: null, compass: null, timers: [], leafletLoading: null };

    const ZONE_COLORS = { CLEAR: '#34d399', IDLE: '#94a3b8', SPIN: '#94a3b8', WARN: '#facc15',
                          CAUTION: '#fb923c', BRAKE: '#ef4444', STOP_NO_PERCEPTION: '#ef4444' };
    const ZONE_TEXT = { CLEAR: 'Path clear', IDLE: 'Stopped', SPIN: 'Turning in place',
                        WARN: 'Forward collision warning', CAUTION: 'Speed limited (keeping safe gap)',
                        BRAKE: 'EMERGENCY BRAKE — obstacle in path', STOP_NO_PERCEPTION: 'Stopped — no fresh sensor data' };
    const RING_NAMES = ['Ring 0 · near (brake zone)', 'Ring 1 · mid (speed-limit zone)', 'Ring 2 · far (warning / planning)'];

    function visible() {
        const panel = $('ap-panel');
        return !document.hidden && $('hardware-view')?.classList.contains('active') && panel && panel.offsetParent !== null;
    }

    function setText(id, txt) { const el = $(id); if (el && el.textContent !== txt) el.textContent = txt; }

    // ── ADAS + ring view ──────────────────────────────────────────────────
    async function pollAdas() {
        if (!visible()) return;
        try {
            const st = await B().json('/api/adas/state', {}, 'adas');
            const a = st.adas || {};
            const zone = a.zone || 'IDLE';
            const badge = $('ap-zone');
            if (badge) {
                badge.textContent = zone;
                badge.style.background = ZONE_COLORS[zone] || '#94a3b8';
            }
            setText('ap-zone-text', ZONE_TEXT[zone] || zone);
            setText('ap-ttc', a.ttc_s == null ? '—' : `${a.ttc_s.toFixed(1)} s`);
            setText('ap-dfree', a.d_free_m == null ? '—' : `${a.d_free_m.toFixed(2)} m`);
            setText('ap-dstop', `${(a.d_stop_m || 0).toFixed(2)} m`);
            setText('ap-scale', `${Math.round((a.speed_scale ?? 1) * 100)} %`);
            setText('ap-ring', a.ring == null ? '—' : RING_NAMES[a.ring] || `Ring ${a.ring}`);
            const c = a.counters || {};
            setText('ap-counters', `AEB ${c.aeb || 0} · capped ${c.capped || 0} · deadman ${c.deadman || 0}`);
            setText('ap-warnings', (a.warnings || []).join(' · ') || 'none');
            const cfg = a.config || {};
            if ($('ap-adas-toggle')) $('ap-adas-toggle').checked = !!cfg.adas_enabled;
            if ($('ap-aeb-toggle')) $('ap-aeb-toggle').checked = !!cfg.aeb_enabled;
            const sensors = Object.values(st.sensors || {}).map(s =>
                `${s.name}: ${s.fresh ? Math.round(s.gate * 100) + '%' : 'no data'}`).join(' · ');
            setText('ap-sensors', sensors + (st.lidar_error ? ` · LiDAR: ${st.lidar_error}` : ''));
            setText('ap-bridge', 'Bridge online');
        } catch (e) {
            setText('ap-bridge', 'Bridge offline — start python/waverover_bridge.py');
        }
    }

    async function pollRings() {
        if (!visible()) return;
        const cv = $('ap-rings');
        if (!cv) return;
        let data;
        try { data = await B().json('/api/map/rings', {}, 'rings'); } catch (e) { return; }
        const ctx = cv.getContext('2d');
        const W = cv.width, H = cv.height, cx = W / 2, cy = H * 0.78;
        const maxR = data.rings[data.rings.length - 1].max_m;
        // Non-linear radius so all three rings are readable: each ring gets a third.
        const radius = (d) => {
            for (let i = 0; i < data.rings.length; i++) {
                const r = data.rings[i];
                if (d <= r.max_m) return (i + (d - r.min_m) / (r.max_m - r.min_m)) * (cy - 8) / data.rings.length;
            }
            return cy - 8;
        };
        ctx.clearRect(0, 0, W, H);
        const fills = ['rgba(239,68,68,0.10)', 'rgba(251,146,60,0.08)', 'rgba(250,204,21,0.06)'];
        for (let i = data.rings.length - 1; i >= 0; i--) {
            const r = radius(data.rings[i].max_m);
            ctx.beginPath(); ctx.arc(cx, cy, r, Math.PI, 2 * Math.PI); ctx.lineTo(cx, cy); ctx.closePath();
            ctx.fillStyle = fills[i]; ctx.fill();
            ctx.strokeStyle = 'rgba(148,163,184,0.35)'; ctx.stroke();
            ctx.fillStyle = '#94a3b8'; ctx.font = '10px JetBrains Mono, monospace';
            ctx.fillText(`${data.rings[i].max_m} m · ${Math.round(data.rings[i].cell_m * 100)} cm`, cx + 4, cy - r + 11);
        }
        for (const [x, y, score, ring, cls, mem] of data.cells) {
            if (x < -0.05) continue; // rear half hidden in this forward view
            const d = Math.hypot(x, y), a = Math.atan2(y, x);
            const r = radius(d);
            const px = cx - r * Math.sin(a), py = cy - r * Math.cos(a);
            ctx.fillStyle = cls === 1 ? `rgba(56,189,248,${0.3 + 0.7 * Math.min(1, score)})`
                                      : `rgba(248,113,113,${0.3 + 0.7 * Math.min(1, score)})`;
            if (mem) { ctx.strokeStyle = '#a78bfa'; ctx.strokeRect(px - 1.5, py - 1.5, 3, 3); }
            else ctx.fillRect(px - 1.5, py - 1.5, 3, 3);
        }
        ctx.font = '11px Inter, sans-serif';
        for (const o of data.objects || []) {
            const a = o.bearing_rad, r = radius(o.range_m);
            const px = cx - r * Math.sin(a), py = cy - r * Math.cos(a);
            ctx.fillStyle = '#f8fafc';
            ctx.fillText(`${o.label} ${o.range_m.toFixed(1)}m`, px + 4, py - 4);
        }
        ctx.fillStyle = '#38bdf8';
        ctx.beginPath(); ctx.moveTo(cx, cy - 9); ctx.lineTo(cx - 6, cy + 5); ctx.lineTo(cx + 6, cy + 5); ctx.fill();
        setText('ap-cells', `${data.total_cells} occupied cells · ${maxR} m view`);
    }

    async function saveAdasConfig() {
        try {
            await B().post('/api/adas/config', {
                adas_enabled: $('ap-adas-toggle').checked,
                aeb_enabled: $('ap-aeb-toggle').checked,
            }, 'adas-config');
            pollAdas();
        } catch (e) { alert('Could not reach the bridge.'); }
    }

    // ── GPS mission ───────────────────────────────────────────────────────
    function loadLeaflet() {
        if (window.L) return Promise.resolve();
        if (state.leafletLoading) return state.leafletLoading;
        state.leafletLoading = new Promise((resolve, reject) => {
            const css = document.createElement('link');
            css.rel = 'stylesheet';
            css.href = 'https://unpkg.com/leaflet@1.9.4/dist/leaflet.css';
            css.integrity = 'sha256-p4NxAoJBhIIN+hmNHrzRCf9tD/miZyoHS5obTRR9BMY=';
            css.crossOrigin = '';
            document.head.appendChild(css);
            const js = document.createElement('script');
            js.src = 'https://unpkg.com/leaflet@1.9.4/dist/leaflet.js';
            js.integrity = 'sha256-20nQCchB9co0qIjJZRGuk2/Z9VM+kNiyxNV1lvTlZBo=';
            js.crossOrigin = '';
            js.onload = resolve;
            js.onerror = reject;
            document.head.appendChild(js);
        });
        return state.leafletLoading;
    }

    async function initMap() {
        if (state.map || !$('ap-map')) return;
        try { await loadLeaflet(); } catch (e) { setText('ap-nav-status', 'Map library could not load (offline?).'); return; }
        state.map = L.map('ap-map', { zoomControl: true }).setView([27.2046, 78.0102], 17);
        L.tileLayer('https://tile.openstreetmap.org/{z}/{x}/{y}.png', {
            maxZoom: 20, maxNativeZoom: 19,
            attribution: '&copy; <a href="https://www.openstreetmap.org/copyright">OpenStreetMap</a> contributors',
        }).addTo(state.map);
        state.map.on('click', (ev) => { addWaypoint(ev.latlng.lat, ev.latlng.lng); });
        state.roverMarker = L.circleMarker([0, 0], { radius: 7, color: '#38bdf8', fillOpacity: 0.9 });
    }

    function drawWaypoints() {
        if (!state.map) return;
        state.markers.forEach(m => m.remove());
        state.markers = state.waypoints.map((w, i) => L.marker([w.lat, w.lon], { title: `Waypoint ${i + 1}` })
            .bindTooltip(String(i + 1), { permanent: true, direction: 'top' }).addTo(state.map));
        if (state.line) state.line.remove();
        state.line = L.polyline(state.waypoints.map(w => [w.lat, w.lon]), { color: '#f59e0b', weight: 3 }).addTo(state.map);
        setText('ap-wp-count', `${state.waypoints.length} waypoint${state.waypoints.length === 1 ? '' : 's'}`);
    }

    function addWaypoint(lat, lon) {
        if (state.waypoints.length >= 200) return;
        state.waypoints.push({ lat: +lat.toFixed(7), lon: +lon.toFixed(7) });
        drawWaypoints();
    }

    function clearWaypoints() { state.waypoints = []; drawWaypoints(); }

    async function sendMission() {
        if (!state.waypoints.length) { alert('Click the map to add at least one waypoint.'); return; }
        const radius = parseFloat($('ap-radius').value) || 2.5;
        try {
            await B().post('/api/nav/mission', { waypoints: state.waypoints, arrival_radius_m: radius }, 'nav-mission');
            await B().post('/api/nav/start', {}, 'nav-start');
            pollNav();
        } catch (e) { alert('Could not reach the bridge to start the mission.'); }
    }

    async function stopMission() {
        try { await B().post('/api/nav/stop', {}, 'nav-stop'); pollNav(); } catch (e) { /* offline */ }
    }

    async function pollNav() {
        if (!visible()) return;
        try {
            const st = await B().json('/api/nav/state', {}, 'nav');
            const n = st.nav || {}, g = st.gps || {}, h = st.heading || {};
            let line = `Mission: ${n.state || 'IDLE'}`;
            if (n.count) line += ` · waypoint ${Math.min(n.index + 1, n.count)}/${n.count}`;
            if (n.distance_m != null) line += ` · ${n.distance_m} m to go, bearing ${n.bearing_deg}°`;
            if (n.note) line += ` · ${n.note}`;
            setText('ap-nav-status', line);
            const gpsTxt = g.valid
                ? `GPS ${g.source}: ${g.lat.toFixed(6)}, ${g.lon.toFixed(6)}${g.accuracy_m ? ` ±${Math.round(g.accuracy_m)} m` : ''}${g.sats ? ` · ${g.sats} sats` : ''}`
                : `GPS: no fix${st.gps_error ? ` (${st.gps_error})` : ''}`;
            setText('ap-gps', `${gpsTxt} · heading ${h.known ? `${h.compass_deg}° (${h.source})` : 'unknown — drives straight briefly to learn it'}`);
            if (state.map && g.valid) {
                state.roverMarker.setLatLng([g.lat, g.lon]).addTo(state.map);
                if (!state._centered) { state.map.setView([g.lat, g.lon], 18); state._centered = true; }
            }
        } catch (e) { /* bridge offline, BridgeAPI backs off */ }
    }

    function onCompass(ev) {
        let heading = null;
        if (typeof ev.webkitCompassHeading === 'number') heading = ev.webkitCompassHeading;      // iOS
        else if (ev.absolute && typeof ev.alpha === 'number') heading = (360 - ev.alpha) % 360;  // Android
        if (heading != null) state.compass = heading;
    }

    async function togglePhoneGps() {
        const btn = $('ap-gps-btn');
        if (state.watchId != null) {
            navigator.geolocation.clearWatch(state.watchId);
            state.watchId = null;
            window.removeEventListener('deviceorientationabsolute', onCompass);
            window.removeEventListener('deviceorientation', onCompass);
            if (btn) btn.textContent = '📍 Use this device\'s GPS';
            return;
        }
        if (!window.isSecureContext || !navigator.geolocation) {
            alert('Location needs a secure page. Open the dashboard via https:// (GitHub Pages or the bridge with --cert/--key) or via http://localhost:8081, or fit a USB GPS to the bridge (--gps COMx).');
            return;
        }
        try {
            if (typeof DeviceOrientationEvent !== 'undefined' && typeof DeviceOrientationEvent.requestPermission === 'function') {
                await DeviceOrientationEvent.requestPermission();
            }
        } catch (e) { /* compass optional */ }
        window.addEventListener('deviceorientationabsolute', onCompass);
        window.addEventListener('deviceorientation', onCompass);
        state.watchId = navigator.geolocation.watchPosition((pos) => {
            const c = pos.coords;
            B().post('/api/nav/gps', {
                lat: c.latitude, lon: c.longitude, accuracy: c.accuracy,
                heading: Number.isFinite(c.heading) ? c.heading : null,
                speed: Number.isFinite(c.speed) ? c.speed : null,
                compass: state.compass,
            }, 'nav-gps').catch(() => { });
            if (state.map) {
                state.roverMarker.setLatLng([c.latitude, c.longitude]).addTo(state.map);
                if (!state._centered) { state.map.setView([c.latitude, c.longitude], 18); state._centered = true; }
            }
        }, (err) => { setText('ap-gps', `Device GPS error: ${err.message}`); },
        { enableHighAccuracy: true, maximumAge: 1000, timeout: 15000 });
        if (btn) btn.textContent = '⏹ Stop sharing GPS';
    }

    // ── Place memory ──────────────────────────────────────────────────────
    function fmtBytes(n) { return n > 1048576 ? (n / 1048576).toFixed(1) + ' MB' : (n / 1024).toFixed(1) + ' KB'; }

    async function pollMemory() {
        if (!visible()) return;
        try {
            const data = await B().json('/api/memory/tiles', {}, 'memory');
            const s = data.state || {};
            setText('ap-mem-summary', `Current place: ${s.current || '—'} · ${s.tiles} remembered place(s), ${fmtBytes(s.disk_bytes || 0)} on disk · live rings ${fmtBytes(s.hot_bytes || 0)}`);
            if ($('ap-mem-toggle')) $('ap-mem-toggle').checked = !!s.enabled;
            const list = $('ap-mem-list');
            if (!list) return;
            const sig = JSON.stringify(data.tiles.map(t => [t.key, t.bytes, t.current]));
            if (list.dataset.sig === sig) return;
            list.dataset.sig = sig;
            list.innerHTML = '';
            if (!data.tiles.length) {
                list.innerHTML = '<li class="ap-muted">Nothing remembered yet. Places are saved when the rover leaves them.</li>';
                return;
            }
            for (const t of data.tiles) {
                const li = document.createElement('li');
                const name = document.createElement('span');
                name.textContent = `${t.current ? '● ' : ''}${t.key} · ${fmtBytes(t.bytes)}`;
                const exp = document.createElement('a');
                exp.textContent = 'Save to this device';
                exp.href = B().base() + '/api/memory/export?key=' + encodeURIComponent(t.key);
                exp.setAttribute('download', t.key.replace(':', '_') + '.npz');
                const del = document.createElement('button');
                del.type = 'button';
                del.textContent = 'Forget';
                del.addEventListener('click', () => forgetTile(t.key));
                li.append(name, exp, del);
                list.appendChild(li);
            }
        } catch (e) { /* offline */ }
    }

    async function forgetTile(key) {
        if (key == null && !confirm('Forget every remembered place?')) return;
        try { await B().post('/api/memory/forget', key ? { key } : {}, 'memory-forget'); } catch (e) { /* offline */ }
        $('ap-mem-list').dataset.sig = '';
        pollMemory();
    }

    async function importTile(file) {
        if (!file) return;
        try {
            const res = await B().call('/api/memory/import', { method: 'POST', body: await file.arrayBuffer(),
                headers: { 'Content-Type': 'application/octet-stream' } }, 'memory-import');
            const info = await res.json();
            alert(res.ok ? `Restored ${info.key} (${info.cells} cells${info.recalled_now ? `, ${info.recalled_now} recalled now` : ''}).` : (info.error || 'Import failed'));
        } catch (e) { alert('Could not reach the bridge.'); }
        $('ap-mem-list').dataset.sig = '';
        pollMemory();
    }

    async function toggleMemory() {
        try { await B().post('/api/memory/config', { enabled: $('ap-mem-toggle').checked }, 'memory-config'); } catch (e) { /* offline */ }
    }

    // ── camera calibration ────────────────────────────────────────────────
    async function loadCamera() {
        try {
            const c = await B().json('/api/camera/config', {}, 'camera');
            if ($('ap-cam-height')) $('ap-cam-height').value = c.height_m;
            if ($('ap-cam-hfov')) $('ap-cam-hfov').value = c.hfov_deg;
            if ($('ap-cam-pitch')) $('ap-cam-pitch').value = c.pitch_deg;
        } catch (e) { /* bridge offline */ }
    }
    async function saveCamera() {
        try {
            await B().post('/api/camera/config', {
                height_m: parseFloat($('ap-cam-height').value),
                hfov_deg: parseFloat($('ap-cam-hfov').value),
                pitch_deg: parseFloat($('ap-cam-pitch').value),
            }, 'camera-save');
            $('ap-cam-save').textContent = 'Saved ✓';
            setTimeout(() => { $('ap-cam-save').textContent = 'Save calibration'; }, 1500);
        } catch (e) { alert('Could not reach the bridge.'); }
    }

    async function calibrateFromObject() {
        const out = $('ap-calib-result');
        const dist = parseFloat($('ap-calib-dist').value);
        if (!(dist >= 0.3)) { out.textContent = 'Enter the measured distance in metres.'; return; }
        out.textContent = 'Calibrating…';
        try {
            const res = await B().call('/api/camera/calibrate', { method: 'POST', headers: { 'Content-Type': 'application/json' },
                body: JSON.stringify({ distance_m: dist }) }, 'camera-calib');
            const r = await res.json();
            if (!res.ok) { out.textContent = '⚠️ ' + (r.error || 'Calibration failed'); return; }
            out.textContent = `✓ ${r.object}: field of view ${r.before.hfov_deg}° → ${r.after.hfov_deg}°, lens height ${r.before.height_m} m → ${r.after.height_m} m. It now measures ${r.measured_now_m} m (you said ${r.distance_m} m).` + (r.height_note ? ' ' + r.height_note : '');
            loadCamera();
        } catch (e) { out.textContent = '⚠️ Could not reach the bridge.'; }
    }

    // ── wiring ────────────────────────────────────────────────────────────
    function start() {
        if (!$('ap-panel') || !window.BridgeAPI) return;
        $('ap-adas-toggle')?.addEventListener('change', saveAdasConfig);
        $('ap-aeb-toggle')?.addEventListener('change', () => {
            if (!$('ap-aeb-toggle').checked && !confirm('Turn off automatic emergency braking? The rover will no longer stop for obstacles on its own.')) {
                $('ap-aeb-toggle').checked = true; return;
            }
            saveAdasConfig();
        });
        $('ap-gps-btn')?.addEventListener('click', togglePhoneGps);
        $('ap-cam-save')?.addEventListener('click', saveCamera);
        $('ap-calib-run')?.addEventListener('click', calibrateFromObject);
        document.querySelector('.ap-calib')?.addEventListener('toggle', (e) => { if (e.target.open) loadCamera(); });
        $('ap-wp-clear')?.addEventListener('click', clearWaypoints);
        $('ap-wp-undo')?.addEventListener('click', () => { state.waypoints.pop(); drawWaypoints(); });
        $('ap-mission-start')?.addEventListener('click', sendMission);
        $('ap-mission-stop')?.addEventListener('click', stopMission);
        $('ap-mem-toggle')?.addEventListener('change', toggleMemory);
        $('ap-mem-forget-all')?.addEventListener('click', () => forgetTile(null));
        $('ap-mem-import')?.addEventListener('change', (e) => importTile(e.target.files[0]));

        // Load the map only once the panel is actually on screen.
        const io = new IntersectionObserver((entries) => {
            if (entries.some(e => e.isIntersecting)) { initMap(); io.disconnect(); }
        });
        io.observe($('ap-map'));

        state.timers.push(setInterval(pollAdas, 400), setInterval(pollRings, 500),
                          setInterval(pollNav, 1000), setInterval(pollMemory, 3000));
    }

    if (document.readyState === 'loading') document.addEventListener('DOMContentLoaded', start);
    else start();
})();
