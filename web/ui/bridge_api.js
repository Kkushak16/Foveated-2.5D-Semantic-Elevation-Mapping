/**
 * bridge_api.js — Where is the rover bridge, and is it worth calling right now?
 *
 *  - If this page is served BY the bridge (http://<pi-or-laptop>:8081/), the
 *    API is same-origin. This is the recommended way to use a Raspberry Pi /
 *    LAN rover: an HTTPS page (GitHub Pages) is not allowed to call a plain
 *    http://192.168.x.x address (mixed content), but the bridge's own page is.
 *  - Otherwise the bridge is http://localhost:8081 (browsers allow an HTTPS
 *    page to reach localhost) or whatever host the user saved in the wizard.
 *  - Failed endpoints back off exponentially (1 s → 30 s) instead of being
 *    polled every 600 ms forever while no bridge is running.
 */
(function () {
    'use strict';
    const KEY = 'lidar.bridgeHost';
    // A bridge can only serve this page from this machine or the local network
    // (plain http, localhost, a private IP or a .local name). Public HTTPS hosts
    // such as GitHub Pages or Vercel never have a same-origin /api.
    const host = location.hostname;
    const localHost = location.protocol === 'http:' || /^(localhost|127\.|10\.|192\.168\.|172\.(1[6-9]|2\d|3[01])\.|\[?::1\]?$)/.test(host) || /\.local$/i.test(host);
    const onPublicHost = location.protocol === 'file:' || !localHost;
    const backoff = new Map(); // key -> { fails, next }

    const api = {
        sameOrigin: false,   // this page is served by the Python bridge
        proxy: false,        // this page is served by web/server/websocket_bridge.js (proxies /api)
        probed: onPublicHost,

        base() {
            if (api.sameOrigin || api.proxy) return location.origin;
            try {
                const saved = localStorage.getItem(KEY);
                if (saved) return saved.replace(/\/+$/, '');
            } catch (e) { /* storage blocked */ }
            return 'http://localhost:8081';
        },

        setBase(url) {
            try { localStorage.setItem(KEY, String(url || '').replace(/\/+$/, '')); } catch (e) { /* noop */ }
        },

        /** Relative "/api/..." calls only make sense when a local server serves this page. */
        relativeAllowed() {
            return !onPublicHost && (api.sameOrigin || api.proxy || !api.probed);
        },

        canTry(key) {
            const b = backoff.get(key);
            return !b || Date.now() >= b.next;
        },
        ok(key) { backoff.delete(key); },
        fail(key) {
            const b = backoff.get(key) || { fails: 0, next: 0 };
            b.fails += 1;
            b.next = Date.now() + Math.min(30000, 1000 * Math.pow(2, b.fails - 1));
            backoff.set(key, b);
        },

        /** fetch with backoff bookkeeping. Rejects fast while backing off. */
        async call(path, opts = {}, key = path) {
            if (!api.canTry(key)) throw new Error('bridge backoff');
            try {
                const res = await fetch(api.base() + path, { signal: AbortSignal.timeout(opts.timeout || 3500), ...opts });
                api.ok(key);
                return res;
            } catch (err) {
                api.fail(key);
                throw err;
            }
        },
        async json(path, opts = {}, key = path) {
            const res = await api.call(path, opts, key);
            if (!res.ok) throw new Error('HTTP ' + res.status);
            return res.json();
        },
        post(path, body, key = path) {
            return api.json(path, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body || {}) }, key);
        },
    };

    // Same-origin relative API call, skipped on hosts that cannot have one.
    window.relFetch = function (url, opts) {
        if (!api.relativeAllowed()) return Promise.reject(new Error('no same-origin API on this host'));
        return fetch(url, opts);
    };

    // One probe: is this page served by the bridge itself?
    if (!onPublicHost) {
        // One request tells all three cases apart: the Python bridge answers it itself,
        // the Node server (web/server/websocket_bridge.js) tags its proxied replies with
        // X-Served-By (even a 502 while the Python bridge is still starting), and a
        // plain static server answers 404.
        fetch('/api/bridge/info', { signal: AbortSignal.timeout(1500) })
            .then(async (r) => {
                if (r.headers.get('X-Served-By') === 'node-proxy') { api.proxy = true; return; }
                const info = r.ok ? await r.json() : null;
                if (info && info.bridge) api.sameOrigin = true;
            })
            .catch(() => { })
            .finally(() => { api.probed = true; });
    }

    /** Resolves once we know whether this page is served by the bridge / Node proxy. */
    api.ready = new Promise((resolve) => {
        const t0 = Date.now();
        (function wait() { (api.probed || Date.now() - t0 > 2000) ? resolve(api) : setTimeout(wait, 50); })();
    });

    api.publicHost = onPublicHost;
    window.BridgeAPI = api;
})();
