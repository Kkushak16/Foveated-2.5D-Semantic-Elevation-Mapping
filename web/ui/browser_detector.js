/**
 * browser_detector.js — Real object detection inside the browser.
 *
 * When the local Python YOLO server (ws://127.0.0.1:8090) is not running —
 * which is always the case on the public GitHub Pages site — the dashboard used
 * to fall back to a skin-colour heuristic that could never see a car. This
 * module loads Google's MediaPipe Object Detector (EfficientDet-Lite0, 80 COCO
 * classes: car, truck, bus, person, bicycle, chair, dog, ...) and runs it on
 * the camera frames entirely on the user's device. Nothing is uploaded.
 *
 * Loaded lazily the first time camera vision runs (≈4.6 MB model + WASM from
 * public CDNs, cached by the browser afterwards).
 */
(function () {
    'use strict';

    const VERSION = '1.2.3';
    const CDN = `https://cdn.jsdelivr.net/npm/@mediapipe/tasks-vision@${VERSION}`;
    const MODEL = 'https://storage.googleapis.com/mediapipe-models/object_detector/efficientdet_lite0/int8/1/efficientdet_lite0.tflite';

    // Everything a ground rover / car should treat as an obstacle.
    const RELEVANT = new Set([
        'person', 'bicycle', 'car', 'motorcycle', 'bus', 'truck', 'train', 'traffic light', 'fire hydrant',
        'stop sign', 'parking meter', 'bench', 'bird', 'cat', 'dog', 'horse', 'sheep', 'cow', 'backpack',
        'umbrella', 'handbag', 'suitcase', 'sports ball', 'skateboard', 'bottle', 'chair', 'couch',
        'potted plant', 'bed', 'dining table', 'toilet', 'tv', 'refrigerator'
    ]);

    // Same near/mid/far banding as python/semantic_detector.classify_range().
    function classifyRange(box, fh) {
        const [, y, , h] = box;
        const relBottom = (y + h) / Math.max(1, fh);
        const relH = h / Math.max(1, fh);
        const span = 0.85 - 0.35;
        const score = Math.min(1, (relBottom - 0.35) / span) * 0.55 + Math.min(1, relH / 0.45) * 0.45;
        if (score > 0.62) return 'near';
        if (score > 0.34) return 'mid';
        return 'far';
    }

    function iou(a, b) {
        const x1 = Math.max(a[0], b[0]), y1 = Math.max(a[1], b[1]);
        const x2 = Math.min(a[0] + a[2], b[0] + b[2]), y2 = Math.min(a[1] + a[3], b[1] + b[3]);
        const inter = Math.max(0, x2 - x1) * Math.max(0, y2 - y1);
        const uni = a[2] * a[3] + b[2] * b[3] - inter;
        return uni > 0 ? inter / uni : 0;
    }

    class BrowserObjectDetector {
        constructor() {
            this.status = 'idle';     // idle | loading | ready | failed
            this.error = null;
            this.detector = null;
            this.inferMs = 0;
            this.delegate = null;
            this._tracks = [];
            this._nextId = 1;
            this._lastTs = 0;
        }

        load() {
            if (this.status !== 'idle') return this._loading || Promise.resolve();
            this.status = 'loading';
            this._loading = (async () => {
                try {
                    const vision = await import(`${CDN}/vision_bundle.mjs`);
                    const fileset = await vision.FilesetResolver.forVisionTasks(`${CDN}/wasm`);
                    const make = (delegate) => vision.ObjectDetector.createFromOptions(fileset, {
                        baseOptions: { modelAssetPath: MODEL, delegate },
                        runningMode: 'VIDEO',
                        scoreThreshold: 0.35,
                        maxResults: 12,
                    });
                    // CPU (WASM/XNNPACK): the GPU delegate can initialise fine yet return
                    // no detections at all on some drivers / software GL, which would
                    // silently blind the HUD. CPU EfficientDet-Lite0 int8 is ~30-60 ms at
                    // 480 px, enough for the throttled ~7 fps vision loop.
                    this.detector = await make('CPU');
                    this.delegate = 'CPU';
                    this.status = 'ready';
                    console.info(`[BrowserDetector] MediaPipe EfficientDet-Lite0 ready (${this.delegate}).`);
                } catch (err) {
                    this.status = 'failed';
                    this.error = String(err && err.message || err);
                    console.warn('[BrowserDetector] could not load, using heuristic fallback:', this.error);
                }
            })();
            return this._loading;
        }

        /** source: canvas/video/image. Returns [{id,label,conf,box:[x,y,w,h],range_band}] in source pixels. */
        detect(source, w, h) {
            if (this.status !== 'ready' || !this.detector) return [];
            let ts = performance.now();
            if (ts <= this._lastTs) ts = this._lastTs + 1;   // VIDEO mode needs increasing timestamps
            this._lastTs = ts;
            const t0 = performance.now();
            let result;
            try {
                result = this.detector.detectForVideo(source, ts);
            } catch (err) {
                return [];
            }
            this.inferMs = performance.now() - t0;
            const dets = [];
            for (const d of (result && result.detections) || []) {
                const cat = d.categories && d.categories[0];
                if (!cat) continue;
                const label = String(cat.categoryName || '').toLowerCase();
                if (!RELEVANT.has(label)) continue;
                const bb = d.boundingBox;
                const box = [bb.originX, bb.originY, bb.width, bb.height];
                dets.push({ label, conf: cat.score, box, parts: [], range_band: classifyRange(box, h) });
            }
            return this._track(dets);
        }

        // Greedy IoU matching so the HUD keeps a stable ID per object.
        _track(dets) {
            const used = new Set();
            for (const d of dets) {
                let best = null, bestIou = 0.25;
                for (const t of this._tracks) {
                    if (used.has(t) || t.label !== d.label) continue;
                    const v = iou(t.box, d.box);
                    if (v > bestIou) { best = t; bestIou = v; }
                }
                if (best) {
                    used.add(best);
                    best.box = d.box; best.seen = performance.now();
                    d.id = best.id;
                } else {
                    const t = { id: this._nextId++, label: d.label, box: d.box, seen: performance.now() };
                    this._tracks.push(t); used.add(t);
                    d.id = t.id;
                }
            }
            const now = performance.now();
            this._tracks = this._tracks.filter(t => now - t.seen < 800);
            return dets;
        }
    }

    window.BrowserObjectDetector = new BrowserObjectDetector();
})();
