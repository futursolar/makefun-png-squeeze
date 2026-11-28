import { chmodSync, mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';
import { constants, deflateSync, inflateSync } from 'node:zlib';

const PNG_SIG = Uint8Array.of(137, 80, 78, 71, 13, 10, 26, 10);

const CRC_TABLE = (() => {
  const t = new Int32Array(256);
  for (let n = 0; n < 256; n++) {
    let c = n;
    for (let k = 0; k < 8; k++) c = (c & 1) ? (0xedb88320 ^ (c >>> 1)) : (c >>> 1);
    t[n] = c;
  }
  return t;
})();

function crc32(bytes: Uint8Array, start = 0, end = bytes.length): number {
  let c = -1;
  for (let i = start; i < end; i++) c = CRC_TABLE[(c ^ bytes[i]) & 0xff] ^ (c >>> 8);
  return (c ^ -1) >>> 0;
}

function writeChunk(out: Uint8Array, view: DataView, at: number, type: string, data: Uint8Array): number {
  view.setUint32(at, data.length);
  out[at + 4] = type.charCodeAt(0);
  out[at + 5] = type.charCodeAt(1);
  out[at + 6] = type.charCodeAt(2);
  out[at + 7] = type.charCodeAt(3);
  out.set(data, at + 8);
  view.setUint32(at + 8 + data.length, crc32(out, at + 4, at + 8 + data.length));
  return at + 12 + data.length;
}

function buildPng(width: number, height: number, colourType: number, plte: Uint8Array | null, trns: Uint8Array | null, idat: Uint8Array): Uint8Array {
  const ihdr = new Uint8Array(13);
  const iv = new DataView(ihdr.buffer);
  iv.setUint32(0, width);
  iv.setUint32(4, height);
  ihdr[8] = 8;
  ihdr[9] = colourType;
  let size = 8 + (12 + 13) + (12 + idat.length) + 12;
  if (plte) size += 12 + plte.length;
  if (trns) size += 12 + trns.length;
  const out = new Uint8Array(size);
  const view = new DataView(out.buffer);
  out.set(PNG_SIG, 0);
  let at = 8;
  at = writeChunk(out, view, at, 'IHDR', ihdr);
  if (plte) at = writeChunk(out, view, at, 'PLTE', plte);
  if (trns) at = writeChunk(out, view, at, 'tRNS', trns);
  at = writeChunk(out, view, at, 'IDAT', idat);
  writeChunk(out, view, at, 'IEND', new Uint8Array(0));
  return out;
}

function paeth(a: number, b: number, c: number): number {
  const p = a + b - c;
  const pa = p > a ? p - a : a - p;
  const pb = p > b ? p - b : b - p;
  const pc = p > c ? p - c : c - p;
  if (pa <= pb && pa <= pc) return a;
  return pb <= pc ? b : c;
}

function decodePng(bytes: Uint8Array): { width: number; height: number; rgba: Uint8Array } {
  const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  let at = 8;
  let width = 0;
  let height = 0;
  const idats: Uint8Array[] = [];
  while (at < bytes.length) {
    const len = view.getUint32(at);
    const type = String.fromCharCode(bytes[at + 4], bytes[at + 5], bytes[at + 6], bytes[at + 7]);
    const data = bytes.subarray(at + 8, at + 8 + len);
    at += 12 + len;
    if (type === 'IHDR') {
      const dv = new DataView(data.buffer, data.byteOffset, 13);
      width = dv.getUint32(0);
      height = dv.getUint32(4);
    } else if (type === 'IDAT') {
      idats.push(data);
    } else if (type === 'IEND') {
      break;
    }
  }
  const stride = width * 4;
  const raw = inflateSync(idats.length === 1 ? idats[0] : Buffer.concat(idats));
  const rgba = new Uint8Array(width * height * 4);
  for (let y = 0; y < height; y++) {
    const ft = raw[y * (stride + 1)];
    const src = y * (stride + 1) + 1;
    const dst = y * stride;
    if (ft === 0) {
      rgba.set(raw.subarray(src, src + stride), dst);
    } else {
      for (let i = 0; i < stride; i++) {
        const a = i >= 4 ? rgba[dst + i - 4] : 0;
        const b = y > 0 ? rgba[dst - stride + i] : 0;
        const c = y > 0 && i >= 4 ? rgba[dst - stride + i - 4] : 0;
        const pred = ft === 1 ? a : ft === 2 ? b : ft === 3 ? ((a + b) >> 1) : paeth(a, b, c);
        rgba[dst + i] = (raw[src + i] + pred) & 0xff;
      }
    }
  }
  return { width, height, rgba };
}

const wasmBytes = readFileSync(new URL('./engine.wasm', import.meta.url));
const wasmInstance = new WebAssembly.Instance(new WebAssembly.Module(wasmBytes), {});
const wasm = wasmInstance.exports as {
  memory: WebAssembly.Memory;
  get_in_ptr: () => number;
  get_work_ptr: () => number;
  get_out_ptr: () => number;
  compute_tsp_palette_order: (width: number, height: number, nCols: number) => void;
  filter_samples_mode: (width: number, height: number, bpp: number, mode: number) => number;
  estimate_raw_bytes: (rawLen: number, bpp: number, stridePlus1: number) => number;
  optimize_band_filters_dual: (width: number, height: number, bpp: number, effortScale: number) => number;
  polish_raw_filters: (width: number, height: number, bpp: number) => number;
  zopfli_compress_raw: (rawLen: number, bpp: number, stridePlus1: number, effortScale: number) => number;
};

interface ShadowMeta {
  prim: Int16Array;
  g: Uint8Array;
}

interface FormSpec {
  id: number;
  colourType: number;
  bpp: number;
  samples: Uint8Array;
  plte: Uint8Array | null;
  trns: Uint8Array | null;
  modes: number[];
  shadowMeta: ShadowMeta | null;
}

interface HubRamp {
  bg: number;
  fg: number;
  pts: number[];
  score: number;
}

interface CrispJump {
  pts: number[];
  score: number;
}

interface HubSpec {
  bg: number;
  pos: number[] | null;
  neg: number[] | null;
}

// Smooth-CC Multi-Hub Sign-Aligned Shadow-PLTE builder for opaque 8-bit greyscale images with free palette slots.
// Maps anti-aliased UI text ramps [bg, c1, c2, c3, fg] to consecutive palette indices while preserving smooth
// photo gradients via shadow duplicate entries for overlapping ramp values (never duplicating hub backgrounds).
function buildGreyShadowPlteForms(g: Uint8Array, width: number, height: number, nextIdRef: { id: number }): FormSpec[] {
  const n = width * height;
  const hist = new Int32Array(256);
  for (let i = 0; i < n; i++) hist[g[i]]++;
  let usedCount = 0;
  for (let v = 0; v < 256; v++) if (hist[v] > 0) usedCount++;
  const freeSlots = 256 - usedCount;
  if (freeSlots < 1) return [];

  const W = new Int32Array(256 * 256);
  for (let y = 0; y < height; y++) {
    const ro = y * width;
    for (let x = 0; x < width; x++) {
      const c = g[ro + x];
      if (x > 0) { const l = g[ro + x - 1]; if (c !== l) { W[c * 256 + l]++; W[l * 256 + c]++; } }
      if (y > 0) { const u = g[ro - width + x]; if (c !== u) { W[c * 256 + u]++; W[u * 256 + c]++; } }
    }
  }

  const smoothW = new Int32Array(256);
  const isSmooth = new Uint8Array(256);
  for (let v = 0; v < 256; v++) {
    if (hist[v] === 0) continue;
    let sw = 0;
    if (v > 0) sw += W[v * 256 + (v - 1)];
    if (v < 255) sw += W[v * 256 + (v + 1)];
    if (v > 1) sw += (W[v * 256 + (v - 2)] >> 1);
    if (v < 254) sw += (W[v * 256 + (v + 2)] >> 1);
    smoothW[v] = sw;
    if (sw >= 220) isSmooth[v] = 1;
  }

  const rawHubs: { bg: number; jw: number; count: number }[] = [];
  for (let bg = 0; bg < 256; bg++) {
    if (hist[bg] < 12000) continue;
    let jw = 0;
    for (let o = 0; o < 256; o++) if (Math.abs(o - bg) >= 8) jw += W[bg * 256 + o];
    if (jw >= 1500) rawHubs.push({ bg, jw, count: hist[bg] });
  }
  rawHubs.sort((a, b) => (b.count * Math.sqrt(b.jw)) - (a.count * Math.sqrt(a.jw)) || a.bg - b.bg);
  if (rawHubs.length === 0) return [];

  const findHubRamps = (bg: number, forbidSet: Set<number>): HubRamp[] => {
    const cands: HubRamp[] = [];
    for (let fg = 0; fg < 256; fg++) {
      if (Math.abs(fg - bg) < 20 || hist[fg] < 200 || forbidSet.has(fg)) continue;
      const pickStep = (k: number, leftV: number, rightV: number, useMin: boolean): number => {
        const target = Math.round((fg * k + bg * (4 - k)) / 4);
        let bv = -1;
        let bw = -1;
        for (let d = -1; d <= 1; d++) {
          const c = target + d;
          if (c < 0 || c > 255 || hist[c] === 0 || forbidSet.has(c)) continue;
          const wl = W[leftV * 256 + c];
          const wr = W[rightV * 256 + c];
          const baseW = useMin ? (Math.min(wl, wr) * 2 + wl + wr) : (wl + wr);
          const w = baseW * (d === 0 ? 5 : 3);
          if (w > bw) { bw = w; bv = c; }
        }
        return bw > 0 ? bv : -1;
      };
      const c2 = pickStep(2, bg, fg, true);
      if (c2 < 0) continue;
      const c1 = pickStep(1, bg, c2, false);
      if (c1 < 0) continue;
      const c3 = pickStep(3, c2, fg, false);
      if (c3 < 0) continue;
      const pts = [bg, c1, c2, c3, fg];
      if (new Set(pts).size < 5) continue;
      const [p0, p1, p2, p3, p4] = pts;
      const wBgC2 = W[p0 * 256 + p2];
      const wC2Fg = W[p2 * 256 + p4];
      const wC1 = W[p0 * 256 + p1] + W[p1 * 256 + p2];
      const wC3 = W[p2 * 256 + p3] + W[p3 * 256 + p4];
      const wFgConn = W[p0 * 256 + p4] + wC2Fg + W[p3 * 256 + p4];
      if (wBgC2 < 200 || wC2Fg < 200 || wFgConn < 600 || wC1 < 150 || wC3 < 150) continue;
      if (wFgConn * 2 < smoothW[p4]) continue;
      let score = 0;
      for (let i = 0; i < 5; i++) {
        for (let j = i + 1; j < 5; j++) {
          if (Math.abs(pts[i] - pts[j]) >= 6) score += W[pts[i] * 256 + pts[j]];
        }
      }
      if (score >= 2000) cands.push({ bg, fg, pts, score });
    }
    cands.sort((a, b) => b.score - a.score || a.fg - b.fg);
    return cands;
  };

  const findCrispNbr = (bg: number, excludeSet: Set<number>): CrispJump | null => {
    let bestV = -1;
    let bestW = 0;
    for (let v = 0; v < 256; v++) {
      if (Math.abs(v - bg) < 8 || excludeSet.has(v)) continue;
      const w = W[bg * 256 + v];
      if (w >= 1800 && w * 2 > smoothW[v] && w > bestW) { bestW = w; bestV = v; }
    }
    return bestV >= 0 ? { pts: [bg, bestV], score: bestW } : null;
  };

  interface SelectedHub {
    bg: number;
    jw: number;
    count: number;
    r1: HubRamp | null;
    r2: HubRamp | null;
    crispNoR2: CrispJump | null;
  }

  const selectedHubs: SelectedHub[] = [];
  const selectedBgSet = new Set<number>();
  const claimedRampPts = new Set<number>();

  for (const h of rawHubs) {
    if (selectedHubs.length >= 3) break;
    if (claimedRampPts.has(h.bg) && h.count < 60000) continue;
    const rs = findHubRamps(h.bg, selectedBgSet);
    let r1: HubRamp | null = null;
    let r2: HubRamp | null = null;
    if (rs.length > 0) {
      r1 = rs[0];
      const r1Set = new Set(r1.pts);
      for (let k = 1; k < rs.length; k++) {
        if (rs[k].score >= 2000 && rs[k].pts.slice(1).every((v) => !r1Set.has(v))) {
          r2 = rs[k];
          break;
        }
      }
    }
    const excl = new Set<number>([...selectedBgSet, h.bg]);
    if (r1) for (const v of r1.pts) excl.add(v);
    const crispNoR2 = findCrispNbr(h.bg, excl);
    if (!r1 && !crispNoR2) continue;

    selectedHubs.push({ ...h, r1, r2, crispNoR2 });
    selectedBgSet.add(h.bg);
    if (r1) for (let k = 1; k < r1.pts.length; k++) claimedRampPts.add(r1.pts[k]);
    if (r2) for (let k = 1; k < r2.pts.length; k++) claimedRampPts.add(r2.pts[k]);
  }
  if (selectedHubs.length === 0) return [];

  const seenPlteKey = new Set<string>();

  const buildFromHubSpecs = (hubSpecsIn: HubSpec[], preserveBgSmooth: boolean): FormSpec | null => {
    const bgSet = new Set(hubSpecsIn.map((s) => s.bg));
    const hubSpecs: HubSpec[] = hubSpecsIn
      .map((s) => ({
        bg: s.bg,
        pos: s.pos && !s.pos.slice(1).some((v) => bgSet.has(v)) ? s.pos.slice() : null,
        neg: s.neg && !s.neg.slice(1).some((v) => bgSet.has(v)) ? s.neg.slice() : null,
      }))
      .filter((s) => s.pos || s.neg);
    if (hubSpecs.length === 0) return null;

    const computeUsage = (specs: HubSpec[]) => {
      const usedInHub = new Int32Array(256);
      const bgs = new Set(specs.map((s) => s.bg));
      for (const hs of specs) {
        usedInHub[hs.bg]++;
        if (hs.pos) for (let k = 1; k < hs.pos.length; k++) usedInHub[hs.pos[k]]++;
        if (hs.neg) for (let k = 1; k < hs.neg.length; k++) usedInHub[hs.neg[k]]++;
      }
      let needShadows = 0;
      const keepInSmooth = new Uint8Array(256);
      for (let v = 0; v < 256; v++) {
        if (usedInHub[v] === 0) continue;
        if (bgs.has(v)) {
          if (usedInHub[v] > 1) return { ok: false, keepInSmooth };
        } else if (isSmooth[v] && smoothW[v] >= 350) {
          keepInSmooth[v] = 1;
          needShadows += usedInHub[v];
        } else {
          needShadows += (usedInHub[v] - 1);
        }
      }
      return { ok: needShadows <= freeSlots, keepInSmooth };
    };

    let usage = computeUsage(hubSpecs);
    while (!usage.ok && hubSpecs.length > 0) {
      let dropped = false;
      for (let i = hubSpecs.length - 1; i >= 0; i--) {
        if (hubSpecs[i].neg && hubSpecs[i].pos) {
          hubSpecs[i].neg = null;
          dropped = true;
          break;
        }
      }
      if (!dropped) hubSpecs.pop();
      if (hubSpecs.length === 0) return null;
      usage = computeUsage(hubSpecs);
    }
    if (!usage.ok) return null;

    const { keepInSmooth } = usage;
    const plte: number[] = [];
    const prim = new Int16Array(256).fill(-1);
    const hubSlots: { bg: number; bgSlot: number; posSlots: { v: number; slot: number }[]; negSlots: { v: number; slot: number }[] }[] = [];

    const emitSlot = (v: number, isPrim = false): number => {
      const s = plte.length;
      plte.push(v);
      if (isPrim || prim[v] < 0) prim[v] = s;
      return s;
    };

    const movedDirect = new Uint8Array(256);
    const hubByBg = new Map<number, HubSpec>();
    for (const hs of hubSpecs) {
      hubByBg.set(hs.bg, hs);
      if (!preserveBgSmooth) movedDirect[hs.bg] = 1;
      if (hs.pos) for (let k = 1; k < hs.pos.length; k++) if (!keepInSmooth[hs.pos[k]]) movedDirect[hs.pos[k]] = 1;
      if (hs.neg) for (let k = 1; k < hs.neg.length; k++) if (!keepInSmooth[hs.neg[k]]) movedDirect[hs.neg[k]] = 1;
    }

    if (preserveBgSmooth) {
      for (let v = 0; v < 256; v++) {
        if (hist[v] === 0) continue;
        const hs = hubByBg.get(v);
        if (hs) {
          const posSlots: { v: number; slot: number }[] = [];
          const negSlots: { v: number; slot: number }[] = [];
          if (hs.neg) {
            for (let k = hs.neg.length - 1; k >= 1; k--) {
              negSlots.push({ v: hs.neg[k], slot: emitSlot(hs.neg[k], !keepInSmooth[hs.neg[k]]) });
            }
          }
          const bgSlot = emitSlot(hs.bg, true);
          if (hs.pos) {
            for (let k = 1; k < hs.pos.length; k++) {
              posSlots.push({ v: hs.pos[k], slot: emitSlot(hs.pos[k], !keepInSmooth[hs.pos[k]]) });
            }
          }
          hubSlots.push({ bg: hs.bg, bgSlot, posSlots, negSlots });
        } else if (!movedDirect[v]) {
          emitSlot(v, true);
        }
      }
    } else {
      for (const hs of hubSpecs) {
        const posSlots: { v: number; slot: number }[] = [];
        const negSlots: { v: number; slot: number }[] = [];
        if (hs.neg) {
          for (let k = hs.neg.length - 1; k >= 1; k--) {
            negSlots.push({ v: hs.neg[k], slot: emitSlot(hs.neg[k], false) });
          }
        }
        const bgSlot = emitSlot(hs.bg, true);
        if (hs.pos) {
          for (let k = 1; k < hs.pos.length; k++) {
            posSlots.push({ v: hs.pos[k], slot: emitSlot(hs.pos[k], false) });
          }
        }
        hubSlots.push({ bg: hs.bg, bgSlot, posSlots, negSlots });
      }
      for (let v = 0; v < 256; v++) {
        if (hist[v] === 0) continue;
        if (!movedDirect[v]) emitSlot(v, true);
      }
    }

    if (plte.length > 256) return null;
    const plteKey = plte.join(',');
    if (seenPlteKey.has(plteKey)) return null;
    seenPlteKey.add(plteKey);

    const slotsOf: number[][] = Array.from({ length: 256 }, () => []);
    for (let s = 0; s < plte.length; s++) slotsOf[plte[s]].push(s);
    const isDuplicated = new Uint8Array(256);
    for (let v = 0; v < 256; v++) if (slotsOf[v].length > 1) isDuplicated[v] = 1;

    const hubMap = hubSlots.map((hs) => {
      const m = new Int16Array(256).fill(-1);
      m[hs.bg] = hs.bgSlot;
      for (const e of hs.posSlots) m[e.v] = e.slot;
      for (const e of hs.negSlots) m[e.v] = e.slot;
      return m;
    });

    const owner = new Int8Array(n).fill(-1);
    const uniqueOwnerOf = new Int8Array(256).fill(-1);
    for (let k = 0; k < hubSlots.length; k++) {
      uniqueOwnerOf[hubSlots[k].bg] = k;
      for (const e of [...hubSlots[k].posSlots, ...hubSlots[k].negSlots]) {
        if (!isDuplicated[e.v]) uniqueOwnerOf[e.v] = k;
      }
    }
    for (let i = 0; i < n; i++) {
      const uo = uniqueOwnerOf[g[i]];
      if (uo >= 0) owner[i] = uo;
    }

    for (let pass = 0; pass < 5; pass++) {
      const nxt = owner.slice();
      for (let y = 0; y < height; y++) {
        const ro = y * width;
        for (let x = 0; x < width; x++) {
          const i = ro + x;
          if (nxt[i] >= 0) continue;
          const v = g[i];
          if (!isDuplicated[v]) continue;
          if (keepInSmooth[v]) {
            let smNbr = 0;
            if (x > 0) { const d = Math.abs(g[i - 1] - v); if (d === 1 || d === 2) smNbr++; }
            if (x + 1 < width) { const d = Math.abs(g[i + 1] - v); if (d === 1 || d === 2) smNbr++; }
            if (y > 0) { const d = Math.abs(g[i - width] - v); if (d === 1 || d === 2) smNbr++; }
            if (y + 1 < height) { const d = Math.abs(g[i + width] - v); if (d === 1 || d === 2) smNbr++; }
            if (smNbr >= 2) continue;
          }
          let chosen = -1;
          if (x > 0 && owner[i - 1] >= 0 && hubMap[owner[i - 1]][v] >= 0) chosen = owner[i - 1];
          else if (y > 0 && owner[i - width] >= 0 && hubMap[owner[i - width]][v] >= 0) chosen = owner[i - width];
          else if (x + 1 < width && owner[i + 1] >= 0 && hubMap[owner[i + 1]][v] >= 0) chosen = owner[i + 1];
          else if (y + 1 < height && owner[i + width] >= 0 && hubMap[owner[i + width]][v] >= 0) chosen = owner[i + width];
          if (chosen >= 0) nxt[i] = chosen;
        }
      }
      owner.set(nxt);
    }

    const samples = new Uint8Array(n);
    for (let i = 0; i < n; i++) {
      const v = g[i];
      const o = owner[i];
      samples[i] = (o >= 0 && hubMap[o][v] >= 0) ? hubMap[o][v] : prim[v];
    }

    // 2-pass 2D ICM refinement strictly on duplicated non-hub pixels
    for (let pass = 0; pass < 2; pass++) {
      for (let y = 0; y < height; y++) {
        const ro = y * width;
        for (let x = 0; x < width; x++) {
          const i = ro + x;
          const v = g[i];
          if (!isDuplicated[v]) continue;
          const cands = slotsOf[v];
          let bestS = samples[i];
          let bestCost = 1e9;
          const hasL = x > 0;
          const hasR = x + 1 < width;
          const hasU = y > 0;
          const hasD = y + 1 < height;
          const sL = hasL ? samples[i - 1] : 0;
          const sR = hasR ? samples[i + 1] : 0;
          const sU = hasU ? samples[i - width] : 0;
          const sD = hasD ? samples[i + width] : 0;
          for (let ci = 0; ci < cands.length; ci++) {
            const s = cands[ci];
            let cost = 0;
            if (hasL) cost += Math.min(Math.abs(s - sL), 12) * 3;
            if (hasU) cost += Math.min(Math.abs(s - sU), 12) * 3;
            if (hasR) cost += Math.min(Math.abs(s - sR), 12) * 2;
            if (hasD) cost += Math.min(Math.abs(s - sD), 12) * 2;
            if (cost < bestCost) { bestCost = cost; bestS = s; }
          }
          samples[i] = bestS;
        }
      }
    }

    // Fail-closed lossless pixel invariant check
    for (let i = 0; i < n; i++) {
      if (plte[samples[i]] !== g[i]) return null;
    }

    const plteBytes = new Uint8Array(plte.length * 3);
    for (let i = 0; i < plte.length; i++) {
      plteBytes[i * 3] = plte[i];
      plteBytes[i * 3 + 1] = plte[i];
      plteBytes[i * 3 + 2] = plte[i];
    }

    return {
      id: nextIdRef.id++,
      colourType: 3,
      bpp: 1,
      samples,
      plte: plteBytes,
      trns: null,
      modes: [0, 1, 2, 4],
      shadowMeta: { prim, g },
    };
  };

  const results: FormSpec[] = [];
  const pushValid = (f: FormSpec | null) => { if (f) results.push(f); };

  // Candidate 1 & 2: Single top hub inserted smoothly into ascending greyscale (single-ramp + dual-ramp)
  const h0 = selectedHubs[0];
  const r0 = h0.r1 ? h0.r1.pts : (h0.crispNoR2 ? h0.crispNoR2.pts : null);
  if (r0) {
    const wAbove = h0.bg < 255 ? W[h0.bg * 256 + (h0.bg + 1)] : 0;
    const wBelow = h0.bg > 0 ? W[h0.bg * 256 + (h0.bg - 1)] : 0;
    const spec: HubSpec = wAbove <= wBelow
      ? { bg: h0.bg, pos: r0, neg: null }
      : { bg: h0.bg, pos: null, neg: r0 };
    pushValid(buildFromHubSpecs([spec], true));
  }
  if (h0.r1 && (h0.r2 || h0.crispNoR2)) {
    const negPts = h0.r2 ? h0.r2.pts : h0.crispNoR2!.pts;
    pushValid(buildFromHubSpecs([{ bg: h0.bg, pos: h0.r1.pts, neg: negPts }], true));
  }

  // Candidate 3 & 4: Multi-Hub Sign-Aligned Dual-Ramp (grouped front + preserve-smooth)
  const h0PosFg = h0.r1 ? h0.r1.fg : (h0.crispNoR2 ? h0.crispNoR2.pts[1] : -1);
  const h0NegFg = h0.r2 ? h0.r2.fg : (h0.crispNoR2 ? h0.crispNoR2.pts[1] : -1);
  const multiSpecs: HubSpec[] = selectedHubs.map((h, idx) => {
    if (h.r1) {
      let pos = h.r1.pts;
      let neg = h.r2 ? h.r2.pts : (h.crispNoR2 ? h.crispNoR2.pts : null);
      if (idx > 0 && neg) {
        const pFg = pos[pos.length - 1];
        const nFg = neg[neg.length - 1];
        const swapScore =
          (Math.abs(nFg - h0PosFg) <= 8 ? 2 : 0) +
          (h0NegFg >= 0 && Math.abs(pFg - h0NegFg) <= 8 ? 2 : 0) -
          (Math.abs(pFg - h0PosFg) <= 8 ? 2 : 0) -
          (h0NegFg >= 0 && Math.abs(nFg - h0NegFg) <= 8 ? 2 : 0);
        if (swapScore > 0) {
          const tmp = pos;
          pos = neg;
          neg = tmp;
        }
      }
      return { bg: h.bg, pos, neg };
    }
    return { bg: h.bg, pos: h.crispNoR2!.pts, neg: null };
  });
  pushValid(buildFromHubSpecs(multiSpecs, false));
  pushValid(buildFromHubSpecs(multiSpecs, true));

  return results;
}

function buildForms(rgba: Uint8Array, width: number, height: number): FormSpec[] {
  const n = width * height;
  const u32 = new Uint32Array(rgba.buffer, rgba.byteOffset, n);
  let opaque = true;
  let grey = true;
  const map = new Map<number, number>();
  const cols: { r: number; g: number; b: number; a: number; word: number; count: number }[] = [];
  let over256 = false;

  for (let i = 0; i < n; i++) {
    const d = i * 4;
    const r = rgba[d], g = rgba[d + 1], b = rgba[d + 2], a = rgba[d + 3];
    if (a !== 255) opaque = false;
    if (r !== g || r !== b) grey = false;
    if (!over256) {
      const w = u32[i];
      const idx = map.get(w);
      if (idx === undefined) {
        if (cols.length === 256) over256 = true;
        else {
          map.set(w, cols.length);
          cols.push({ r, g, b, a, word: w, count: 1 });
        }
      } else {
        cols[idx].count++;
      }
    }
  }

  const forms: FormSpec[] = [];
  const nextIdRef = { id: 0 };

  if (!over256 && cols.length > 0 && !(grey && opaque)) {
    const origIdx = new Uint8Array(n);
    for (let i = 0; i < n; i++) origIdx[i] = map.get(u32[i])!;

    const makePalForm = (order: number[], modes: number[]): FormSpec => {
      const inv = new Uint8Array(cols.length);
      const plte = new Uint8Array(cols.length * 3);
      let trnsLen = 0;
      for (let p = 0; p < order.length; p++) {
        const c = cols[order[p]];
        inv[order[p]] = p;
        plte[p * 3] = c.r;
        plte[p * 3 + 1] = c.g;
        plte[p * 3 + 2] = c.b;
        if (c.a !== 255) trnsLen = p + 1;
      }
      const trns = trnsLen === 0 ? null : Uint8Array.from({ length: trnsLen }, (_, p) => cols[order[p]].a);
      const samples = new Uint8Array(n);
      for (let i = 0; i < n; i++) samples[i] = inv[origIdx[i]];
      return { id: nextIdRef.id++, colourType: 3, bpp: 1, samples, plte, trns, modes, shadowMeta: null };
    };

    const freqOrder = Array.from({ length: cols.length }, (_, i) => i).sort((ia, ib) => {
      const x = cols[ia], y = cols[ib];
      const tx = x.a === 255 ? 1 : 0, ty = y.a === 255 ? 1 : 0;
      if (tx !== ty) return tx - ty;
      if (tx === 0 && x.a !== y.a) return x.a - y.a;
      return y.count - x.count || x.word - y.word;
    });
    forms.push(makePalForm(freqOrder, [0, 1, 2]));

    const lumOrder = Array.from({ length: cols.length }, (_, i) => i).sort((ia, ib) => {
      const x = cols[ia], y = cols[ib];
      const tx = x.a === 255 ? 1 : 0, ty = y.a === 255 ? 1 : 0;
      if (tx !== ty) return tx - ty;
      if (tx === 0 && x.a !== y.a) return x.a - y.a;
      const lx = 299 * x.r + 587 * x.g + 114 * x.b;
      const ly = 299 * y.r + 587 * y.g + 114 * y.b;
      return lx - ly || x.word - y.word;
    });
    forms.push(makePalForm(lumOrder, [0, 1, 2, 4]));

    const wWork = new Uint8Array(wasm.memory.buffer, wasm.get_work_ptr(), n);
    wWork.set(origIdx);
    const wIn = new Uint8Array(wasm.memory.buffer, wasm.get_in_ptr(), cols.length * 4);
    for (let i = 0; i < cols.length; i++) {
      wIn[i * 4] = cols[i].r;
      wIn[i * 4 + 1] = cols[i].g;
      wIn[i * 4 + 2] = cols[i].b;
      wIn[i * 4 + 3] = cols[i].a;
    }
    wasm.compute_tsp_palette_order(width, height, cols.length);
    const wOut = new Uint8Array(wasm.memory.buffer, wasm.get_out_ptr(), cols.length);
    const tspOrder = Array.from(wOut);
    forms.push(makePalForm(tspOrder, [0, 1, 2, 4]));
  }

  let tKey = -1;
  if (!opaque) {
    let ok = true;
    for (let d = 0; d < rgba.length; d += 4) {
      const a = rgba[d + 3];
      if (a === 255) continue;
      if (a !== 0) { ok = false; break; }
      const v = grey ? rgba[d] : ((rgba[d] << 16) | (rgba[d + 1] << 8) | rgba[d + 2]);
      if (tKey === -1) tKey = v;
      else if (tKey !== v) { ok = false; break; }
    }
    if (ok && tKey !== -1) {
      for (let d = 0; d < rgba.length; d += 4) {
        if (rgba[d + 3] !== 255) continue;
        const v = grey ? rgba[d] : ((rgba[d] << 16) | (rgba[d + 1] << 8) | rgba[d + 2]);
        if (v === tKey) { ok = false; break; }
      }
    }
    if (!ok) tKey = -1;
  }

  if (grey) {
    if (opaque || tKey !== -1) {
      const samples = new Uint8Array(n);
      for (let i = 0; i < n; i++) samples[i] = rgba[i * 4];
      const trns = tKey !== -1 ? Uint8Array.of(0, tKey) : null;
      forms.push({ id: nextIdRef.id++, colourType: 0, bpp: 1, samples, plte: null, trns, modes: [0, 1, 2, 4], shadowMeta: null });
      if (opaque && !over256) {
        const shadowForms = buildGreyShadowPlteForms(samples, width, height, nextIdRef);
        for (const sf of shadowForms) forms.push(sf);
      }
    } else {
      const samples = new Uint8Array(n * 2);
      for (let i = 0; i < n; i++) {
        samples[i * 2] = rgba[i * 4];
        samples[i * 2 + 1] = rgba[i * 4 + 3];
      }
      forms.push({ id: nextIdRef.id++, colourType: 4, bpp: 2, samples, plte: null, trns: null, modes: [0, 1, 2, 4], shadowMeta: null });
    }
  } else if (over256) {
    if (opaque || tKey !== -1) {
      const samples = new Uint8Array(n * 3);
      for (let i = 0, s = 0, d = 0; i < n; i++, s += 3, d += 4) {
        samples[s] = rgba[d];
        samples[s + 1] = rgba[d + 1];
        samples[s + 2] = rgba[d + 2];
      }
      const trns = tKey !== -1 ? Uint8Array.of(0, (tKey >>> 16) & 0xff, 0, (tKey >>> 8) & 0xff, 0, tKey & 0xff) : null;
      forms.push({ id: nextIdRef.id++, colourType: 2, bpp: 3, samples, plte: null, trns, modes: [0, 1, 2, 4], shadowMeta: null });
    } else {
      forms.push({ id: nextIdRef.id++, colourType: 6, bpp: 4, samples: rgba, plte: null, trns: null, modes: [0, 1, 2, 4], shadowMeta: null });
    }
  }

  return forms;
}

function filterRowInto(ft: number, cur: Uint8Array, prev: Uint8Array | null, bpp: number, out: Uint8Array): void {
  const n = cur.length;
  if (ft === 0) {
    out.set(cur);
  } else if (ft === 1) {
    for (let i = 0; i < n; i++) out[i] = (cur[i] - (i >= bpp ? cur[i - bpp] : 0)) & 0xff;
  } else if (ft === 2) {
    if (prev === null) out.set(cur);
    else for (let i = 0; i < n; i++) out[i] = (cur[i] - prev[i]) & 0xff;
  } else if (ft === 3) {
    for (let i = 0; i < n; i++) {
      const a = i >= bpp ? cur[i - bpp] : 0;
      const b = prev === null ? 0 : prev[i];
      out[i] = (cur[i] - ((a + b) >> 1)) & 0xff;
    }
  } else {
    for (let i = 0; i < n; i++) {
      const a = i >= bpp ? cur[i - bpp] : 0;
      const b = prev === null ? 0 : prev[i];
      const c = prev !== null && i >= bpp ? prev[i - bpp] : 0;
      out[i] = (cur[i] - paeth(a, b, c)) & 0xff;
    }
  }
}

// Reverts Filter-0 rows of a Shadow-PLTE form to primary greyscale indices and re-filters all rows
// so subsequent row predictors (Up/Average/Paeth) remain 100% lossless!
function applyShadowF0Revert(form: FormSpec, rawIn: Uint8Array, width: number, height: number): Uint8Array | null {
  const sm = form.shadowMeta;
  if (!sm) return null;
  const rb = width + 1;
  let anyF0 = false;
  for (let y = 0; y < height; y++) {
    if (rawIn[y * rb] === 0) { anyF0 = true; break; }
  }
  if (!anyF0) return null;
  const adj = form.samples.slice();
  const { prim, g } = sm;
  for (let y = 0; y < height; y++) {
    if (rawIn[y * rb] === 0) {
      const ro = y * width;
      for (let x = 0; x < width; x++) adj[ro + x] = prim[g[ro + x]];
    }
  }
  const out = new Uint8Array(height * rb);
  for (let y = 0; y < height; y++) {
    const ft = rawIn[y * rb];
    out[y * rb] = ft;
    filterRowInto(
      ft,
      adj.subarray(y * width, (y + 1) * width),
      y > 0 ? adj.subarray((y - 1) * width, y * width) : null,
      1,
      out.subarray(y * rb + 1, (y + 1) * rb),
    );
  }
  return out;
}

function coarseBandPass(samples: Uint8Array, rawIn: Uint8Array, width: number, height: number, bpp: number, useFiltered: boolean, _effortScale: number): Uint8Array {
  const raw = rawIn.slice();
  const stride = width * bpp;
  const rb = stride + 1;
  const bands = [60, 20];
  const lvl = bpp === 3 ? 4 : 3;
  const strategy = useFiltered ? constants.Z_FILTERED : constants.Z_DEFAULT_STRATEGY;
  const dictCap = bpp === 3 ? 24576 : 32768;
  for (const bandH of bands) {
    const ctxB = bandH >= 20 ? 12 : 6;
    const ctxA = bandH >= 20 ? 6 : 3;
    for (let y0 = 0; y0 < height; y0 += bandH) {
      const y1 = Math.min(height, y0 + bandH);
      const saved = raw.slice(y0 * rb, y1 * rb);
      const w0 = Math.max(0, y0 - ctxB) * rb;
      const w1 = Math.min(height, y1 + ctxA) * rb;
      const dict = raw.subarray(Math.max(0, w0 - dictCap), w0);
      const slice = raw.subarray(w0, w1);
      const opts = dict.length > 0 ? { level: lvl, memLevel: 8, strategy, dictionary: dict } : { level: lvl, memLevel: 8, strategy };
      let bestLen = deflateSync(slice, opts).length;
      let bestT = -1;
      for (let t = 0; t < 5; t++) {
        let same = true;
        for (let y = y0; y < y1; y++) { if (saved[(y - y0) * rb] !== t) { same = false; break; } }
        if (same) continue;
        for (let y = y0; y < y1; y++) {
          raw[y * rb] = t;
          filterRowInto(t, samples.subarray(y * stride, (y + 1) * stride), y === 0 ? null : samples.subarray((y - 1) * stride, y * stride), bpp, raw.subarray(y * rb + 1, (y + 1) * rb));
        }
        const len = deflateSync(slice, opts).length;
        if (len < bestLen) { bestLen = len; bestT = t; }
      }
      if (bestT >= 0) {
        for (let y = y0; y < y1; y++) {
          raw[y * rb] = bestT;
          filterRowInto(bestT, samples.subarray(y * stride, (y + 1) * stride), y === 0 ? null : samples.subarray((y - 1) * stride, y * stride), bpp, raw.subarray(y * rb + 1, (y + 1) * rb));
        }
      } else {
        raw.set(saved, y0 * rb);
      }
    }
  }
  return raw;
}

function pngOverheadBytes(form: FormSpec): number {
  return 8 + 25 + 12 + 12 + (form.plte ? 12 + form.plte.length : 0) + (form.trns ? 12 + form.trns.length : 0);
}

function compressOptimalPng(rgba: Uint8Array, width: number, height: number, cumRef: { raw: number; work: number }): Uint8Array {
  const forms = buildForms(rgba, width, height);

  interface ScreenedCand {
    form: FormSpec;
    mode: number;
    raw: Uint8Array;
    estTotal: number;
  }

  const screened: ScreenedCand[] = [];

  for (const form of forms) {
    const overhead = pngOverheadBytes(form);
    const wWork = new Uint8Array(wasm.memory.buffer, wasm.get_work_ptr(), form.samples.length);
    wWork.set(form.samples);

    for (const mode of form.modes) {
      const rawLen = wasm.filter_samples_mode(width, height, form.bpp, mode);
      const rawCopy = new Uint8Array(wasm.memory.buffer, wasm.get_out_ptr(), rawLen).slice();
      const estIdat = deflateSync(rawCopy, { level: 3, memLevel: 8 }).byteLength;
      screened.push({ form, mode, raw: rawCopy, estTotal: overhead + estIdat });
    }
  }

  screened.sort((a, b) => a.estTotal - b.estTotal);

  // Run adaptive mode 7 ONLY on top 2 distinct forms (primary winner + best alternate colourType/Shadow-PLTE)
  const m7Forms: FormSpec[] = [screened[0].form];
  const altFormCand = screened.find(
    (s) => s.form.id !== m7Forms[0].id && (s.form.colourType !== m7Forms[0].colourType || (s.form.shadowMeta !== null) !== (m7Forms[0].shadowMeta !== null)),
  );
  if (altFormCand) m7Forms.push(altFormCand.form);
  for (const form of m7Forms) {
    const overhead = pngOverheadBytes(form);
    const wWork = new Uint8Array(wasm.memory.buffer, wasm.get_work_ptr(), form.samples.length);
    wWork.set(form.samples);
    const rawLen = wasm.filter_samples_mode(width, height, form.bpp, 7);
    const rawCopy = new Uint8Array(wasm.memory.buffer, wasm.get_out_ptr(), rawLen).slice();
    const estIdat = deflateSync(rawCopy, { level: 3, memLevel: 8 }).byteLength;
    screened.push({ form, mode: 7, raw: rawCopy, estTotal: overhead + estIdat });
  }

  screened.sort((a, b) => a.estTotal - b.estTotal);

  const preFinalists: ScreenedCand[] = [];
  const addPre = (c: ScreenedCand | undefined) => {
    if (c && !preFinalists.includes(c)) preFinalists.push(c);
  };
  for (let i = 0; i < Math.min(2, screened.length); i++) addPre(screened[i]);
  addPre(screened.find((s) => s.mode === 0));
  addPre(screened.find((s) => s.mode === 7));
  const topCt = preFinalists[0].form.colourType;
  addPre(screened.find((s) => s.form.colourType !== topCt));
  addPre(screened.find((s) => s.form.shadowMeta !== null));

  interface RankedCand {
    form: FormSpec;
    tag: string;
    raw: Uint8Array;
    scoreBytes: number;
    useFiltered: boolean;
  }

  const ranked: RankedCand[] = [];
  const evalFast = (form: FormSpec, tag: string, raw: Uint8Array): RankedCand => {
    const overhead = pngOverheadBytes(form);
    const zDef = deflateSync(raw, { level: 5, memLevel: 8, strategy: constants.Z_DEFAULT_STRATEGY });
    let bestLen = zDef.byteLength;
    let useFiltered = false;
    if (form.bpp >= 3 && zDef.byteLength >= 70000) {
      const zFilt = deflateSync(raw, { level: 5, memLevel: 8, strategy: constants.Z_FILTERED });
      if (zFilt.byteLength < zDef.byteLength * 0.992) {
        bestLen = zFilt.byteLength;
        useFiltered = true;
      }
    }
    const cand = { form, tag, raw, scoreBytes: overhead + bestLen, useFiltered };
    ranked.push(cand);
    return cand;
  };

  for (const pf of preFinalists) {
    evalFast(pf.form, `f${pf.form.id}_m${pf.mode}`, pf.raw);
  }

  ranked.sort((a, b) => a.scoreBytes - b.scoreBytes);
  const topSeed = ranked[0];
  const imgWork = topSeed.raw.length + topSeed.scoreBytes * 16;
  const projectedRaw = cumRef.raw + topSeed.raw.length;
  const projectedWork = cumRef.work + imgWork;
  let effortScale = (projectedRaw > 19_000_000 || projectedWork > 31_500_000)
    ? 2
    : (projectedRaw > 16_800_000 || projectedWork > 26_500_000)
      ? 1
      : 0;
  // High-entropy mega-images (> 200KB compressed) get capped at effortScale >= 1 so dense noisy blind sets stay well below 60s!
  if (topSeed.scoreBytes > 200_000 && effortScale < 1) {
    effortScale = 1;
  }

  const refinedPool: RankedCand[] = [topSeed];

  const refineCandidate = (seed: RankedCand, allowDual: boolean) => {
    const form = seed.form;
    const bpp = form.bpp;
    const isTinyPal = form.colourType === 3 && form.shadowMeta === null && seed.scoreBytes < 20000;

    // Path A: Native WASM Dual-Model (min(LZ77, Basin-1 LitRLE)) multi-scale band optimizer
    let dualBest: RankedCand | null = null;
    if (allowDual) {
      new Uint8Array(wasm.memory.buffer, wasm.get_work_ptr(), form.samples.length).set(form.samples);
      new Uint8Array(wasm.memory.buffer, wasm.get_in_ptr(), seed.raw.length).set(seed.raw);
      const dLen = wasm.optimize_band_filters_dual(width, height, bpp, effortScale);
      const dRaw = new Uint8Array(wasm.memory.buffer, wasm.get_out_ptr(), dLen).slice();
      dualBest = evalFast(form, `${seed.tag}_dual`, dRaw);
      refinedPool.push(dualBest);

      const dRev = applyShadowF0Revert(form, dRaw, width, height);
      if (dRev) {
        const dRevCand = evalFast(form, `${seed.tag}_dual_f0r`, dRev);
        refinedPool.push(dRevCand);
        if (dRevCand.scoreBytes < dualBest.scoreBytes) dualBest = dRevCand;
      }
    }

    // Path B: Zlib context coarseBandPass + WASM polish_raw_filters (skipped on effortScale >= 2, mega-photos, or tiny palettes)
    if (!isTinyPal && effortScale < 2 && seed.scoreBytes <= 200_000) {
      let cbBest = seed;
      // Skip redundant Zlib coarseBandPass if dual already slashed > 1.5% off seed
      if (!dualBest || dualBest.scoreBytes >= seed.scoreBytes * 0.985) {
        const cbRaw = coarseBandPass(form.samples, seed.raw, width, height, bpp, seed.useFiltered, effortScale);
        cbBest = evalFast(form, `${seed.tag}_cb`, cbRaw);
        refinedPool.push(cbBest);

        const cbRev = applyShadowF0Revert(form, cbRaw, width, height);
        if (cbRev) {
          const cbRevCand = evalFast(form, `${seed.tag}_cb_f0r`, cbRev);
          refinedPool.push(cbRevCand);
          if (cbRevCand.scoreBytes < cbBest.scoreBytes) cbBest = cbRevCand;
        }
      }

      let fineSeed = cbBest.scoreBytes < seed.scoreBytes ? cbBest : seed;
      if (dualBest && dualBest.scoreBytes < fineSeed.scoreBytes) fineSeed = dualBest;
      new Uint8Array(wasm.memory.buffer, wasm.get_work_ptr(), form.samples.length).set(form.samples);
      new Uint8Array(wasm.memory.buffer, wasm.get_in_ptr(), fineSeed.raw.length).set(fineSeed.raw);
      const polLen = wasm.polish_raw_filters(width, height, bpp);
      const polRaw = new Uint8Array(wasm.memory.buffer, wasm.get_out_ptr(), polLen).slice();
      const polCand = evalFast(form, `${fineSeed.tag}_pol`, polRaw);
      refinedPool.push(polCand);

      const polRev = applyShadowF0Revert(form, polRaw, width, height);
      if (polRev) refinedPool.push(evalFast(form, `${fineSeed.tag}_pol_f0r`, polRev));
    }
  };

  refineCandidate(topSeed, true);

  // If a runner-up of a distinct form (e.g. Shadow-PLTE vs Type 0) is within 2.5%, refine it too!
  const altRunner = ranked.find(
    (c) =>
      c.form.id !== topSeed.form.id &&
      (c.form.colourType !== topSeed.form.colourType || (c.form.shadowMeta !== null) !== (topSeed.form.shadowMeta !== null)) &&
      c.scoreBytes <= topSeed.scoreBytes * 1.025,
  );
  if (altRunner && effortScale < 2) {
    refinedPool.push(altRunner);
    refineCandidate(altRunner, altRunner.form.bpp === 1);
  }

  // Finalist ranking with fast zlib level-7 (+ Z_FILTERED for bpp >= 3) on top 3 distinct refined candidates!
  refinedPool.sort((a, b) => a.scoreBytes - b.scoreBytes);
  const evalQueue: RankedCand[] = [];
  const addEq = (c: RankedCand | undefined) => {
    if (c && !evalQueue.includes(c)) evalQueue.push(c);
  };
  for (let i = 0; i < Math.min(3, refinedPool.length); i++) addEq(refinedPool[i]);
  addEq(refinedPool.find((c) => c.tag.includes('_dual')));

  let winner = evalQueue[0];
  if (evalQueue.length > 1) {
    let winnerZ6 = Number.MAX_SAFE_INTEGER;
    for (const c of evalQueue) {
      const oh = pngOverheadBytes(c.form);
      let bestL = deflateSync(c.raw, { level: 6, memLevel: 8, strategy: constants.Z_DEFAULT_STRATEGY }).byteLength;
      if (c.form.bpp >= 3 && bestL >= 70000) {
        const fL = deflateSync(c.raw, { level: 6, memLevel: 8, strategy: constants.Z_FILTERED }).byteLength;
        if (fL < bestL) bestL = fL;
      }
      if (oh + bestL < winnerZ6) {
        winnerZ6 = oh + bestL;
        winner = c;
      }
    }
  }

  cumRef.raw += winner.raw.length;
  cumRef.work += winner.raw.length + winner.scoreBytes * 16;

  const wIn = new Uint8Array(wasm.memory.buffer, wasm.get_in_ptr(), winner.raw.length);
  wIn.set(winner.raw);
  const zopLen = wasm.zopfli_compress_raw(winner.raw.length, winner.form.bpp, width * winner.form.bpp + 1, effortScale);
  let bestIdat: Uint8Array | null = null;
  if (zopLen > 0) {
    const candIdat = new Uint8Array(wasm.memory.buffer, wasm.get_out_ptr(), zopLen).slice();
    try {
      const inflated = inflateSync(candIdat);
      if (inflated.byteLength === winner.raw.byteLength && Buffer.compare(inflated, winner.raw) === 0) {
        bestIdat = candIdat;
      }
    } catch {
      bestIdat = null;
    }
  }
  if (bestIdat === null || winner.useFiltered) {
    const z9Def = new Uint8Array(deflateSync(winner.raw, { level: 9, memLevel: 8, strategy: constants.Z_DEFAULT_STRATEGY }));
    if (bestIdat === null || z9Def.byteLength < bestIdat.byteLength) bestIdat = z9Def;
    const z9Filt = new Uint8Array(deflateSync(winner.raw, { level: 9, memLevel: 8, strategy: constants.Z_FILTERED }));
    if (z9Filt.byteLength < bestIdat.byteLength) bestIdat = z9Filt;
  }
  return buildPng(width, height, winner.form.colourType, winner.form.plte, winner.form.trns, bestIdat);
}

const inputDir = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const outputDir = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
const cumRef = { raw: 0, work: 0 };

for (const id of readdirSync(inputDir).sort()) {
  const src = new Uint8Array(readFileSync(join(inputDir, id, 'image.png')));
  const { width, height, rgba } = decodePng(src);
  const outPng = compressOptimalPng(rgba, width, height, cumRef);
  const dstDir = join(outputDir, id);
  mkdirSync(dstDir, { recursive: true, mode: 0o755 });
  chmodSync(dstDir, 0o755);
  const dstFile = join(dstDir, 'image.png');
  writeFileSync(dstFile, outPng, { mode: 0o644 });
  chmodSync(dstFile, 0o644);
}
