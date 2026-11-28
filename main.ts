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
  polish_raw_filters: (width: number, height: number, bpp: number) => number;
  zopfli_compress_raw: (rawLen: number, bpp: number, stridePlus1: number, effortScale: number) => number;
};

interface FormSpec {
  id: number;
  colourType: number;
  bpp: number;
  samples: Uint8Array;
  plte: Uint8Array | null;
  trns: Uint8Array | null;
  modes: number[];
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
  let nextId = 0;

  if (!over256 && cols.length > 0) {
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
      return { id: nextId++, colourType: 3, bpp: 1, samples, plte, trns, modes };
    };

    const freqOrder = Array.from({ length: cols.length }, (_, i) => i).sort((ia, ib) => {
      const x = cols[ia], y = cols[ib];
      const tx = x.a === 255 ? 1 : 0, ty = y.a === 255 ? 1 : 0;
      if (tx !== ty) return tx - ty;
      if (tx === 0 && x.a !== y.a) return x.a - y.a;
      return y.count - x.count || x.word - y.word;
    });
    forms.push(makePalForm(freqOrder, [0, 1, 2, 7]));

    const lumOrder = Array.from({ length: cols.length }, (_, i) => i).sort((ia, ib) => {
      const x = cols[ia], y = cols[ib];
      const tx = x.a === 255 ? 1 : 0, ty = y.a === 255 ? 1 : 0;
      if (tx !== ty) return tx - ty;
      if (tx === 0 && x.a !== y.a) return x.a - y.a;
      const lx = 299 * x.r + 587 * x.g + 114 * x.b;
      const ly = 299 * y.r + 587 * y.g + 114 * y.b;
      return lx - ly || x.word - y.word;
    });
    forms.push(makePalForm(lumOrder, [0, 1, 2, 4, 5, 7]));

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
    forms.push(makePalForm(tspOrder, [0, 1, 2, 4, 5, 6, 7]));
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
      forms.push({ id: nextId++, colourType: 0, bpp: 1, samples, plte: null, trns, modes: [0, 1, 2, 3, 4, 5, 6, 7] });
    } else {
      const samples = new Uint8Array(n * 2);
      for (let i = 0; i < n; i++) {
        samples[i * 2] = rgba[i * 4];
        samples[i * 2 + 1] = rgba[i * 4 + 3];
      }
      forms.push({ id: nextId++, colourType: 4, bpp: 2, samples, plte: null, trns: null, modes: [0, 1, 2, 3, 4, 5, 6, 7] });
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
      forms.push({ id: nextId++, colourType: 2, bpp: 3, samples, plte: null, trns, modes: [0, 1, 2, 3, 4, 5, 6, 7] });
    } else {
      forms.push({ id: nextId++, colourType: 6, bpp: 4, samples: rgba, plte: null, trns: null, modes: [0, 1, 2, 3, 4, 5, 6, 7] });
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

function coarseBandPass(samples: Uint8Array, rawIn: Uint8Array, width: number, height: number, bpp: number, useFiltered: boolean, effortScale: number): Uint8Array {
  const raw = rawIn.slice();
  const stride = width * bpp;
  const rb = stride + 1;
  const bands = (bpp === 3 && effortScale === 0) ? [60, 20, 4] : [60, 20];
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

function compressOptimalPng(rgba: Uint8Array, width: number, height: number, cumRawRef: { bytes: number }): Uint8Array {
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
      if (mode === 3 || mode === 5 || mode === 6) continue;
      const rawLen = wasm.filter_samples_mode(width, height, form.bpp, mode);
      const rawCopy = new Uint8Array(wasm.memory.buffer, wasm.get_out_ptr(), rawLen).slice();
      const estIdat = deflateSync(rawCopy, { level: 3, memLevel: 8 }).byteLength;
      screened.push({ form, mode, raw: rawCopy, estTotal: overhead + estIdat });
    }
  }

  screened.sort((a, b) => a.estTotal - b.estTotal);

  const preFinalists: ScreenedCand[] = [];
  for (const s of screened) {
    if (preFinalists.length < 3) {
      preFinalists.push(s);
    } else if (!preFinalists.some((x) => x.mode >= 5) && s.mode >= 5) {
      preFinalists.push(s);
      break;
    }
  }
  const m0Top = screened.find((s) => s.mode === 0);
  if (m0Top && !preFinalists.includes(m0Top)) preFinalists.push(m0Top);
  const topCt = preFinalists[0].form.colourType;
  const bestAlt = screened.find((s) => s.form.colourType !== topCt);
  if (bestAlt && !preFinalists.includes(bestAlt)) {
    preFinalists.push(bestAlt);
  }

  interface RankedCand {
    form: FormSpec;
    tag: string;
    raw: Uint8Array;
    scoreBytes: number;
    useFiltered: boolean;
  }

  const ranked: RankedCand[] = [];
  const evalFast = (form: FormSpec, tag: string, raw: Uint8Array) => {
    const overhead = pngOverheadBytes(form);
    const zDef = deflateSync(raw, { level: 6, memLevel: 8, strategy: constants.Z_DEFAULT_STRATEGY });
    let bestLen = zDef.byteLength;
    let useFiltered = false;
    if (form.bpp === 3) {
      const zFilt = deflateSync(raw, { level: 6, memLevel: 8, strategy: constants.Z_FILTERED });
      if (zFilt.byteLength < zDef.byteLength * 0.985) {
        bestLen = zFilt.byteLength;
        useFiltered = true;
      }
    }
    ranked.push({ form, tag, raw, scoreBytes: overhead + bestLen, useFiltered });
  };

  for (const pf of preFinalists) {
    evalFast(pf.form, `f${pf.form.id}_m${pf.mode}`, pf.raw);
  }

  ranked.sort((a, b) => a.scoreBytes - b.scoreBytes);
  const topSeed = ranked[0];
  const projectedCum = cumRawRef.bytes + topSeed.raw.length;
  const effortScale = projectedCum > 22_000_000 ? 2 : projectedCum > 17_000_000 ? 1 : 0;

  if (!(topSeed.form.colourType === 3 && topSeed.scoreBytes < 20000)) {
    const coarseRaw = coarseBandPass(topSeed.form.samples, topSeed.raw, width, height, topSeed.form.bpp, topSeed.useFiltered, effortScale);
    evalFast(topSeed.form, `${topSeed.tag}_cb`, coarseRaw);
    ranked.sort((a, b) => a.scoreBytes - b.scoreBytes);
    const fineSeed = ranked[0];
    if (effortScale < 2) {
      new Uint8Array(wasm.memory.buffer, wasm.get_work_ptr(), fineSeed.form.samples.length).set(fineSeed.form.samples);
      new Uint8Array(wasm.memory.buffer, wasm.get_in_ptr(), fineSeed.raw.length).set(fineSeed.raw);
      const polLen = wasm.polish_raw_filters(width, height, fineSeed.form.bpp);
      const polRaw = new Uint8Array(wasm.memory.buffer, wasm.get_out_ptr(), polLen).slice();
      evalFast(fineSeed.form, `${fineSeed.tag}_pol`, polRaw);
    }
  }

  ranked.sort((a, b) => a.scoreBytes - b.scoreBytes);
  const winner = ranked[0];
  cumRawRef.bytes += winner.raw.length;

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
    const z9 = new Uint8Array(deflateSync(winner.raw, {
      level: 9,
      memLevel: 8,
      strategy: winner.useFiltered ? constants.Z_FILTERED : constants.Z_DEFAULT_STRATEGY,
    }));
    if (bestIdat === null || z9.byteLength < bestIdat.byteLength) {
      bestIdat = z9;
    }
  }
  return buildPng(width, height, winner.form.colourType, winner.form.plte, winner.form.trns, bestIdat);
}

const inputDir = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const outputDir = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
const cumRawRef = { bytes: 0 };

for (const id of readdirSync(inputDir).sort()) {
  const src = new Uint8Array(readFileSync(join(inputDir, id, 'image.png')));
  const { width, height, rgba } = decodePng(src);
  const outPng = compressOptimalPng(rgba, width, height, cumRawRef);
  const dstDir = join(outputDir, id);
  mkdirSync(dstDir, { recursive: true, mode: 0o755 });
  chmodSync(dstDir, 0o755);
  const dstFile = join(dstDir, 'image.png');
  writeFileSync(dstFile, outPng, { mode: 0o644 });
  chmodSync(dstFile, 0o644);
}
