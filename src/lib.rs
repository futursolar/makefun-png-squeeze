#![no_std]

#[panic_handler]
fn panic(_info: &core::panic::PanicInfo) -> ! {
    core::arch::wasm32::unreachable()
}

use core::arch::wasm32::*;

const MAX_PIXELS: usize = 1280 * 720;
const MAX_RAW: usize = 720 * (1280 * 4 + 1); // 3,687,120
const MAX_OUT: usize = 4 * 1024 * 1024;
const WINDOW_SIZE: usize = 32768;
const WINDOW_MASK: usize = WINDOW_SIZE - 1;
const MAX_MATCH: usize = 258;
const MIN_MATCH: usize = 3;

// Max single Zopfli block = 960,000 bytes (> 922,320 so all 1bpp 1280x720 images fit in 1 block if optimal!)
const MAX_BLOCK: usize = 960_000;
const MAX_SEGS_PER_POS: usize = 20;

// Zero-initialized BSS buffers (0 bytes in .wasm binary!)
static mut IN_BUF: [u8; MAX_RAW] = [0; MAX_RAW];
static mut OUT_BUF: [u8; MAX_OUT] = [0; MAX_OUT];
static mut WORK_SAMPLES: [u8; MAX_PIXELS * 4] = [0; MAX_PIXELS * 4];
static mut TRIAL_ROWS: [[u8; 1280 * 4 + 1]; 5] = [[0; 1280 * 4 + 1]; 5];

// Hash-chain tables storing `pos + 1` (0 = empty -> pure BSS!)
static mut HEAD: [u32; 65536] = [0; 65536];
static mut PREV: [u32; WINDOW_SIZE] = [0; WINDOW_SIZE];
static mut HEAD4: [u32; 65536] = [0; 65536];
static mut PREV4: [u32; WINDOW_SIZE] = [0; WINDOW_SIZE];
static mut SAME: [u16; WINDOW_SIZE] = [0; WINDOW_SIZE];
static mut SAME_BPP: [u16; WINDOW_SIZE] = [0; WINDOW_SIZE];

// Global token stream (for block splitting AND post-Zopfli block-merge optimization!)
static mut GL_LITLEN: [u16; MAX_RAW] = [0; MAX_RAW];
static mut GL_DIST: [u16; MAX_RAW] = [0; MAX_RAW];
static mut GL_POS: [u32; MAX_RAW] = [0; MAX_RAW];

// Per-block match plateau cache: for position rel in 0..blen, segments k in 0..MC_COUNT[rel]
// represent contiguous length ranges (prev_end + 1)..=MC_END[base + k] sharing minimal distance MC_DIST[base + k]
static mut MC_COUNT: [u8; MAX_BLOCK] = [0; MAX_BLOCK];
static mut MC_END: [u16; MAX_BLOCK * MAX_SEGS_PER_POS] = [0; MAX_BLOCK * MAX_SEGS_PER_POS];
static mut MC_DIST: [u16; MAX_BLOCK * MAX_SEGS_PER_POS] = [0; MAX_BLOCK * MAX_SEGS_PER_POS];

static mut DP_COST: [u64; MAX_BLOCK + 1] = [0; MAX_BLOCK + 1];
static mut DP_LEN: [u16; MAX_BLOCK + 1] = [0; MAX_BLOCK + 1];
static mut DP_DIST: [u16; MAX_BLOCK + 1] = [0; MAX_BLOCK + 1];

static mut BLK_LITLEN: [u16; MAX_BLOCK] = [0; MAX_BLOCK];
static mut BLK_DIST: [u16; MAX_BLOCK] = [0; MAX_BLOCK];
static mut BEST_BLK_LITLEN: [u16; MAX_BLOCK] = [0; MAX_BLOCK];
static mut BEST_BLK_DIST: [u16; MAX_BLOCK] = [0; MAX_BLOCK];
static mut BLOCK_SCRATCH: [u8; MAX_BLOCK + 2048] = [0; MAX_BLOCK + 2048];
static mut ADJ_MAT: [u32; 256 * 256] = [0; 256 * 256];

#[no_mangle]
pub unsafe extern "C" fn get_in_ptr() -> *mut u8 {
    &raw mut IN_BUF as *mut u8
}

#[no_mangle]
pub unsafe extern "C" fn get_work_ptr() -> *mut u8 {
    &raw mut WORK_SAMPLES as *mut u8
}

#[no_mangle]
pub unsafe extern "C" fn get_out_ptr() -> *mut u8 {
    &raw mut OUT_BUF as *mut u8
}

const LEN_SYMBOL: [u16; 259] = [
    0, 0, 0, 257, 258, 259, 260, 261, 262, 263, 264, 265, 265, 266, 266, 267, 267, 268, 268, 269,
    269, 269, 269, 270, 270, 270, 270, 271, 271, 271, 271, 272, 272, 272, 272, 273, 273, 273, 273,
    273, 273, 273, 273, 274, 274, 274, 274, 274, 274, 274, 274, 275, 275, 275, 275, 275, 275, 275,
    275, 276, 276, 276, 276, 276, 276, 276, 276, 277, 277, 277, 277, 277, 277, 277, 277, 277, 277,
    277, 277, 277, 277, 277, 277, 278, 278, 278, 278, 278, 278, 278, 278, 278, 278, 278, 278, 278,
    278, 278, 278, 279, 279, 279, 279, 279, 279, 279, 279, 279, 279, 279, 279, 279, 279, 279, 279,
    280, 280, 280, 280, 280, 280, 280, 280, 280, 280, 280, 280, 280, 280, 280, 280, 281, 281, 281,
    281, 281, 281, 281, 281, 281, 281, 281, 281, 281, 281, 281, 281, 281, 281, 281, 281, 281, 281,
    281, 281, 281, 281, 281, 281, 281, 281, 281, 281, 282, 282, 282, 282, 282, 282, 282, 282, 282,
    282, 282, 282, 282, 282, 282, 282, 282, 282, 282, 282, 282, 282, 282, 282, 282, 282, 282, 282,
    282, 282, 282, 282, 283, 283, 283, 283, 283, 283, 283, 283, 283, 283, 283, 283, 283, 283, 283,
    283, 283, 283, 283, 283, 283, 283, 283, 283, 283, 283, 283, 283, 283, 283, 283, 283, 284, 284,
    284, 284, 284, 284, 284, 284, 284, 284, 284, 284, 284, 284, 284, 284, 284, 284, 284, 284, 284,
    284, 284, 284, 284, 284, 284, 284, 284, 284, 284, 285,
];

const LEN_BASE: [u16; 29] = [
    3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31, 35, 43, 51, 59, 67, 83, 99, 115, 131,
    163, 195, 227, 258,
];

const LEN_EXTRA: [u8; 29] = [
    0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0,
];

const DIST_EXTRA: [u8; 30] = [
    0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13,
    13,
];

const CLEN_ORDER: [usize; 19] = [
    16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15,
];

#[inline(always)]
fn dist_symbol(d: usize) -> (usize, u8, u16) {
    let dm1 = d - 1;
    if dm1 < 4 {
        return (dm1, 0, 0);
    }
    let msb = 31 - (dm1 as u32).leading_zeros() as usize;
    let eb = (msb - 1) as u8;
    let sym = (msb << 1) + ((dm1 >> eb) & 1);
    let extra_val = (dm1 - ((1usize << msb) | (((sym & 1) as usize) << eb))) as u16;
    (sym, eb, extra_val)
}

#[inline(always)]
fn dist_sym_only(d: usize) -> (usize, u8) {
    let dm1 = d - 1;
    if dm1 < 4 {
        return (dm1, 0);
    }
    let msb = 31 - (dm1 as u32).leading_zeros() as usize;
    let eb = (msb - 1) as u8;
    let sym = (msb << 1) + ((dm1 >> eb) & 1);
    (sym, eb)
}

fn adler32(bytes: &[u8]) -> u32 {
    let mut a: u32 = 1;
    let mut b: u32 = 0;
    let mut i = 0usize;
    while i < bytes.len() {
        let end = core::cmp::min(bytes.len(), i + 5552);
        while i < end {
            a += bytes[i] as u32;
            b += a;
            i += 1;
        }
        a %= 65521;
        b %= 65521;
    }
    (b << 16) | a
}

#[inline(always)]
fn paeth(a: i32, b: i32, c: i32) -> u8 {
    let p = a + b - c;
    let pa = (p - a).abs();
    let pb = (p - b).abs();
    let pc = (p - c).abs();
    if pa <= pb && pa <= pc {
        a as u8
    } else if pb <= pc {
        b as u8
    } else {
        c as u8
    }
}

fn filter_row_slice(ft: u8, cur: &[u8], prev: Option<&[u8]>, bpp: usize, out: &mut [u8]) {
    let n = cur.len();
    match ft {
        0 => out[..n].copy_from_slice(cur),
        1 => {
            for i in 0..n {
                let a = if i >= bpp { cur[i - bpp] } else { 0 };
                out[i] = cur[i].wrapping_sub(a);
            }
        }
        2 => {
            if let Some(p) = prev {
                for i in 0..n {
                    out[i] = cur[i].wrapping_sub(p[i]);
                }
            } else {
                out[..n].copy_from_slice(cur);
            }
        }
        3 => {
            if let Some(p) = prev {
                for i in 0..n {
                    let a = if i >= bpp { cur[i - bpp] as u32 } else { 0 };
                    let b = p[i] as u32;
                    out[i] = cur[i].wrapping_sub(((a + b) >> 1) as u8);
                }
            } else {
                for i in 0..n {
                    let a = if i >= bpp { cur[i - bpp] >> 1 } else { 0 };
                    out[i] = cur[i].wrapping_sub(a);
                }
            }
        }
        _ => {
            if let Some(p) = prev {
                for i in 0..n {
                    let a = if i >= bpp { cur[i - bpp] as i32 } else { 0 };
                    let b = p[i] as i32;
                    let c = if i >= bpp { p[i - bpp] as i32 } else { 0 };
                    out[i] = cur[i].wrapping_sub(paeth(a, b, c));
                }
            } else {
                for i in 0..n {
                    let a = if i >= bpp { cur[i - bpp] as i32 } else { 0 };
                    out[i] = cur[i].wrapping_sub(paeth(a, 0, 0));
                }
            }
        }
    }
}

// Fast exported TSP + 2-opt palette order builder:
// Reads `n_px` u8 original indices from WORK_SAMPLES[0..n_px] and `n_cols` RGBA bytes from IN_BUF[0..n_cols*4],
// writes `n_cols` ordered indices (0..n_cols) into OUT_BUF[0..n_cols].
#[no_mangle]
pub unsafe extern "C" fn compute_tsp_palette_order(width: usize, height: usize, n_cols: usize) {
    let n_px = width * height;
    let idx_img = core::slice::from_raw_parts(&raw const WORK_SAMPLES as *const u8, n_px);
    let pal_rgba = core::slice::from_raw_parts(&raw const IN_BUF as *const u8, n_cols * 4);
    let adj = core::slice::from_raw_parts_mut(&raw mut ADJ_MAT as *mut u32, n_cols * n_cols);
    for x in adj.iter_mut() {
        *x = 0;
    }
    let mut counts = [0u32; 256];
    for y in 0..height {
        let ro = y * width;
        for x in 0..width {
            let c = idx_img[ro + x] as usize;
            counts[c] += 1;
            if x > 0 {
                let l = idx_img[ro + x - 1] as usize;
                if c != l {
                    adj[c * n_cols + l] += 2;
                    adj[l * n_cols + c] += 2;
                }
            }
            if y > 0 {
                let u = idx_img[ro - width + x] as usize;
                if c != u {
                    adj[c * n_cols + u] += 2;
                    adj[u * n_cols + c] += 2;
                }
            }
        }
    }

    let mut trans = [0usize; 256];
    let mut opaq = [0usize; 256];
    let mut n_tr = 0usize;
    let mut n_op = 0usize;
    for c in 0..n_cols {
        if pal_rgba[c * 4 + 3] < 255 {
            trans[n_tr] = c;
            n_tr += 1;
        } else {
            opaq[n_op] = c;
            n_op += 1;
        }
    }
    for i in 1..n_tr {
        let key = trans[i];
        let mut j = i;
        while j > 0
            && (pal_rgba[trans[j - 1] * 4 + 3] > pal_rgba[key * 4 + 3]
                || (pal_rgba[trans[j - 1] * 4 + 3] == pal_rgba[key * 4 + 3]
                    && counts[trans[j - 1]] < counts[key]))
        {
            trans[j] = trans[j - 1];
            j -= 1;
        }
        trans[j] = key;
    }

    let mut order = [0usize; 256];
    order[..n_tr].copy_from_slice(&trans[..n_tr]);

    if n_op > 0 {
        let mut start_c = opaq[0];
        for k in 1..n_op {
            if counts[opaq[k]] > counts[start_c] {
                start_c = opaq[k];
            }
        }
        let mut used = [false; 256];
        used[start_c] = true;
        order[n_tr] = start_c;
        for step in 1..n_op {
            let prev_c = order[n_tr + step - 1];
            let mut best_c = 0usize;
            let mut best_w = None;
            for k in 0..n_op {
                let cand = opaq[k];
                if !used[cand] {
                    let w = adj[prev_c * n_cols + cand];
                    if best_w.map_or(true, |bw| w > bw) {
                        best_w = Some(w);
                        best_c = cand;
                    }
                }
            }
            used[best_c] = true;
            order[n_tr + step] = best_c;
        }
        for _pass in 0..12 {
            let mut improved = false;
            if n_op >= 4 {
                for i in n_tr..(n_cols - 2) {
                    for j in (i + 2)..n_cols {
                        let a = order[i];
                        let b = order[i + 1];
                        let c = order[j];
                        let cur_w = adj[a * n_cols + b]
                            + if j + 1 < n_cols {
                                adj[c * n_cols + order[j + 1]]
                            } else {
                                0
                            };
                        let nxt_w = adj[a * n_cols + c]
                            + if j + 1 < n_cols {
                                adj[b * n_cols + order[j + 1]]
                            } else {
                                0
                            };
                        if nxt_w > cur_w {
                            order[i + 1..=j].reverse();
                            improved = true;
                        }
                    }
                }
            }
            if !improved {
                break;
            }
        }
    }

    let out = core::slice::from_raw_parts_mut(&raw mut OUT_BUF as *mut u8, n_cols);
    for i in 0..n_cols {
        out[i] = order[i] as u8;
    }
}

// Fast exported adaptive row filter generator into OUT_BUF[0..height*(width*bpp+1)] from WORK_SAMPLES:
// mode 0..4 = fixed filter 0..4
// mode 5 = minsum
// mode 6 = distinct byte pairs
// mode 7 = intra+inter-row LZ77 + adaptive entropy filter
#[no_mangle]
pub unsafe extern "C" fn filter_samples_mode(width: usize, height: usize, bpp: usize, mode: usize) -> usize {
    let stride = width * bpp;
    let rb = stride + 1;
    let raw_len = height * rb;
    let samples = core::slice::from_raw_parts(&raw const WORK_SAMPLES as *const u8, height * stride);
    let out_raw = core::slice::from_raw_parts_mut(&raw mut OUT_BUF as *mut u8, raw_len);
    let trials = &mut *(&raw mut TRIAL_ROWS);

    if mode <= 4 {
        let ft = mode as u8;
        for y in 0..height {
            let at = y * rb;
            out_raw[at] = ft;
            filter_row_slice(
                ft,
                &samples[y * stride..(y + 1) * stride],
                if y > 0 {
                    Some(&samples[(y - 1) * stride..y * stride])
                } else {
                    None
                },
                bpp,
                &mut out_raw[at + 1..at + rb],
            );
        }
        return raw_len;
    }

    if mode == 5 || mode == 6 {
        let use_pairs = mode == 6;
        let mut seen = [0u16; 65536];
        let mut stamp = 1u16;
        for y in 0..height {
            let cur = &samples[y * stride..(y + 1) * stride];
            let prev = if y > 0 {
                Some(&samples[(y - 1) * stride..y * stride])
            } else {
                None
            };
            let at = y * rb;
            let mut best_t = 0usize;
            let mut best_c = usize::MAX;
            for t in 0..5 {
                filter_row_slice(t as u8, cur, prev, bpp, &mut trials[t][1..rb]);
                let sl = &trials[t][1..rb];
                let c = if !use_pairs {
                    let mut s = 0usize;
                    for &v in sl {
                        s += if v < 128 { v as usize } else { 256 - v as usize };
                    }
                    s
                } else {
                    stamp = stamp.wrapping_add(1);
                    if stamp == 0 {
                        seen = [0u16; 65536];
                        stamp = 1;
                    }
                    let mut pairs = 0usize;
                    for i in 1..sl.len() {
                        let pk = ((sl[i - 1] as usize) << 8) | (sl[i] as usize);
                        if seen[pk] != stamp {
                            seen[pk] = stamp;
                            pairs += 1;
                        }
                    }
                    pairs
                };
                if c < best_c {
                    best_c = c;
                    best_t = t;
                }
            }
            out_raw[at] = best_t as u8;
            out_raw[at + 1..at + rb].copy_from_slice(&trials[best_t][1..rb]);
        }
        return raw_len;
    }

    // Mode 7: Intra-row + 32KB Inter-row LZ77 (HC3 + HASH4) + Adaptive Huffman row filter!
    reset_lz_hash();
    let head = &mut *(&raw mut HEAD);
    let prev_tab = &mut *(&raw mut PREV);
    let head4 = &mut *(&raw mut HEAD4);
    let prev4_tab = &mut *(&raw mut PREV4);

    let mut lit_freq = [4u32; 256];
    let mut len_freq = [2u32; 29];
    let mut dist_freq = [2u32; 30];
    let mut lit_cost = [8 * 256u32; 256];
    let mut len_cost = [7 * 256u32; 29];
    let mut dist_cost = [5 * 256u32; 30];

    for t in 0..5 {
        trials[t][0] = t as u8;
    }

    for y in 0..height {
        if y % 6 == 0 && y > 0 {
            fixed_entropy_costs(&lit_freq, &mut lit_cost);
            fixed_entropy_costs(&len_freq, &mut len_cost);
            fixed_entropy_costs(&dist_freq, &mut dist_cost);
            for x in lit_freq.iter_mut() {
                *x = (*x >> 1) + 2;
            }
            for x in len_freq.iter_mut() {
                *x = (*x >> 1) + 1;
            }
            for x in dist_freq.iter_mut() {
                *x = (*x >> 1) + 1;
            }
        }
        let cur = &samples[y * stride..(y + 1) * stride];
        let prev = if y > 0 {
            Some(&samples[(y - 1) * stride..y * stride])
        } else {
            None
        };
        let at = y * rb;

        let mut best_t = 0usize;
        let mut best_score = u64::MAX;

        for t in 0..5 {
            filter_row_slice(t as u8, cur, prev, bpp, &mut trials[t][1..rb]);
            out_raw[at..at + rb].copy_from_slice(&trials[t][..rb]);
            let end_p = at + rb;
            let mut local_ht = [u16::MAX; 4096];
            let mut score = 0u64;
            let mut x = 0usize;
            while x < rb {
                let p = at + x;
                let max_l = core::cmp::min(MAX_MATCH, rb - x);
                let mut bl = 0usize;
                let mut bd = 0usize;
                if max_l >= MIN_MATCH {
                    let h16 = hash3(&out_raw[..end_p], p);
                    let lh = h16 & 4095;
                    let lx = local_ht[lh] as usize;
                    if lx < x {
                        let cp = at + lx;
                        if out_raw[cp] == out_raw[p] {
                            let l = match_len_fast(&out_raw[..end_p], cp, p, max_l);
                            if l >= MIN_MATCH {
                                bl = l;
                                bd = p - cp;
                            }
                        }
                    }
                    if p >= rb && rb <= WINDOW_SIZE {
                        let cp = p - rb;
                        if out_raw[cp] == out_raw[p]
                            && out_raw[cp + 1] == out_raw[p + 1]
                            && out_raw[cp + 2] == out_raw[p + 2]
                        {
                            let l = 3 + match_len_fast(&out_raw[..end_p], cp + 3, p + 3, max_l - 3);
                            if l > bl {
                                bl = l;
                                bd = rb;
                            }
                        }
                    }
                    let mut hp1 = head[h16];
                    let mut steps = 0usize;
                    let mut prev_cp = p;
                    while hp1 > 0 && steps < 6 && bl < max_l {
                        let cp = (hp1 - 1) as usize;
                        if cp >= prev_cp {
                            break;
                        }
                        prev_cp = cp;
                        if cp >= at {
                            hp1 = prev_tab[cp & WINDOW_MASK];
                            continue;
                        }
                        if p - cp >= WINDOW_SIZE {
                            break;
                        }
                        if out_raw[cp] == out_raw[p] && (bl == 0 || out_raw[cp + bl] == out_raw[p + bl]) {
                            let l = match_len_fast(&out_raw[..end_p], cp, p, max_l);
                            if l >= MIN_MATCH && l > bl {
                                bl = l;
                                bd = p - cp;
                            }
                        }
                        hp1 = prev_tab[cp & WINDOW_MASK];
                        steps += 1;
                    }
                    if max_l >= 4 && bl < max_l {
                        let h4 = hash4(&out_raw[..end_p], p);
                        let mut hp4 = head4[h4];
                        let mut s4 = 0usize;
                        let mut p4 = p;
                        while hp4 > 0 && s4 < 10 && bl < max_l {
                            let cp = (hp4 - 1) as usize;
                            if cp >= p4 {
                                break;
                            }
                            p4 = cp;
                            if cp >= at {
                                hp4 = prev4_tab[cp & WINDOW_MASK];
                                continue;
                            }
                            if p - cp >= WINDOW_SIZE {
                                break;
                            }
                            if out_raw[cp] == out_raw[p] && (bl == 0 || out_raw[cp + bl] == out_raw[p + bl]) {
                                let l = match_len_fast(&out_raw[..end_p], cp, p, max_l);
                                if l >= 4 && l > bl {
                                    bl = l;
                                    bd = p - cp;
                                }
                            }
                            hp4 = prev4_tab[cp & WINDOW_MASK];
                            s4 += 1;
                        }
                    }
                    local_ht[lh] = x as u16;
                }
                if bl >= MIN_MATCH {
                    for k in 1..core::cmp::min(bl, 8) {
                        if x + k + 2 < rb {
                            local_ht[hash3(&out_raw[..end_p], p + k) & 4095] = (x + k) as u16;
                        }
                    }
                    let ls = (LEN_SYMBOL[bl] - 257) as usize;
                    let (ds, deb) = dist_sym_only(bd);
                    score += (len_cost[ls] as u64)
                        + (LEN_EXTRA[ls] as u64) * 256
                        + (dist_cost[ds] as u64)
                        + (deb as u64) * 256;
                    x += bl;
                } else {
                    score += lit_cost[out_raw[p] as usize] as u64;
                    x += 1;
                }
            }
            if score < best_score {
                best_score = score;
                best_t = t;
            }
        }

        out_raw[at..at + rb].copy_from_slice(&trials[best_t][..rb]);
        let end_p = at + rb;
        let mut x = 0usize;
        while x < rb {
            let p = at + x;
            update_lz_hash_bpp(&out_raw[..end_p], p, bpp);
            let max_l = core::cmp::min(MAX_MATCH, rb - x);
            let mut bl = 0usize;
            let mut bd = 0usize;
            if max_l >= MIN_MATCH {
                let mut hp1 = prev_tab[p & WINDOW_MASK];
                let mut steps = 0usize;
                let mut prev_cp = p;
                while hp1 > 0 && steps < 6 {
                    let cp = (hp1 - 1) as usize;
                    if cp >= prev_cp || p - cp >= WINDOW_SIZE {
                        break;
                    }
                    prev_cp = cp;
                    if out_raw[cp] == out_raw[p] {
                        let l = match_len_fast(&out_raw[..end_p], cp, p, max_l);
                        if l >= MIN_MATCH && l > bl {
                            bl = l;
                            bd = p - cp;
                        }
                    }
                    hp1 = prev_tab[cp & WINDOW_MASK];
                    steps += 1;
                }
                if max_l >= 4 && bl < max_l {
                    let mut hp4 = prev4_tab[p & WINDOW_MASK];
                    let mut s4 = 0usize;
                    let mut p4 = p;
                    while hp4 > 0 && s4 < 10 {
                        let cp = (hp4 - 1) as usize;
                        if cp >= p4 || p - cp >= WINDOW_SIZE {
                            break;
                        }
                        p4 = cp;
                        if out_raw[cp] == out_raw[p] {
                            let l = match_len_fast(&out_raw[..end_p], cp, p, max_l);
                            if l >= 4 && l > bl {
                                bl = l;
                                bd = p - cp;
                            }
                        }
                        hp4 = prev4_tab[cp & WINDOW_MASK];
                        s4 += 1;
                    }
                }
            }
            if bl >= MIN_MATCH {
                len_freq[(LEN_SYMBOL[bl] - 257) as usize] += 1;
                let (ds, _) = dist_sym_only(bd);
                dist_freq[ds] += 1;
                for k in 1..bl {
                    update_lz_hash_bpp(&out_raw[..end_p], p + k, bpp);
                }
                x += bl;
            } else {
                lit_freq[out_raw[p] as usize] += 1;
                x += 1;
            }
        }
    }
    raw_len
}

#[derive(Copy, Clone)]
struct PmNode {
    weight: u64,
    is_pair: bool,
}

fn build_limited_code_lengths(counts: &[u32], max_bits: usize, lens: &mut [u8]) {
    let m = counts.len();
    for x in lens.iter_mut() {
        *x = 0;
    }
    let mut syms = [0u16; 288];
    let mut weights = [0u64; 288];
    let mut n = 0usize;
    for i in 0..m {
        if counts[i] > 0 {
            syms[n] = i as u16;
            weights[n] = ((counts[i] as u64) << 10) | (i as u64);
            n += 1;
        }
    }
    if n == 0 {
        return;
    }
    if n == 1 {
        let s0 = syms[0] as usize;
        lens[s0] = 1;
        let s1 = if s0 == 0 { 1 } else { 0 };
        if s1 < m {
            lens[s1] = 1;
        }
        return;
    }
    for i in 1..n {
        let kw = weights[i];
        let ks = syms[i];
        let mut j = i;
        while j > 0 && weights[j - 1] > kw {
            weights[j] = weights[j - 1];
            syms[j] = syms[j - 1];
            j -= 1;
        }
        weights[j] = kw;
        syms[j] = ks;
    }

    let mut levels = [[PmNode { weight: 0, is_pair: false }; 576]; 15];
    let mut level_len = [0usize; 15];
    for i in 0..n {
        levels[0][i] = PmNode {
            weight: weights[i],
            is_pair: false,
        };
    }
    level_len[0] = n;

    for d in 1..max_bits {
        let prev_len = level_len[d - 1];
        let num_pairs = prev_len / 2;
        let mut i_leaf = 0usize;
        let mut i_pair = 0usize;
        let mut out_idx = 0usize;
        while i_leaf < n || i_pair < num_pairs {
            let take_leaf = if i_pair >= num_pairs {
                true
            } else if i_leaf >= n {
                false
            } else {
                let pw = levels[d - 1][2 * i_pair].weight + levels[d - 1][2 * i_pair + 1].weight;
                weights[i_leaf] <= pw
            };
            if take_leaf {
                levels[d][out_idx] = PmNode {
                    weight: weights[i_leaf],
                    is_pair: false,
                };
                i_leaf += 1;
            } else {
                let pw = levels[d - 1][2 * i_pair].weight + levels[d - 1][2 * i_pair + 1].weight;
                levels[d][out_idx] = PmNode {
                    weight: pw,
                    is_pair: true,
                };
                i_pair += 1;
            }
            out_idx += 1;
        }
        level_len[d] = out_idx;
    }

    let mut leaf_counts = [0u8; 288];
    let mut need = 2 * (n - 1);
    for d in (0..max_bits).rev() {
        let mut pairs = 0usize;
        let mut leaves = 0usize;
        for k in 0..need {
            if levels[d][k].is_pair {
                pairs += 1;
            } else {
                leaves += 1;
            }
        }
        for i in 0..leaves {
            leaf_counts[i] += 1;
        }
        need = 2 * pairs;
    }
    for i in 0..n {
        lens[syms[i] as usize] = leaf_counts[i];
    }
}

fn build_canonical_codes(lens: &[u8], max_bits: usize, codes: &mut [u16]) {
    let mut bl_count = [0u16; 16];
    for &l in lens {
        if l > 0 {
            bl_count[l as usize] += 1;
        }
    }
    let mut next_code = [0u16; 16];
    let mut code = 0u16;
    for bits in 1..=max_bits {
        code = (code + bl_count[bits - 1]) << 1;
        next_code[bits] = code;
    }
    for i in 0..lens.len() {
        let l = lens[i] as usize;
        if l > 0 {
            let c = next_code[l];
            next_code[l] += 1;
            let mut rev = 0u16;
            for b in 0..l {
                if ((c >> b) & 1) != 0 {
                    rev |= 1 << (l - 1 - b);
                }
            }
            codes[i] = rev;
        } else {
            codes[i] = 0;
        }
    }
}

struct BitWriter<'a> {
    buf: &'a mut [u8],
    byte_pos: usize,
    bit_buf: u64,
    bit_cnt: u32,
}

impl<'a> BitWriter<'a> {
    fn new(buf: &'a mut [u8]) -> Self {
        Self {
            buf,
            byte_pos: 0,
            bit_buf: 0,
            bit_cnt: 0,
        }
    }
    #[inline(always)]
    fn write_bits(&mut self, val: u32, nbits: u32) {
        self.bit_buf |= (val as u64) << self.bit_cnt;
        self.bit_cnt += nbits;
        while self.bit_cnt >= 8 {
            self.buf[self.byte_pos] = (self.bit_buf & 0xff) as u8;
            self.byte_pos += 1;
            self.bit_buf >>= 8;
            self.bit_cnt -= 8;
        }
    }
    #[inline(always)]
    fn total_bits(&self) -> usize {
        self.byte_pos * 8 + (self.bit_cnt as usize)
    }
    fn flush_align(&mut self) {
        if self.bit_cnt > 0 {
            self.buf[self.byte_pos] = (self.bit_buf & 0xff) as u8;
            self.byte_pos += 1;
            self.bit_buf = 0;
            self.bit_cnt = 0;
        }
    }
}

// Optimal DP RLE tree encoder over `combined[0..total_cd]`!
fn rle_encode_trees_dp(
    combined: &[u8],
    split_at: Option<usize>,
    sym_bit_cost: &[u32; 19],
    syms_out: &mut [u8; 320],
    extra_out: &mut [u8; 320],
) -> usize {
    let n = combined.len();
    let mut dp = [u32::MAX / 2; 320];
    let mut prev_i = [0u16; 320];
    let mut act_sym = [0u8; 320];
    let mut act_ext = [0u8; 320];
    dp[0] = 0;

    for i in 0..n {
        let base_c = dp[i];
        let v = combined[i];
        // 1. Literal code length v (0..15)
        let c1 = base_c + sym_bit_cost[v as usize];
        if c1 < dp[i + 1] {
            dp[i + 1] = c1;
            prev_i[i + 1] = i as u16;
            act_sym[i + 1] = v;
            act_ext[i + 1] = 0;
        }

        let limit = match split_at {
            Some(sp) if i < sp => sp,
            _ => n,
        };

        if v == 0 {
            let mut max_z = 1usize;
            while i + max_z < limit && combined[i + max_z] == 0 && max_z < 138 {
                max_z += 1;
            }
            for r in 3..=core::cmp::min(max_z, 10) {
                let c = base_c + sym_bit_cost[17] + 3;
                if c < dp[i + r] {
                    dp[i + r] = c;
                    prev_i[i + r] = i as u16;
                    act_sym[i + r] = 17;
                    act_ext[i + r] = (r - 3) as u8;
                }
            }
            for r in 11..=max_z {
                let c = base_c + sym_bit_cost[18] + 7;
                if c < dp[i + r] {
                    dp[i + r] = c;
                    prev_i[i + r] = i as u16;
                    act_sym[i + r] = 18;
                    act_ext[i + r] = (r - 11) as u8;
                }
            }
        } else if i > 0 && combined[i - 1] == v && split_at != Some(i) {
            // Code 16 repeats previous non-zero length 3..6 times
            let mut max_r = 1usize;
            while i + max_r < limit && combined[i + max_r] == v && max_r < 6 {
                max_r += 1;
            }
            for r in 3..=max_r {
                let c = base_c + sym_bit_cost[16] + 2;
                if c < dp[i + r] {
                    dp[i + r] = c;
                    prev_i[i + r] = i as u16;
                    act_sym[i + r] = 16;
                    act_ext[i + r] = (r - 3) as u8;
                }
            }
        }
    }

    let mut out_len = 0usize;
    let mut cur = n;
    while cur > 0 {
        syms_out[out_len] = act_sym[cur];
        extra_out[out_len] = act_ext[cur];
        out_len += 1;
        cur = prev_i[cur] as usize;
    }
    syms_out[..out_len].reverse();
    extra_out[..out_len].reverse();
    out_len
}

struct DynHeaderPlan {
    hlit: usize,
    hdist: usize,
    hclen: usize,
    clen_lens: [u8; 19],
    clen_codes: [u16; 19],
    rle_syms: [u8; 320],
    rle_extra: [u8; 320],
    rle_len: usize,
    header_bits: usize,
}

fn plan_dynamic_header(ll_lens: &[u8; 286], d_lens_in: &[u8; 30]) -> DynHeaderPlan {
    let mut d_lens = *d_lens_in;
    let mut hlit = 286usize;
    while hlit > 257 && ll_lens[hlit - 1] == 0 {
        hlit -= 1;
    }
    let mut any_dist = false;
    for &x in d_lens.iter() {
        if x > 0 {
            any_dist = true;
            break;
        }
    }
    if !any_dist {
        d_lens[0] = 1;
    }
    let mut hdist = 30usize;
    while hdist > 1 && d_lens[hdist - 1] == 0 {
        hdist -= 1;
    }

    let mut combined = [0u8; 316];
    combined[..hlit].copy_from_slice(&ll_lens[..hlit]);
    combined[hlit..hlit + hdist].copy_from_slice(&d_lens[..hdist]);
    let total_cd = hlit + hdist;

    let mut best_plan: Option<DynHeaderPlan> = None;
    for cross in [true, false] {
        let mut sym_costs = [4u32; 19];
        for _iter in 0..3 {
            let mut rle_syms = [0u8; 320];
            let mut rle_extra = [0u8; 320];
            let rle_len = rle_encode_trees_dp(
                &combined[..total_cd],
                if cross { None } else { Some(hlit) },
                &sym_costs,
                &mut rle_syms,
                &mut rle_extra,
            );
            let mut cl_counts = [0u32; 19];
            for k in 0..rle_len {
                cl_counts[rle_syms[k] as usize] += 1;
            }
            let mut clen_lens = [0u8; 19];
            build_limited_code_lengths(&cl_counts, 7, &mut clen_lens);
            let mut hclen = 19usize;
            while hclen > 4 && clen_lens[CLEN_ORDER[hclen - 1]] == 0 {
                hclen -= 1;
            }
            let mut header_bits = 3 + 5 + 5 + 4 + hclen * 3;
            for k in 0..rle_len {
                let s = rle_syms[k] as usize;
                header_bits += clen_lens[s] as usize;
                if s == 16 {
                    header_bits += 2;
                } else if s == 17 {
                    header_bits += 3;
                } else if s == 18 {
                    header_bits += 7;
                }
            }
            for s in 0..19 {
                sym_costs[s] = if clen_lens[s] > 0 {
                    clen_lens[s] as u32
                } else {
                    9
                };
            }
            if best_plan.as_ref().map_or(true, |b| header_bits < b.header_bits) {
                let mut clen_codes = [0u16; 19];
                build_canonical_codes(&clen_lens, 7, &mut clen_codes);
                best_plan = Some(DynHeaderPlan {
                    hlit,
                    hdist,
                    hclen,
                    clen_lens,
                    clen_codes,
                    rle_syms,
                    rle_extra,
                    rle_len,
                    header_bits,
                });
            }
        }
    }
    best_plan.unwrap()
}

fn estimate_block_bits(ll_counts: &[u32; 286], d_counts: &[u32; 30]) -> usize {
    let mut ll_lens = [0u8; 286];
    let mut d_lens = [0u8; 30];
    build_limited_code_lengths(ll_counts, 15, &mut ll_lens);
    build_limited_code_lengths(d_counts, 15, &mut d_lens);
    let hdr = plan_dynamic_header(&ll_lens, &d_lens);
    let mut dyn_bits = hdr.header_bits;
    let mut fix_bits = 3usize;
    for s in 0..286 {
        let cnt = ll_counts[s] as usize;
        if cnt > 0 {
            let extra = if s >= 257 && s <= 285 {
                LEN_EXTRA[s - 257] as usize
            } else {
                0
            };
            dyn_bits += cnt * ((ll_lens[s] as usize) + extra);
            let fcl = if s <= 143 {
                8
            } else if s <= 255 {
                9
            } else if s <= 279 {
                7
            } else {
                8
            };
            fix_bits += cnt * (fcl + extra);
        }
    }
    for s in 0..30 {
        let cnt = d_counts[s] as usize;
        if cnt > 0 {
            let extra = DIST_EXTRA[s] as usize;
            dyn_bits += cnt * ((d_lens[s] as usize) + extra);
            fix_bits += cnt * (5 + extra);
        }
    }
    core::cmp::min(dyn_bits, fix_bits)
}

fn write_deflate_block(
    bw: &mut BitWriter,
    raw_slice: &[u8],
    litlens: &[u16],
    dists: &[u16],
    n_tok: usize,
    is_final: bool,
) {
    let mut ll_counts = [0u32; 286];
    let mut d_counts = [0u32; 30];
    for i in 0..n_tok {
        let d = dists[i] as usize;
        let ll = litlens[i] as usize;
        if d == 0 {
            ll_counts[ll] += 1;
        } else {
            let lsym = LEN_SYMBOL[ll] as usize;
            ll_counts[lsym] += 1;
            let (dsym, _) = dist_sym_only(d);
            d_counts[dsym] += 1;
        }
    }
    ll_counts[256] = 1;

    let mut ll_lens = [0u8; 286];
    let mut d_lens = [0u8; 30];
    build_limited_code_lengths(&ll_counts, 15, &mut ll_lens);
    build_limited_code_lengths(&d_counts, 15, &mut d_lens);
    let hdr = plan_dynamic_header(&ll_lens, &d_lens);

    let mut dyn_bits = hdr.header_bits;
    let mut fix_bits = 3usize;
    for s in 0..286 {
        let cnt = ll_counts[s] as usize;
        if cnt > 0 {
            let extra = if s >= 257 && s <= 285 {
                LEN_EXTRA[s - 257] as usize
            } else {
                0
            };
            dyn_bits += cnt * ((ll_lens[s] as usize) + extra);
            let fcl = if s <= 143 {
                8
            } else if s <= 255 {
                9
            } else if s <= 279 {
                7
            } else {
                8
            };
            fix_bits += cnt * (fcl + extra);
        }
    }
    for s in 0..30 {
        let cnt = d_counts[s] as usize;
        if cnt > 0 {
            let extra = DIST_EXTRA[s] as usize;
            dyn_bits += cnt * ((d_lens[s] as usize) + extra);
            fix_bits += cnt * (5 + extra);
        }
    }

    let pad_to_byte = (8 - ((bw.bit_cnt as usize + 3) & 7)) & 7;
    let num_stored_chunks = core::cmp::max(1, (raw_slice.len() + 65534) / 65535);
    let stored_bits = 3 + pad_to_byte + (num_stored_chunks - 1) * 40 + 32 + raw_slice.len() * 8;

    if stored_bits <= dyn_bits && stored_bits <= fix_bits {
        let mut off = 0usize;
        for k in 0..num_stored_chunks {
            let chunk_len = core::cmp::min(65535, raw_slice.len() - off);
            let last_chunk = is_final && (k + 1 == num_stored_chunks);
            bw.write_bits(if last_chunk { 1 } else { 0 }, 1);
            bw.write_bits(0, 2);
            bw.flush_align();
            let len16 = chunk_len as u16;
            let nlen16 = !len16;
            bw.buf[bw.byte_pos] = (len16 & 0xff) as u8;
            bw.buf[bw.byte_pos + 1] = (len16 >> 8) as u8;
            bw.buf[bw.byte_pos + 2] = (nlen16 & 0xff) as u8;
            bw.buf[bw.byte_pos + 3] = (nlen16 >> 8) as u8;
            bw.byte_pos += 4;
            bw.buf[bw.byte_pos..bw.byte_pos + chunk_len]
                .copy_from_slice(&raw_slice[off..off + chunk_len]);
            bw.byte_pos += chunk_len;
            off += chunk_len;
        }
        return;
    }

    let mut ll_codes = [0u16; 286];
    let mut d_codes = [0u16; 30];

    if fix_bits <= dyn_bits {
        let mut f_ll_lens = [0u8; 288];
        for s in 0..=143 {
            f_ll_lens[s] = 8;
        }
        for s in 144..=255 {
            f_ll_lens[s] = 9;
        }
        for s in 256..=279 {
            f_ll_lens[s] = 7;
        }
        for s in 280..=287 {
            f_ll_lens[s] = 8;
        }
        let mut f_ll_codes = [0u16; 288];
        build_canonical_codes(&f_ll_lens, 15, &mut f_ll_codes);
        ll_lens.copy_from_slice(&f_ll_lens[..286]);
        ll_codes.copy_from_slice(&f_ll_codes[..286]);
        let f_d_lens = [5u8; 30];
        d_lens.copy_from_slice(&f_d_lens);
        build_canonical_codes(&d_lens, 15, &mut d_codes);

        bw.write_bits(if is_final { 1 } else { 0 }, 1);
        bw.write_bits(1, 2);
    } else {
        let mut d_lens_eff = d_lens;
        let mut any_d = false;
        for &x in d_lens_eff.iter() {
            if x > 0 {
                any_d = true;
                break;
            }
        }
        if !any_d {
            d_lens_eff[0] = 1;
        }
        build_canonical_codes(&ll_lens, 15, &mut ll_codes);
        build_canonical_codes(&d_lens_eff, 15, &mut d_codes);
        d_lens = d_lens_eff;

        bw.write_bits(if is_final { 1 } else { 0 }, 1);
        bw.write_bits(2, 2);
        bw.write_bits((hdr.hlit - 257) as u32, 5);
        bw.write_bits((hdr.hdist - 1) as u32, 5);
        bw.write_bits((hdr.hclen - 4) as u32, 4);
        for k in 0..hdr.hclen {
            bw.write_bits(hdr.clen_lens[CLEN_ORDER[k]] as u32, 3);
        }
        for k in 0..hdr.rle_len {
            let s = hdr.rle_syms[k] as usize;
            bw.write_bits(hdr.clen_codes[s] as u32, hdr.clen_lens[s] as u32);
            if s == 16 {
                bw.write_bits(hdr.rle_extra[k] as u32, 2);
            } else if s == 17 {
                bw.write_bits(hdr.rle_extra[k] as u32, 3);
            } else if s == 18 {
                bw.write_bits(hdr.rle_extra[k] as u32, 7);
            }
        }
    }

    for i in 0..n_tok {
        let d = dists[i] as usize;
        let ll = litlens[i] as usize;
        if d == 0 {
            bw.write_bits(ll_codes[ll] as u32, ll_lens[ll] as u32);
        } else {
            let lsym = LEN_SYMBOL[ll] as usize;
            bw.write_bits(ll_codes[lsym] as u32, ll_lens[lsym] as u32);
            let leb = LEN_EXTRA[lsym - 257];
            if leb > 0 {
                let lbase = LEN_BASE[lsym - 257];
                bw.write_bits((ll as u16 - lbase) as u32, leb as u32);
            }
            let (dsym, deb, dext) = dist_symbol(d);
            bw.write_bits(d_codes[dsym] as u32, d_lens[dsym] as u32);
            if deb > 0 {
                bw.write_bits(dext as u32, deb as u32);
            }
        }
    }
    bw.write_bits(ll_codes[256] as u32, ll_lens[256] as u32);
}

#[inline(always)]
fn hash3(data: &[u8], pos: usize) -> usize {
    if pos + 2 >= data.len() {
        return 0;
    }
    let v = ((data[pos] as u32) << 16) | ((data[pos + 1] as u32) << 8) | (data[pos + 2] as u32);
    (v.wrapping_mul(0x1e35_a7bd) >> 16) as usize
}

#[inline(always)]
fn hash4(data: &[u8], pos: usize) -> usize {
    if pos + 3 >= data.len() {
        return 0;
    }
    let v = unsafe { (data.as_ptr().add(pos) as *const u32).read_unaligned() };
    (v.wrapping_mul(0x9e37_79b1) >> 16) as usize
}

#[inline(always)]
unsafe fn reset_lz_hash() {
    let head = &mut *(&raw mut HEAD);
    let prev = &mut *(&raw mut PREV);
    let head4 = &mut *(&raw mut HEAD4);
    let prev4 = &mut *(&raw mut PREV4);
    let same = &mut *(&raw mut SAME);
    let same_bpp = &mut *(&raw mut SAME_BPP);
    for x in head.iter_mut() {
        *x = 0;
    }
    for x in prev.iter_mut() {
        *x = 0;
    }
    for x in head4.iter_mut() {
        *x = 0;
    }
    for x in prev4.iter_mut() {
        *x = 0;
    }
    for x in same.iter_mut() {
        *x = 0;
    }
    for x in same_bpp.iter_mut() {
        *x = 0;
    }
}

#[inline(always)]
unsafe fn update_lz_hash_bpp(data: &[u8], pos: usize, bpp: usize) {
    let hpos = pos & WINDOW_MASK;
    let h3 = hash3(data, pos);
    let h4 = hash4(data, pos);
    let head = &mut *(&raw mut HEAD);
    let prev = &mut *(&raw mut PREV);
    let head4 = &mut *(&raw mut HEAD4);
    let prev4 = &mut *(&raw mut PREV4);
    let same = &mut *(&raw mut SAME);
    let same_bpp = &mut *(&raw mut SAME_BPP);

    let mut s1 = if pos > 0 && same[(pos - 1) & WINDOW_MASK] > 1 {
        same[(pos - 1) & WINDOW_MASK] - 1
    } else {
        let b0 = data[pos];
        let max_s = core::cmp::min(u16::MAX as usize, data.len() - pos);
        let mut r = 1usize;
        while r < max_s && data[pos + r] == b0 {
            r += 1;
        }
        r as u16
    };
    if s1 == 0 {
        s1 = 1;
    }
    same[hpos] = s1;

    let sb = if bpp <= 1 {
        s1
    } else if pos >= bpp && same_bpp[(pos - bpp) & WINDOW_MASK] > bpp as u16 {
        same_bpp[(pos - bpp) & WINDOW_MASK] - (bpp as u16)
    } else {
        let max_s = core::cmp::min(u16::MAX as usize, data.len() - pos);
        if max_s <= bpp {
            max_s as u16
        } else {
            let mut r = bpp;
            while r < max_s && data[pos + r] == data[pos + r - bpp] {
                r += 1;
            }
            r as u16
        }
    };
    same_bpp[hpos] = sb.max(1);

    prev[hpos] = head[h3];
    prev4[hpos] = head4[h4];
    let is_interior_sb = bpp > 1
        && pos >= 2 * bpp
        && sb >= 16
        && same_bpp[(pos - bpp) & WINDOW_MASK] == sb + (bpp as u16);
    if !is_interior_sb {
        head[h3] = (pos + 1) as u32;
        head4[h4] = (pos + 1) as u32;
    }
}

#[inline(always)]
fn match_len_fast(data: &[u8], p1: usize, p2: usize, max_l: usize) -> usize {
    let mut l = 0usize;
    unsafe {
        let ptr1 = data.as_ptr().add(p1);
        let ptr2 = data.as_ptr().add(p2);
        while l + 16 <= max_l {
            let va = v128_load(ptr1.add(l) as *const v128);
            let vb = v128_load(ptr2.add(l) as *const v128);
            let eq_mask = u8x16_bitmask(u8x16_eq(va, vb)) as u32;
            if eq_mask != 0xffff {
                return l + ((!eq_mask).trailing_zeros() as usize);
            }
            l += 16;
        }
        while l + 8 <= max_l {
            let a = (ptr1.add(l) as *const u64).read_unaligned();
            let b = (ptr2.add(l) as *const u64).read_unaligned();
            if a != b {
                return l + ((a ^ b).trailing_zeros() as usize >> 3);
            }
            l += 8;
        }
    }
    while l < max_l && data[p1 + l] == data[p2 + l] {
        l += 1;
    }
    l
}

// Fast lazy LZ77 with exact `u32` (pos+1) chain + period-1 & period-bpp run acceleration!
unsafe fn fast_lazy_lz77(data: &[u8], bpp: usize, stride_plus_1: usize, max_chain: usize) -> usize {
    reset_lz_hash();
    let head = &*(&raw const HEAD);
    let prev = &*(&raw const PREV);
    let same = &*(&raw const SAME);
    let same_bpp = &*(&raw const SAME_BPP);
    let gl_litlen = &mut *(&raw mut GL_LITLEN);
    let gl_dist = &mut *(&raw mut GL_DIST);
    let gl_pos = &mut *(&raw mut GL_POS);

    let n = data.len();
    let mut n_tok = 0usize;
    let mut pos = 0usize;

    let find_best = |p: usize| -> (usize, usize) {
        let max_l = core::cmp::min(MAX_MATCH, n - p);
        if max_l < MIN_MATCH {
            return (0, 0);
        }
        let mut best_l = 0usize;
        let mut best_d = 0usize;
        let run1 = same[p & WINDOW_MASK] as usize;
        let run_b = same_bpp[p & WINDOW_MASK] as usize;

        if p > 0 && data[p - 1] == data[p] && run1 >= MIN_MATCH {
            best_l = core::cmp::min(max_l, run1);
            best_d = 1;
            if best_l == max_l {
                return (best_l, best_d);
            }
        }
        if bpp > 1 && p >= bpp && run_b > best_l && run_b >= MIN_MATCH {
            let mut ok = true;
            for k in 0..bpp {
                if p + k < n && data[p + k] != data[p + k - bpp] {
                    ok = false;
                    break;
                }
            }
            if ok {
                best_l = core::cmp::min(max_l, run_b);
                best_d = bpp;
                if best_l == max_l {
                    return (best_l, best_d);
                }
            }
        }

        if stride_plus_1 > 0 && p >= stride_plus_1 && stride_plus_1 <= WINDOW_SIZE {
            let cp = p - stride_plus_1;
            if data[cp] == data[p] && data[cp + best_l] == data[p + best_l] {
                let l = match_len_fast(data, cp, p, max_l);
                if l >= MIN_MATCH && l > best_l {
                    best_l = l;
                    best_d = stride_plus_1;
                    if best_l == max_l {
                        return (best_l, best_d);
                    }
                }
            }
        }

        let eff_run = core::cmp::max(run1, run_b);
        if eff_run >= MIN_MATCH && eff_run < max_l && best_l >= eff_run && p + eff_run < n {
            let trans_off = eff_run - 2;
            let trans_h = hash3(data, p + trans_off);
            let mut cur_p1 = head[trans_h];
            let mut steps = 0usize;
            let mut prev_end = p + trans_off + 1;
            while cur_p1 > 0 && steps < max_chain {
                let end_cp = (cur_p1 - 1) as usize;
                if end_cp >= prev_end || end_cp < trans_off {
                    break;
                }
                prev_end = end_cp;
                let cp = end_cp - trans_off;
                if cp < p {
                    let d = p - cp;
                    if d >= WINDOW_SIZE {
                        break;
                    }
                    let cp_run = if eff_run == run1 {
                        same[cp & WINDOW_MASK] as usize
                    } else {
                        same_bpp[cp & WINDOW_MASK] as usize
                    };
                    if cp_run >= eff_run
                        && data[cp] == data[p]
                        && data[cp + best_l] == data[p + best_l]
                    {
                        let l = match_len_fast(data, cp, p, max_l);
                        if l > best_l {
                            best_l = l;
                            best_d = d;
                            if best_l == max_l {
                                break;
                            }
                        }
                    }
                }
                cur_p1 = prev[end_cp & WINDOW_MASK];
                steps += 1;
            }
            return (best_l, best_d);
        }

        let prev4 = &*(&raw const PREV4);
        // Short HC3 walk (8 steps) for close 3-byte matches, then deep HASH4 walk!
        let mut cur_p1 = prev[p & WINDOW_MASK];
        let mut steps = 0usize;
        let mut prev_cp = p;
        while cur_p1 > 0 && steps < 8 {
            let cp = (cur_p1 - 1) as usize;
            if cp >= prev_cp || p - cp >= WINDOW_SIZE {
                break;
            }
            prev_cp = cp;
            if data[cp + best_l] == data[p + best_l] && data[cp] == data[p] {
                let l = match_len_fast(data, cp, p, max_l);
                if l >= MIN_MATCH && l > best_l {
                    best_l = l;
                    best_d = p - cp;
                    if best_l == max_l {
                        return (best_l, best_d);
                    }
                }
            }
            cur_p1 = prev[cp & WINDOW_MASK];
            steps += 1;
        }

        if max_l >= 4 {
            let mut cur4 = prev4[p & WINDOW_MASK];
            let mut s4 = 0usize;
            let mut p4 = p;
            while cur4 > 0 && s4 < max_chain {
                let cp = (cur4 - 1) as usize;
                if cp >= p4 || p - cp >= WINDOW_SIZE {
                    break;
                }
                p4 = cp;
                if data[cp + best_l] == data[p + best_l] && data[cp] == data[p] {
                    let same0 = core::cmp::min(run1, same[cp & WINDOW_MASK] as usize);
                    let start_l = core::cmp::min(same0, max_l);
                    let l = if start_l < max_l {
                        start_l + match_len_fast(data, cp + start_l, p + start_l, max_l - start_l)
                    } else {
                        start_l
                    };
                    if l >= 4 && l > best_l {
                        best_l = l;
                        best_d = p - cp;
                        if best_l == max_l {
                            break;
                        }
                    }
                }
                cur4 = prev4[cp & WINDOW_MASK];
                s4 += 1;
            }
        }
        (best_l, best_d)
    };

    while pos < n {
        update_lz_hash_bpp(data, pos, bpp);
        let (mut l, mut d) = find_best(pos);
        if l == 3 && d > 4096 {
            l = 0;
            d = 0;
        }
        if l >= MIN_MATCH {
            if l < 32 && pos + 1 < n {
                update_lz_hash_bpp(data, pos + 1, bpp);
                let (l2, d2) = find_best(pos + 1);
                if l2 > l + 1 || (l2 == l + 1 && d2 * 4 < d) {
                    gl_pos[n_tok] = pos as u32;
                    gl_litlen[n_tok] = data[pos] as u16;
                    gl_dist[n_tok] = 0;
                    n_tok += 1;
                    gl_pos[n_tok] = (pos + 1) as u32;
                    gl_litlen[n_tok] = l2 as u16;
                    gl_dist[n_tok] = d2 as u16;
                    n_tok += 1;
                    for k in 2..=l2 {
                        if pos + k < n {
                            update_lz_hash_bpp(data, pos + k, bpp);
                        }
                    }
                    pos += 1 + l2;
                    continue;
                }
                gl_pos[n_tok] = pos as u32;
                gl_litlen[n_tok] = l as u16;
                gl_dist[n_tok] = d as u16;
                n_tok += 1;
                for k in 2..l {
                    if pos + k < n {
                        update_lz_hash_bpp(data, pos + k, bpp);
                    }
                }
                pos += l;
                continue;
            }
            gl_pos[n_tok] = pos as u32;
            gl_litlen[n_tok] = l as u16;
            gl_dist[n_tok] = d as u16;
            n_tok += 1;
            for k in 1..l {
                if pos + k < n {
                    update_lz_hash_bpp(data, pos + k, bpp);
                }
            }
            pos += l;
        } else {
            gl_pos[n_tok] = pos as u32;
            gl_litlen[n_tok] = data[pos] as u16;
            gl_dist[n_tok] = 0;
            n_tok += 1;
            pos += 1;
        }
    }
    n_tok
}

unsafe fn count_gl_range(start_tok: usize, end_tok: usize, ll: &mut [u32; 286], dd: &mut [u32; 30]) {
    let gl_litlen = &*(&raw const GL_LITLEN);
    let gl_dist = &*(&raw const GL_DIST);
    *ll = [0u32; 286];
    *dd = [0u32; 30];
    for i in start_tok..end_tok {
        let d = gl_dist[i] as usize;
        let v = gl_litlen[i] as usize;
        if d == 0 {
            ll[v] += 1;
        } else {
            ll[LEN_SYMBOL[v] as usize] += 1;
            let (ds, _) = dist_sym_only(d);
            dd[ds] += 1;
        }
    }
    ll[256] = 1;
}

unsafe fn split_blocks_lz(n_tok: usize, raw_len: usize, max_blocks: usize, boundaries: &mut [usize; 32]) -> usize {
    let gl_pos = &*(&raw const GL_POS);
    if n_tok < 800 || max_blocks <= 1 {
        let mut out_n = 0usize;
        let mut cur = 0usize;
        boundaries[0] = 0;
        while cur < raw_len {
            let nxt = core::cmp::min(raw_len, cur + MAX_BLOCK - 2048);
            out_n += 1;
            boundaries[out_n] = nxt;
            cur = nxt;
        }
        return out_n;
    }

    let mut tok_splits = [0usize; 32];
    let mut done = [false; 32];
    tok_splits[0] = 0;
    tok_splits[1] = n_tok;
    let mut num_blocks = 1usize;

    while num_blocks < max_blocks {
        let mut best_blk = None;
        let mut best_span = 0usize;
        for b in 0..num_blocks {
            if !done[b] {
                let span = tok_splits[b + 1] - tok_splits[b];
                if span >= 600 && span > best_span {
                    best_span = span;
                    best_blk = Some(b);
                }
            }
        }
        let b = match best_blk {
            Some(idx) => idx,
            None => break,
        };
        let l_tok = tok_splits[b];
        let r_tok = tok_splits[b + 1];
        let mut ll_a = [0u32; 286];
        let mut dd_a = [0u32; 30];
        count_gl_range(l_tok, r_tok, &mut ll_a, &mut dd_a);
        let unsplit_cost = estimate_block_bits(&ll_a, &dd_a);

        let mut best_cost = unsplit_cost;
        let mut best_mid = 0usize;
        let span = r_tok - l_tok;

        for step in 1..=15 {
            let m = l_tok + (span * step) / 16;
            if m <= l_tok + 100 || m + 100 >= r_tok {
                continue;
            }
            let mut ll1 = [0u32; 286];
            let mut dd1 = [0u32; 30];
            let mut ll2 = [0u32; 286];
            let mut dd2 = [0u32; 30];
            count_gl_range(l_tok, m, &mut ll1, &mut dd1);
            count_gl_range(m, r_tok, &mut ll2, &mut dd2);
            let c = estimate_block_bits(&ll1, &dd1) + estimate_block_bits(&ll2, &dd2);
            if c < best_cost {
                best_cost = c;
                best_mid = m;
            }
        }

        if best_mid > 0 {
            let win = core::cmp::max(48, span / 24);
            let lo = core::cmp::max(l_tok + 100, best_mid.saturating_sub(win));
            let hi = core::cmp::min(r_tok - 100, best_mid + win);
            for k in 0..=8 {
                let m = lo + ((hi - lo) * k) / 8;
                if m <= l_tok + 100 || m + 100 >= r_tok {
                    continue;
                }
                let mut ll1 = [0u32; 286];
                let mut dd1 = [0u32; 30];
                let mut ll2 = [0u32; 286];
                let mut dd2 = [0u32; 30];
                count_gl_range(l_tok, m, &mut ll1, &mut dd1);
                count_gl_range(m, r_tok, &mut ll2, &mut dd2);
                let c = estimate_block_bits(&ll1, &dd1) + estimate_block_bits(&ll2, &dd2);
                if c < best_cost {
                    best_cost = c;
                    best_mid = m;
                }
            }
        }

        if best_mid > 0 && best_cost + 48 < unsplit_cost {
            for k in (b + 1..=num_blocks).rev() {
                tok_splits[k + 1] = tok_splits[k];
                done[k + 1] = done[k];
            }
            tok_splits[b + 1] = best_mid;
            done[b] = false;
            done[b + 1] = false;
            num_blocks += 1;
        } else {
            done[b] = true;
        }
    }

    let mut out_n = 0usize;
    boundaries[0] = 0;
    for b in 0..num_blocks {
        let byte_end = if b + 1 == num_blocks {
            raw_len
        } else {
            gl_pos[tok_splits[b + 1]] as usize
        };
        let mut cur_start = boundaries[out_n];
        while byte_end - cur_start > MAX_BLOCK - 2048 && out_n + 1 < 31 {
            let target = cur_start + (MAX_BLOCK - 8192);
            let mut lo = tok_splits[b];
            let mut hi = tok_splits[b + 1];
            while lo < hi {
                let mid = (lo + hi) >> 1;
                if (gl_pos[mid] as usize) < target {
                    lo = mid + 1;
                } else {
                    hi = mid;
                }
            }
            let split_byte = if lo < n_tok { gl_pos[lo] as usize } else { target };
            let safe_split = if split_byte > cur_start && split_byte < byte_end {
                split_byte
            } else {
                target
            };
            out_n += 1;
            boundaries[out_n] = safe_split;
            cur_start = safe_split;
        }
        if byte_end > cur_start {
            out_n += 1;
            boundaries[out_n] = byte_end;
        }
    }
    if out_n == 0 {
        boundaries[0] = 0;
        boundaries[1] = raw_len;
        return 1;
    }
    boundaries[out_n] = raw_len;
    out_n
}

// Populate exact sorted monotonic distance plateaus with period-1 & period-bpp run skipping + 2D row stride probes!
unsafe fn populate_block_match_cache(
    data: &[u8],
    block_start: usize,
    block_end: usize,
    bpp: usize,
    stride_plus_1: usize,
    max_chain: usize,
) {
    let head = &*(&raw const HEAD);
    let prev = &*(&raw const PREV);
    let same = &*(&raw const SAME);
    let same_bpp = &*(&raw const SAME_BPP);
    let mc_count = &mut *(&raw mut MC_COUNT);
    let mc_end = &mut *(&raw mut MC_END);
    let mc_dist = &mut *(&raw mut MC_DIST);

    for p in block_start..block_end {
        update_lz_hash_bpp(data, p, bpp);
        let rel = p - block_start;
        let max_l = core::cmp::min(MAX_MATCH, block_end - p);
        if max_l < MIN_MATCH {
            mc_count[rel] = 0;
            continue;
        }

        let mut cand_d = [0u16; 96];
        let mut cand_l = [0u16; 96];
        let mut n_cand = 0usize;

        let mut push_cand = |d: usize, l: usize| {
            if l >= MIN_MATCH && d >= 1 && d <= WINDOW_SIZE && n_cand < 96 {
                cand_d[n_cand] = d as u16;
                cand_l[n_cand] = l as u16;
                n_cand += 1;
            }
        };

        let run1 = same[p & WINDOW_MASK] as usize;
        let run_b = same_bpp[p & WINDOW_MASK] as usize;
        let mut fast_covered = 0usize;

        // 1. Structural RLE (d=1), Pixel RLE (d=bpp), and Vertical Scanline (d=stride+1, 2*(stride+1))
        if p > 0 && data[p - 1] == data[p] && run1 >= MIN_MATCH {
            let l1 = core::cmp::min(max_l, run1);
            push_cand(1, l1);
            fast_covered = l1;
        }
        if bpp > 1 && fast_covered < max_l && p >= bpp && run_b >= MIN_MATCH {
            let mut ok = true;
            for k in 0..bpp {
                if p + k < block_end && data[p + k] != data[p + k - bpp] {
                    ok = false;
                    break;
                }
            }
            if ok {
                let lb = core::cmp::min(max_l, run_b);
                if lb > fast_covered {
                    push_cand(bpp, lb);
                    fast_covered = lb;
                }
            }
        }
        if stride_plus_1 > bpp {
            for &vd in &[
                stride_plus_1 - bpp,
                stride_plus_1,
                stride_plus_1 + bpp,
                stride_plus_1 * 2,
                stride_plus_1 * 3,
                stride_plus_1 * 4,
                stride_plus_1 * 5,
            ] {
                if vd > bpp && vd <= p && vd <= WINDOW_SIZE {
                    let cp = p - vd;
                    if data[cp] == data[p]
                        && data[cp + 1] == data[p + 1]
                        && data[cp + 2] == data[p + 2]
                    {
                        let l = 3 + match_len_fast(data, cp + 3, p + 3, max_l - 3);
                        push_cand(vd, l);
                    }
                }
            }
        }

        // 2. Dual HC3 (deep 3-byte chain across scanlines) + HASH4 (full 32KB window for 4..258 matches!)
        if fast_covered < max_l {
            let prev4 = &*(&raw const PREV4);
            let mut chain_best = fast_covered.max(MIN_MATCH - 1);

            {
                let mut cur_p1 = prev[p & WINDOW_MASK];
                let mut steps = 0usize;
                let mut prev_cp = p;
                let hc3_lim = if run1 >= 8 {
                    16usize
                } else if bpp == 1 {
                    56usize
                } else {
                    40usize
                };
                while cur_p1 > 0 && steps < hc3_lim && chain_best < max_l {
                    let cp = (cur_p1 - 1) as usize;
                    if cp >= prev_cp {
                        break;
                    }
                    let d = p - cp;
                    if d >= WINDOW_SIZE {
                        break;
                    }
                    prev_cp = cp;
                    if data[cp + chain_best] == data[p + chain_best] && data[cp] == data[p] {
                        let same0 = core::cmp::min(run1, same[cp & WINDOW_MASK] as usize);
                        let start_l = core::cmp::min(same0, max_l);
                        let l = if start_l < max_l {
                            start_l + match_len_fast(data, cp + start_l, p + start_l, max_l - start_l)
                        } else {
                            start_l
                        };
                        if l > chain_best {
                            push_cand(d, l);
                            chain_best = l;
                        }
                    }
                    cur_p1 = prev[cp & WINDOW_MASK];
                    steps += 1;
                }
            }

            // 2b. HASH4: sparse 4-byte hash reaches the full 32 KiB window even on smooth Paeth photo residuals!
            if max_l >= 4 && chain_best < max_l {
                let mut cur4 = prev4[p & WINDOW_MASK];
                let mut steps4 = 0usize;
                let mut prev_cp4 = p;
                let walk_lim = if fast_covered >= 12 { 16 } else { max_chain };
                let mut best4 = chain_best.max(3);
                while cur4 > 0 && steps4 < walk_lim && best4 < max_l {
                    let cp = (cur4 - 1) as usize;
                    if cp >= prev_cp4 || p - cp >= WINDOW_SIZE {
                        break;
                    }
                    prev_cp4 = cp;
                    let d = p - cp;
                    if data[cp + best4] == data[p + best4] && data[cp] == data[p] {
                        let same0 = core::cmp::min(run1, same[cp & WINDOW_MASK] as usize);
                        let start_l = core::cmp::min(same0, max_l);
                        let l = if start_l < max_l {
                            start_l + match_len_fast(data, cp + start_l, p + start_l, max_l - start_l)
                        } else {
                            start_l
                        };
                        if l > best4 {
                            push_cand(d, l);
                            best4 = l;
                        }
                    }
                    cur4 = prev4[cp & WINDOW_MASK];
                    steps4 += 1;
                }
                if best4 > chain_best {
                    chain_best = best4;
                }
            }

            // 3. Run-end transition jump for BOTH period-1 AND period-bpp runs!
            let eff_run = core::cmp::max(run1, run_b);
            if eff_run >= MIN_MATCH && eff_run < max_l && chain_best < max_l && p + eff_run < block_end {
                let trans_off = eff_run - 2;
                let trans_h = hash3(data, p + trans_off);
                let mut cur_p1 = head[trans_h];
                let mut t_steps = 0usize;
                let mut prev_end = p + trans_off + 1;
                while cur_p1 > 0 && t_steps < max_chain && chain_best < max_l {
                    let end_cp = (cur_p1 - 1) as usize;
                    if end_cp >= prev_end || end_cp < trans_off {
                        break;
                    }
                    prev_end = end_cp;
                    let cp = end_cp - trans_off;
                    if cp >= p {
                        cur_p1 = prev[end_cp & WINDOW_MASK];
                        continue;
                    }
                    let d = p - cp;
                    if d >= WINDOW_SIZE {
                        break;
                    }
                    let cp_run = if eff_run == run1 {
                        same[cp & WINDOW_MASK] as usize
                    } else {
                        same_bpp[cp & WINDOW_MASK] as usize
                    };
                    if cp_run >= eff_run
                        && data[cp] == data[p]
                        && data[cp + chain_best] == data[p + chain_best]
                    {
                        let l = match_len_fast(data, cp, p, max_l);
                        if l > chain_best {
                            push_cand(d, l);
                            chain_best = l;
                        }
                    }
                    cur_p1 = prev[end_cp & WINDOW_MASK];
                    t_steps += 1;
                }
            }
        }

        if n_cand == 0 {
            mc_count[rel] = 0;
            continue;
        }

        // Insertion sort `cand` by `d` ascending (on tie, `l` descending)
        for i in 1..n_cand {
            let kd = cand_d[i];
            let kl = cand_l[i];
            let mut j = i;
            while j > 0 && (cand_d[j - 1] > kd || (cand_d[j - 1] == kd && cand_l[j - 1] < kl)) {
                cand_d[j] = cand_d[j - 1];
                cand_l[j] = cand_l[j - 1];
                j -= 1;
            }
            cand_d[j] = kd;
            cand_l[j] = kl;
        }

        // Extract strictly increasing `l` envelope, merging identical distance symbols!
        let mut merged_end = [0u16; 96];
        let mut merged_dist = [0u16; 96];
        let mut nm = 0usize;
        let mut max_so_far = MIN_MATCH - 1;
        for i in 0..n_cand {
            let l = cand_l[i] as usize;
            let d = cand_d[i];
            if l > max_so_far {
                max_so_far = l;
                if nm > 0 {
                    let (ds_prev, _) = dist_sym_only(merged_dist[nm - 1] as usize);
                    let (ds_cur, _) = dist_sym_only(d as usize);
                    if ds_prev == ds_cur {
                        merged_end[nm - 1] = l as u16;
                        merged_dist[nm - 1] = d;
                        continue;
                    }
                }
                merged_end[nm] = l as u16;
                merged_dist[nm] = d;
                nm += 1;
            }
        }

        let base = rel * MAX_SEGS_PER_POS;
        if nm <= MAX_SEGS_PER_POS {
            mc_count[rel] = nm as u8;
            for i in 0..nm {
                mc_end[base + i] = merged_end[i];
                mc_dist[base + i] = merged_dist[i];
            }
        } else {
            mc_count[rel] = MAX_SEGS_PER_POS as u8;
            for i in 0..10 {
                mc_end[base + i] = merged_end[i];
                mc_dist[base + i] = merged_dist[i];
            }
            for i in 0..10 {
                let src = nm - 10 + i;
                mc_end[base + 10 + i] = merged_end[src];
                mc_dist[base + 10 + i] = merged_dist[src];
            }
        }
    }
}

fn fixed_entropy_costs(counts: &[u32], out_costs: &mut [u32]) {
    let mut total = 0u64;
    for &c in counts {
        total += c as u64;
    }
    if total == 0 {
        for x in out_costs.iter_mut() {
            *x = 15 * 256;
        }
        return;
    }
    const FRAC_LOG2: [u32; 16] = [
        0, 22, 43, 63, 82, 100, 118, 134, 150, 165, 179, 193, 207, 220, 232, 244,
    ];
    let log2_q8 = |v: u64| -> u32 {
        if v <= 1 {
            return 0;
        }
        let msb = 63 - v.leading_zeros();
        let frac = if msb >= 4 {
            ((v >> (msb - 4)) & 0xf) as usize
        } else {
            ((v << (4 - msb)) & 0xf) as usize
        };
        msb * 256 + FRAC_LOG2[frac]
    };
    let tot_l2 = log2_q8(total);
    let floor_cost = tot_l2 + 256;
    for i in 0..counts.len() {
        if counts[i] == 0 {
            out_costs[i] = floor_cost;
        } else {
            let cl2 = log2_q8(counts[i] as u64);
            out_costs[i] = tot_l2.saturating_sub(cl2).max(64);
        }
    }
}

unsafe fn zopfli_optimize_block_tokens(
    data: &[u8],
    block_start: usize,
    block_end: usize,
    bpp: usize,
    n_iters: usize,
    out_tok_offset: usize,
) -> (usize, usize) {
    let blen = block_end - block_start;
    if blen == 0 {
        return (0, 10);
    }

    let mc_count = &*(&raw const MC_COUNT);
    let mc_end = &*(&raw const MC_END);
    let mc_dist = &*(&raw const MC_DIST);
    let dp_cost = &mut *(&raw mut DP_COST);
    let dp_len = &mut *(&raw mut DP_LEN);
    let dp_dist = &mut *(&raw mut DP_DIST);
    let blk_litlen = &mut *(&raw mut BLK_LITLEN);
    let blk_dist = &mut *(&raw mut BLK_DIST);
    let best_litlen = &mut *(&raw mut BEST_BLK_LITLEN);
    let best_dist = &mut *(&raw mut BEST_BLK_DIST);
    let scratch = &mut *(&raw mut BLOCK_SCRATCH);

    let mut best_bits = usize::MAX;
    let mut best_n_tok = 0usize;

    // Dual-Basin Zopfli:
    // Basin 0 = Zlib TOO_FAR seed (`l >= 4 || d <= 4096`)
    // Basin 1 = Z_FILTERED literal-rich seed (`l >= 6 || (l >= 4 && d <= 128)`) for smooth photo/shadow blocks!
    let mut run_basin =
        |filtered_seed: bool, max_it: usize, cutoff_after_2: usize, best_bits: &mut usize, best_n_tok: &mut usize| {
            let mut ll_counts = [0u32; 286];
            let mut d_counts = [0u32; 30];
        {
            let mut i = 0usize;
            while i < blen {
                let mc = mc_count[i] as usize;
                let mut picked_l = 0usize;
                let mut picked_d = 0usize;
                if mc > 0 {
                    let base = i * MAX_SEGS_PER_POS;
                    // Pick longest match meeting basin's distance-vs-length filter
                    for k in (0..mc).rev() {
                        let l = mc_end[base + k] as usize;
                        let d = mc_dist[base + k] as usize;
                        let ok = if !filtered_seed {
                            l >= 4 || d <= 4096
                        } else {
                            l >= 7 || (l >= 5 && d <= 512) || (l >= 4 && d <= 64)
                        };
                        if ok {
                            picked_l = l;
                            picked_d = d;
                            break;
                        }
                    }
                }
                if picked_l >= MIN_MATCH {
                    ll_counts[LEN_SYMBOL[picked_l] as usize] += 1;
                    let (ds, _) = dist_sym_only(picked_d);
                    d_counts[ds] += 1;
                    i += picked_l;
                } else {
                    ll_counts[data[block_start + i] as usize] += 1;
                    i += 1;
                }
            }
            ll_counts[256] = 1;
        }

        let mut prev_ll_counts = ll_counts;
        let mut prev_d_counts = d_counts;
        let mut basin_best = usize::MAX;
        let mut basin_best_ll = ll_counts;
        let mut basin_best_d = d_counts;
        let mut stale_iters = 0usize;

        let cont_iters = if max_it > 2 { max_it - 2 } else { max_it };
        let disc_iters = max_it - cont_iters;

        for phase in 0..(cont_iters + disc_iters) {
            let is_disc = phase >= cont_iters;
            let iter = phase;
            let mut ll_cost_q8 = [0u32; 286];
            let mut d_cost_q8 = [0u32; 30];

            if is_disc {
                let src_ll = if phase == cont_iters { &basin_best_ll } else { &ll_counts };
                let src_d = if phase == cont_iters { &basin_best_d } else { &d_counts };
                let mut ll_lens = [0u8; 286];
                let mut d_lens = [0u8; 30];
                build_limited_code_lengths(src_ll, 15, &mut ll_lens);
                build_limited_code_lengths(src_d, 15, &mut d_lens);
                for s in 0..286 {
                    ll_cost_q8[s] = if ll_lens[s] > 0 {
                        (ll_lens[s] as u32) * 256
                    } else {
                        15 * 256 + 128
                    };
                }
                for s in 0..30 {
                    d_cost_q8[s] = if d_lens[s] > 0 {
                        (d_lens[s] as u32) * 256
                    } else {
                        15 * 256 + 128
                    };
                }
            } else {
                if iter >= 4 && stale_iters >= 2 {
                    continue;
                }
                let mut blended_ll = [0u32; 286];
                let mut blended_d = [0u32; 30];
                let shift = if iter == 0 { 0 } else { 1 };
                for s in 0..286 {
                    blended_ll[s] = ll_counts[s] + (prev_ll_counts[s] >> shift) + 1;
                }
                for s in 0..30 {
                    blended_d[s] = d_counts[s] + (prev_d_counts[s] >> shift) + 1;
                }
                blended_ll[256] = 1;
                fixed_entropy_costs(&blended_ll, &mut ll_cost_q8);
                fixed_entropy_costs(&blended_d, &mut d_cost_q8);
            }

            let mut len_total_q8 = [0u64; 259];
            for l in 3..=258 {
                let ls = LEN_SYMBOL[l] as usize;
                len_total_q8[l] = (ll_cost_q8[ls] + (LEN_EXTRA[ls - 257] as u32) * 256) as u64;
            }
            let mut dist_sym_total_q8 = [0u64; 30];
            for ds in 0..30 {
                dist_sym_total_q8[ds] = (d_cost_q8[ds] + (DIST_EXTRA[ds] as u32) * 256) as u64;
            }

            for k in 1..=blen {
                dp_cost[k] = u64::MAX >> 2;
            }
            dp_cost[0] = 0;

            for i in 0..blen {
                let cur_c = dp_cost[i];
                if cur_c >= (u64::MAX >> 3) {
                    continue;
                }
                let lit_c = cur_c + (ll_cost_q8[data[block_start + i] as usize] as u64);
                if lit_c < dp_cost[i + 1] {
                    dp_cost[i + 1] = lit_c;
                    dp_len[i + 1] = 1;
                    dp_dist[i + 1] = 0;
                }

                let mc = mc_count[i] as usize;
                if mc > 0 {
                    let base = i * MAX_SEGS_PER_POS;
                    let d0 = mc_dist[base];
                    if i >= 1
                        && mc == 1
                        && mc_end[base] == 258
                        && mc_count[i - 1] == 1
                        && mc_end[(i - 1) * MAX_SEGS_PER_POS] == 258
                        && mc_dist[(i - 1) * MAX_SEGS_PER_POS] == d0
                    {
                        let (ds, _) = dist_sym_only(d0 as usize);
                        let base_c = cur_c + dist_sym_total_q8[ds];
                        for &l in &[3usize, 4, 10, 18, 34, 66, 130, 257, 258] {
                            let tc = base_c + len_total_q8[l];
                            if tc < dp_cost[i + l] {
                                dp_cost[i + l] = tc;
                                dp_len[i + l] = l as u16;
                                dp_dist[i + l] = d0;
                            }
                        }
                        continue;
                    }

                    let mut prev_end = MIN_MATCH - 1;
                    for m in 0..mc {
                        let seg_e = mc_end[base + m] as usize;
                        let d = mc_dist[base + m];
                        let (ds, _) = dist_sym_only(d as usize);
                        let base_c = cur_c + dist_sym_total_q8[ds];
                        for l in (prev_end + 1)..=seg_e {
                            let tc = base_c + len_total_q8[l];
                            if tc < dp_cost[i + l] {
                                dp_cost[i + l] = tc;
                                dp_len[i + l] = l as u16;
                                dp_dist[i + l] = d;
                            }
                        }
                        prev_end = seg_e;
                    }
                }
            }

            let mut n_tok = 0usize;
            let mut p = blen;
            while p > 0 {
                let l = dp_len[p] as usize;
                let d = dp_dist[p];
                if d == 0 {
                    blk_litlen[n_tok] = data[block_start + p - 1] as u16;
                    blk_dist[n_tok] = 0;
                    p -= 1;
                } else {
                    blk_litlen[n_tok] = l as u16;
                    blk_dist[n_tok] = d;
                    p -= l;
                }
                n_tok += 1;
            }
            blk_litlen[..n_tok].reverse();
            blk_dist[..n_tok].reverse();

            prev_ll_counts = ll_counts;
            prev_d_counts = d_counts;
            ll_counts = [0u32; 286];
            d_counts = [0u32; 30];
            for k in 0..n_tok {
                let d = blk_dist[k] as usize;
                let v = blk_litlen[k] as usize;
                if d == 0 {
                    ll_counts[v] += 1;
                } else {
                    ll_counts[LEN_SYMBOL[v] as usize] += 1;
                    let (ds, _) = dist_sym_only(d);
                    d_counts[ds] += 1;
                }
            }
            ll_counts[256] = 1;

            let mut test_bw = BitWriter::new(scratch);
            write_deflate_block(
                &mut test_bw,
                &data[block_start..block_end],
                blk_litlen,
                blk_dist,
                n_tok,
                false,
            );
            let actual_bits = test_bw.total_bits();
            if actual_bits < basin_best {
                basin_best = actual_bits;
                basin_best_ll = ll_counts;
                basin_best_d = d_counts;
                stale_iters = 0;
            } else {
                stale_iters += 1;
            }
            if actual_bits < *best_bits {
                *best_bits = actual_bits;
                *best_n_tok = n_tok;
                best_litlen[..n_tok].copy_from_slice(&blk_litlen[..n_tok]);
                best_dist[..n_tok].copy_from_slice(&blk_dist[..n_tok]);
            }
            if phase == 1 && basin_best > cutoff_after_2 {
                break;
            }
        }
        basin_best
    };

    let b0_bits = run_basin(false, n_iters, usize::MAX, &mut best_bits, &mut best_n_tok);
    if bpp >= 3 && n_iters >= 3 {
        let cutoff = (b0_bits * 204) / 200;
        let _ = run_basin(true, core::cmp::min(6, n_iters), cutoff, &mut best_bits, &mut best_n_tok);
    }

    let gl_litlen = &mut *(&raw mut GL_LITLEN);
    let gl_dist = &mut *(&raw mut GL_DIST);
    gl_litlen[out_tok_offset..out_tok_offset + best_n_tok]
        .copy_from_slice(&best_litlen[..best_n_tok]);
    gl_dist[out_tok_offset..out_tok_offset + best_n_tok].copy_from_slice(&best_dist[..best_n_tok]);
    (best_n_tok, best_bits)
}

#[no_mangle]
pub unsafe extern "C" fn estimate_raw_bytes(raw_len: usize, bpp: usize, stride_plus_1: usize) -> usize {
    let raw = core::slice::from_raw_parts(&raw const IN_BUF as *const u8, raw_len);
    let n_tok = fast_lazy_lz77(raw, bpp, stride_plus_1, 48);
    let mut boundaries = [0usize; 32];
    let nb = split_blocks_lz(n_tok, raw_len, 12, &mut boundaries);
    let gl_pos = &*(&raw const GL_POS);
    let mut total_bits = 0usize;
    let mut t0 = 0usize;
    for b in 0..nb {
        let bend = boundaries[b + 1];
        let mut lo = t0;
        let mut hi = n_tok;
        while lo < hi {
            let mid = (lo + hi) >> 1;
            if (gl_pos[mid] as usize) < bend {
                lo = mid + 1;
            } else {
                hi = mid;
            }
        }
        let t1 = lo;
        if t1 > t0 {
            let mut ll = [0u32; 286];
            let mut dd = [0u32; 30];
            count_gl_range(t0, t1, &mut ll, &mut dd);
            total_bits += estimate_block_bits(&ll, &dd);
        }
        t0 = t1;
    }
    6 + (total_bits + 7) / 8
}

unsafe fn score_filter_window(
    out_raw: &[u8],
    at: usize,
    eval_end: usize,
    bpp: usize,
    rb: usize,
    ll_cost: &[u32; 286],
    d_cost: &[u32; 30],
) -> u64 {
    let head = &*(&raw const HEAD);
    let prev_tab = &*(&raw const PREV);
    let head4 = &*(&raw const HEAD4);
    let prev4_tab = &*(&raw const PREV4);

    let mut win_h3 = [u32::MAX; 4096];
    let mut win_h4 = [u32::MAX; 4096];
    let mut score = 0u64;
    let mut p = at;

    while p < eval_end {
        let max_l = core::cmp::min(MAX_MATCH, eval_end - p);
        let mut bl = 0usize;
        let mut bd = 0usize;

        if max_l >= MIN_MATCH {
            if p > 0 && out_raw[p - 1] == out_raw[p] {
                let l = match_len_fast(out_raw, p - 1, p, max_l);
                if l >= MIN_MATCH {
                    bl = l;
                    bd = 1;
                }
            }
            if bpp > 1 && bl < max_l && p >= bpp && out_raw[p - bpp] == out_raw[p] {
                let l = match_len_fast(out_raw, p - bpp, p, max_l);
                if l >= MIN_MATCH && l > bl {
                    bl = l;
                    bd = bpp;
                }
            }
            if bl < max_l && p >= rb && rb <= WINDOW_SIZE {
                let cp = p - rb;
                if out_raw[cp] == out_raw[p]
                    && out_raw[cp + 1] == out_raw[p + 1]
                    && out_raw[cp + 2] == out_raw[p + 2]
                {
                    let l = 3 + match_len_fast(out_raw, cp + 3, p + 3, max_l - 3);
                    if l > bl {
                        bl = l;
                        bd = rb;
                    }
                }
            }

            let h3 = hash3(&out_raw[..eval_end], p);
            let h4 = hash4(&out_raw[..eval_end], p);

            if bl < max_l {
                let w3 = win_h3[h3 & 4095];
                if w3 != u32::MAX {
                    let cp = w3 as usize;
                    if cp >= at && cp < p && p - cp <= WINDOW_SIZE && out_raw[cp] == out_raw[p] {
                        let l = match_len_fast(out_raw, cp, p, max_l);
                        if l >= MIN_MATCH && l > bl {
                            bl = l;
                            bd = p - cp;
                        }
                    }
                }
            }
            if max_l >= 4 && bl < max_l {
                let w4 = win_h4[h4 & 4095];
                if w4 != u32::MAX {
                    let cp = w4 as usize;
                    if cp >= at && cp < p && p - cp <= WINDOW_SIZE && out_raw[cp] == out_raw[p] {
                        let l = match_len_fast(out_raw, cp, p, max_l);
                        if l >= 4 && l > bl {
                            bl = l;
                            bd = p - cp;
                        }
                    }
                }
            }

            if bl < max_l {
                let mut hp1 = head[h3];
                let mut steps = 0usize;
                let mut prev_cp = p;
                while hp1 > 0 && steps < 6 && bl < max_l {
                    let cp = (hp1 - 1) as usize;
                    if cp >= prev_cp {
                        break;
                    }
                    prev_cp = cp;
                    if cp >= at {
                        hp1 = prev_tab[cp & WINDOW_MASK];
                        continue;
                    }
                    if p - cp >= WINDOW_SIZE {
                        break;
                    }
                    if out_raw[cp] == out_raw[p] && (bl == 0 || out_raw[cp + bl] == out_raw[p + bl]) {
                        let l = match_len_fast(out_raw, cp, p, max_l);
                        if l >= MIN_MATCH && l > bl {
                            bl = l;
                            bd = p - cp;
                        }
                    }
                    hp1 = prev_tab[cp & WINDOW_MASK];
                    steps += 1;
                }
            }

            if max_l >= 4 && bl < max_l {
                let mut hp4 = head4[h4];
                let mut s4 = 0usize;
                let mut p4 = p;
                while hp4 > 0 && s4 < 10 && bl < max_l {
                    let cp = (hp4 - 1) as usize;
                    if cp >= p4 {
                        break;
                    }
                    p4 = cp;
                    if cp >= at {
                        hp4 = prev4_tab[cp & WINDOW_MASK];
                        continue;
                    }
                    if p - cp >= WINDOW_SIZE {
                        break;
                    }
                    if out_raw[cp] == out_raw[p] && (bl == 0 || out_raw[cp + bl] == out_raw[p + bl]) {
                        let l = match_len_fast(out_raw, cp, p, max_l);
                        if l >= 4 && l > bl {
                            bl = l;
                            bd = p - cp;
                        }
                    }
                    hp4 = prev4_tab[cp & WINDOW_MASK];
                    s4 += 1;
                }
            }

            win_h3[h3 & 4095] = p as u32;
            if max_l >= 4 {
                win_h4[h4 & 4095] = p as u32;
            }
        }

        if bl >= MIN_MATCH && !(bl == 3 && bd > 4096) {
            for k in 1..core::cmp::min(bl, 6) {
                if p + k + 3 < eval_end {
                    win_h3[hash3(&out_raw[..eval_end], p + k) & 4095] = (p + k) as u32;
                    win_h4[hash4(&out_raw[..eval_end], p + k) & 4095] = (p + k) as u32;
                }
            }
            let ls = LEN_SYMBOL[bl] as usize;
            let (ds, deb) = dist_sym_only(bd);
            score += (ll_cost[ls] as u64)
                + (LEN_EXTRA[ls - 257] as u64) * 256
                + (d_cost[ds] as u64)
                + (deb as u64) * 256;
            p += bl;
        } else {
            score += ll_cost[out_raw[p] as usize] as u64;
            p += 1;
        }
    }
    score
}

#[no_mangle]
pub unsafe extern "C" fn polish_raw_filters(width: usize, height: usize, bpp: usize) -> usize {
    let stride = width * bpp;
    let rb = stride + 1;
    let raw_len = height * rb;
    let samples = core::slice::from_raw_parts(&raw const WORK_SAMPLES as *const u8, height * stride);
    let in_raw = core::slice::from_raw_parts(&raw const IN_BUF as *const u8, raw_len);
    let out_raw = core::slice::from_raw_parts_mut(&raw mut OUT_BUF as *mut u8, raw_len);
    let scratch = &mut *(&raw mut BLOCK_SCRATCH);

    out_raw.copy_from_slice(in_raw);

    let scales: &[(usize, usize)] = if bpp >= 3 { &[(3, 1), (1, 1)] } else { &[(4, 2), (1, 1)] };
    for &(band_h, look_rows) in scales {
        let n_tok = fast_lazy_lz77(out_raw, bpp, rb, 20);
        let gl_pos = &*(&raw const GL_POS);

        let mut sec_ll_cost = [[8 * 256u32; 286]; 16];
        let mut sec_d_cost = [[5 * 256u32; 30]; 16];
        let mut t0 = 0usize;
        for q in 0..16 {
            let q_end_byte = if q == 15 { raw_len } else { ((height * (q + 1)) / 16) * rb };
            let mut lo = t0;
            let mut hi = n_tok;
            while lo < hi {
                let mid = (lo + hi) >> 1;
                if (gl_pos[mid] as usize) < q_end_byte {
                    lo = mid + 1;
                } else {
                    hi = mid;
                }
            }
            let t1 = lo;
            if t1 > t0 {
                let mut ll = [0u32; 286];
                let mut dd = [0u32; 30];
                count_gl_range(t0, t1, &mut ll, &mut dd);
                let mut ll_lens = [0u8; 286];
                let mut d_lens = [0u8; 30];
                build_limited_code_lengths(&ll, 15, &mut ll_lens);
                build_limited_code_lengths(&dd, 15, &mut d_lens);
                for s in 0..286 {
                    sec_ll_cost[q][s] = if ll_lens[s] > 0 {
                        (ll_lens[s] as u32) * 256
                    } else {
                        15 * 256 + 128
                    };
                }
                for s in 0..30 {
                    sec_d_cost[q][s] = if d_lens[s] > 0 {
                        (d_lens[s] as u32) * 256
                    } else {
                        15 * 256 + 128
                    };
                }
            }
            t0 = t1;
        }

        reset_lz_hash();
        let mut y0 = 0usize;
        while y0 < height {
            let y1 = core::cmp::min(height, y0 + band_h);
            let band_bytes = (y1 - y0) * rb;
            let at = y0 * rb;
            let eval_end = core::cmp::min(height, y1 + look_rows) * rb;
            let q = core::cmp::min(15, (y0 * 16) / height.max(1));

            scratch[..band_bytes].copy_from_slice(&out_raw[at..at + band_bytes]);
            let mut best_score = score_filter_window(
                out_raw,
                at,
                eval_end,
                bpp,
                rb,
                &sec_ll_cost[q],
                &sec_d_cost[q],
            );
            let mut best_t: i32 = -1;

            for t in 0..5u8 {
                let mut all_same = true;
                for r in 0..(y1 - y0) {
                    if scratch[r * rb] != t {
                        all_same = false;
                        break;
                    }
                }
                if all_same {
                    continue;
                }
                for y in y0..y1 {
                    let row_at = y * rb;
                    out_raw[row_at] = t;
                    filter_row_slice(
                        t,
                        &samples[y * stride..(y + 1) * stride],
                        if y > 0 {
                            Some(&samples[(y - 1) * stride..y * stride])
                        } else {
                            None
                        },
                        bpp,
                        &mut out_raw[row_at + 1..row_at + rb],
                    );
                }
                let sc = score_filter_window(
                    out_raw,
                    at,
                    eval_end,
                    bpp,
                    rb,
                    &sec_ll_cost[q],
                    &sec_d_cost[q],
                );
                if sc < best_score {
                    best_score = sc;
                    best_t = t as i32;
                }
            }

            if best_t >= 0 {
                let ft = best_t as u8;
                for y in y0..y1 {
                    let row_at = y * rb;
                    out_raw[row_at] = ft;
                    filter_row_slice(
                        ft,
                        &samples[y * stride..(y + 1) * stride],
                        if y > 0 {
                            Some(&samples[(y - 1) * stride..y * stride])
                        } else {
                            None
                        },
                        bpp,
                        &mut out_raw[row_at + 1..row_at + rb],
                    );
                }
            } else {
                out_raw[at..at + band_bytes].copy_from_slice(&scratch[..band_bytes]);
            }

            let commit_end = y1 * rb;
            for p in at..commit_end {
                update_lz_hash_bpp(&out_raw[..commit_end], p, bpp);
            }
            y0 = y1;
        }
    }
    raw_len
}

#[no_mangle]
pub unsafe extern "C" fn zopfli_compress_raw(
    raw_len: usize,
    bpp: usize,
    stride_plus_1: usize,
    effort_scale: usize,
) -> usize {
    let raw = core::slice::from_raw_parts(&raw const IN_BUF as *const u8, raw_len);
    let n_tok_init = fast_lazy_lz77(raw, bpp, stride_plus_1, if effort_scale >= 2 { 32 } else { 64 });

    let mut boundaries = [0usize; 32];
    let max_blocks = if raw_len <= 1_000_000 { 16 } else { 24 };
    let num_blocks = split_blocks_lz(n_tok_init, raw_len, max_blocks, &mut boundaries);

    let (base_chain, base_iters) = if raw_len <= 1_000_000 {
        (240usize, 8usize)
    } else if raw_len <= 2_800_000 {
        (152usize, 6usize)
    } else {
        (112usize, 5usize)
    };
    let (max_chain_dp, n_iters) = if effort_scale == 0 {
        (base_chain, base_iters)
    } else if effort_scale == 1 {
        ((base_chain * 2) / 3, 3usize)
    } else {
        (base_chain / 2, 2usize)
    };

    reset_lz_hash();
    let mut blk_tok_start = [0usize; 32];
    let mut blk_tok_len = [0usize; 32];
    let mut blk_bits = [0usize; 32];
    let mut cur_tok_off = 0usize;

    for b in 0..num_blocks {
        let b_start = boundaries[b];
        let b_end = boundaries[b + 1];
        populate_block_match_cache(raw, b_start, b_end, bpp, stride_plus_1, max_chain_dp);
        let (nt, bits) = zopfli_optimize_block_tokens(raw, b_start, b_end, bpp, n_iters, cur_tok_off);
        blk_tok_start[b] = cur_tok_off;
        blk_tok_len[b] = nt;
        blk_bits[b] = bits;
        cur_tok_off += nt;
    }

    let gl_litlen = &*(&raw const GL_LITLEN);
    let gl_dist = &*(&raw const GL_DIST);
    let scratch = &mut *(&raw mut BLOCK_SCRATCH);

    let mut active_b_start = [0usize; 32];
    let mut active_b_end = [0usize; 32];
    let mut active_t_start = [0usize; 32];
    let mut active_t_end = [0usize; 32];
    let mut active_bits = [0usize; 32];
    for b in 0..num_blocks {
        active_b_start[b] = boundaries[b];
        active_b_end[b] = boundaries[b + 1];
        active_t_start[b] = blk_tok_start[b];
        active_t_end[b] = blk_tok_start[b] + blk_tok_len[b];
        active_bits[b] = blk_bits[b];
    }
    let mut n_act = num_blocks;

    let mut merged_any = true;
    while merged_any && n_act > 1 {
        merged_any = false;
        let mut b = 0usize;
        while b + 1 < n_act {
            let comb_raw_len = active_b_end[b + 1] - active_b_start[b];
            if comb_raw_len <= MAX_BLOCK {
                let ts = active_t_start[b];
                let te = active_t_end[b + 1];
                let mut test_bw = BitWriter::new(scratch);
                write_deflate_block(
                    &mut test_bw,
                    &raw[active_b_start[b]..active_b_end[b + 1]],
                    &gl_litlen[ts..te],
                    &gl_dist[ts..te],
                    te - ts,
                    false,
                );
                let m_bits = test_bw.total_bits();
                if m_bits < active_bits[b] + active_bits[b + 1] {
                    active_b_end[b] = active_b_end[b + 1];
                    active_t_end[b] = te;
                    active_bits[b] = m_bits;
                    for k in (b + 1)..(n_act - 1) {
                        active_b_start[k] = active_b_start[k + 1];
                        active_b_end[k] = active_b_end[k + 1];
                        active_t_start[k] = active_t_start[k + 1];
                        active_t_end[k] = active_t_end[k + 1];
                        active_bits[k] = active_bits[k + 1];
                    }
                    n_act -= 1;
                    merged_any = true;
                    continue;
                }
            }
            b += 1;
        }
    }

    let out = core::slice::from_raw_parts_mut(&raw mut OUT_BUF as *mut u8, MAX_OUT);
    out[0] = 0x78;
    out[1] = 0xda;
    let mut bw = BitWriter::new(&mut out[2..]);
    for b in 0..n_act {
        let ts = active_t_start[b];
        let te = active_t_end[b];
        write_deflate_block(
            &mut bw,
            &raw[active_b_start[b]..active_b_end[b]],
            &gl_litlen[ts..te],
            &gl_dist[ts..te],
            te - ts,
            b + 1 == n_act,
        );
    }
    bw.flush_align();
    let zpos = 2 + bw.byte_pos;
    let ad = adler32(raw);
    out[zpos] = (ad >> 24) as u8;
    out[zpos + 1] = (ad >> 16) as u8;
    out[zpos + 2] = (ad >> 8) as u8;
    out[zpos + 3] = ad as u8;
    zpos + 4
}
