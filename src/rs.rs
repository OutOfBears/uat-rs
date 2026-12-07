//! Reed-Solomon coding over GF(256) as used by UAT.

const POLY: u16 = 0x187;
const FCR: i32 = 120;

struct Tables {
    exp: [u8; 512],
    log: [u8; 256],
}

const fn build_tables() -> Tables {
    let mut exp = [0u8; 512];
    let mut log = [0u8; 256];

    let mut x: u16 = 1;
    let mut i = 0;

    while i < 255 {
        exp[i] = x as u8;
        log[x as usize] = i as u8;
        x <<= 1;

        if x & 0x100 != 0 {
            x ^= POLY;
        }

        i += 1;
    }

    while i < 512 {
        exp[i] = exp[i - 255];
        i += 1;
    }
    Tables { exp, log }
}

static GF: Tables = build_tables();

pub fn mul(a: u8, b: u8) -> u8 {
    if a == 0 || b == 0 {
        return 0;
    }

    GF.exp[GF.log[a as usize] as usize + GF.log[b as usize] as usize]
}

pub fn div(a: u8, b: u8) -> u8 {
    assert!(b != 0, "division by zero in GF(256)");
    if a == 0 {
        return 0;
    }

    let e = GF.log[a as usize] as i32 - GF.log[b as usize] as i32;
    GF.exp[e.rem_euclid(255) as usize]
}

pub fn pow(e: i32) -> u8 {
    GF.exp[e.rem_euclid(255) as usize]
}

fn eval_hi(p: &[u8], x: u8) -> u8 {
    p.iter().fold(0, |y, &c| mul(y, x) ^ c)
}

fn eval_lo(p: &[u8], x: u8) -> u8 {
    p.iter().rev().fold(0, |y, &c| mul(y, x) ^ c)
}

pub fn generator(nroots: usize) -> Vec<u8> {
    let mut g = vec![1u8];

    for i in 0..nroots {
        let root = pow(FCR + i as i32);
        let mut next = vec![0u8; g.len() + 1];

        for (j, &c) in g.iter().enumerate() {
            next[j] ^= c;
            next[j + 1] ^= mul(c, root);
        }

        g = next;
    }

    g
}

pub fn encode(data: &[u8], nroots: usize) -> Vec<u8> {
    let g = generator(nroots);

    let mut rem = data.to_vec();
    rem.resize(data.len() + nroots, 0);

    for i in 0..data.len() {
        let coef = rem[i];
        if coef != 0 {
            for j in 1..g.len() {
                rem[i + j] ^= mul(g[j], coef);
            }
        }
    }

    rem[..data.len()].copy_from_slice(data);
    rem
}

pub fn decode(block: &mut [u8], nroots: usize) -> Option<usize> {
    let n = block.len();
    if n <= nroots || n > 255 {
        return None;
    }

    let synd: Vec<u8> = (0..nroots)
        .map(|j| eval_hi(block, pow(FCR + j as i32)))
        .collect();

    if synd.iter().all(|&s| s == 0) {
        return Some(0);
    }

    let mut lam = vec![1u8];
    let mut prev = vec![1u8];
    let (mut l, mut m, mut b) = (0usize, 1usize, 1u8);

    for k in 0..nroots {
        let mut d = synd[k];

        for i in 1..=l.min(lam.len() - 1) {
            d ^= mul(lam[i], synd[k - i]);
        }

        if d == 0 {
            m += 1;
            continue;
        }

        let coef = div(d, b);
        let mut next = vec![0u8; lam.len().max(prev.len() + m)];

        for (i, &v) in lam.iter().enumerate() {
            next[i] ^= v;
        }

        for (i, &v) in prev.iter().enumerate() {
            next[i + m] ^= mul(coef, v);
        }

        if 2 * l <= k {
            prev = std::mem::replace(&mut lam, next);
            l = k + 1 - l;
            b = d;
            m = 1;
        } else {
            lam = next;
            m += 1;
        }
    }

    while lam.len() > 1 && *lam.last().unwrap() == 0 {
        lam.pop();
    }

    if lam.len() - 1 != l || 2 * l > nroots {
        return None;
    }

    let mut omega = vec![0u8; nroots];
    for (i, &s) in synd.iter().enumerate() {
        for (j, &lv) in lam.iter().enumerate() {
            if i + j < nroots {
                omega[i + j] ^= mul(s, lv);
            }
        }
    }

    let dlam: Vec<u8> = (1..lam.len())
        .map(|i| if i % 2 == 1 { lam[i] } else { 0 })
        .collect();

    let mut fixes = Vec::with_capacity(l);

    for idx in 0..n {
        let p = (n - 1 - idx) as i32;
        let xinv = pow(-p);

        if eval_lo(&lam, xinv) != 0 {
            continue;
        }

        let den = eval_lo(&dlam, xinv);
        if den == 0 {
            return None;
        }

        let mag = mul(pow(p * (1 - FCR)), div(eval_lo(&omega, xinv), den));
        fixes.push((idx, mag));
    }

    if fixes.len() != l {
        return None;
    }

    for &(idx, mag) in &fixes {
        block[idx] ^= mag;
    }

    if (0..nroots).any(|j| eval_hi(block, pow(FCR + j as i32)) != 0) {
        for &(idx, mag) in &fixes {
            block[idx] ^= mag;
        }

        return None;
    }

    Some(fixes.len())
}
