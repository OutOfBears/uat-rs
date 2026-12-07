//! Uplink (ground station, FIS-B) decoding: station position, the products in
//! each information frame, and text products (METAR/TAF) in DLAC encoding.

pub const DLAC: &[u8; 64] =
    b"\x03ABCDEFGHIJKLMNOPQRSTUVWXYZ\x1a\t\x1e\n| !\"#$%&'()*+,-./0123456789:;<=>?";

pub const PRODUCT_TEXT: u16 = 413;

#[derive(Clone, Debug, PartialEq)]
pub struct Uplink {
    pub position: (f64, f64),
    pub products: Vec<u16>,
    pub texts: Vec<String>,
}

pub fn product_name(id: u16) -> Option<&'static str> {
    Some(match id {
        8 => "NOTAM",
        11 => "AIRMET",
        12 => "SIGMET",
        13 => "SUA status",
        63 => "regional NEXRAD",
        64 => "CONUS NEXRAD",
        PRODUCT_TEXT => "text (METAR/TAF/PIREP)",
        _ => return None,
    })
}

pub fn dlac_text(b: &[u8]) -> String {
    let mut out = String::new();

    for &[b0, b1, b2] in b.as_chunks::<3>().0 {
        let v = ((b0 as u32) << 16) | ((b1 as u32) << 8) | b2 as u32;

        for shift in [18, 12, 6, 0] {
            match DLAC[((v >> shift) & 0x3F) as usize] {
                0x03 => return out,
                0x1e => out.push('\n'),
                b'\t' => out.push(' '),
                0x1a => {}
                ch => out.push(ch as char),
            }
        }
    }
    out
}

pub fn dlac_encode(text: &str) -> Vec<u8> {
    let mut codes: Vec<u32> = text
        .bytes()
        .filter_map(|ch| {
            let ch = if ch == b'\n' {
                0x1e
            } else {
                ch.to_ascii_uppercase()
            };
            DLAC.iter()
                .skip(1)
                .position(|&d| d == ch)
                .map(|i| i as u32 + 1)
        })
        .collect();

    codes.push(0);

    while !codes.len().is_multiple_of(4) {
        codes.push(0);
    }

    codes
        .as_chunks::<4>()
        .0
        .iter()
        .flat_map(|&[c0, c1, c2, c3]| {
            let v = (c0 << 18) | (c1 << 12) | (c2 << 6) | c3;
            [(v >> 16) as u8, (v >> 8) as u8, v as u8]
        })
        .collect()
}

pub fn decode(f: &[u8]) -> Option<Uplink> {
    if f.len() < 8 {
        return None;
    }

    let b = |i: usize| f[i] as u32;

    let raw_lat = (b(0) << 15) | (b(1) << 7) | (b(2) >> 1);
    let raw_lon = ((b(2) & 1) << 23) | (b(3) << 15) | (b(4) << 7) | (b(5) >> 1);

    let lat = raw_lat as f64 * 360.0 / 16_777_216.0;
    let lon = raw_lon as f64 * 360.0 / 16_777_216.0;

    let mut u = Uplink {
        position: (
            if lat > 90.0 { lat - 180.0 } else { lat },
            if lon > 180.0 { lon - 360.0 } else { lon },
        ),
        products: Vec::new(),
        texts: Vec::new(),
    };

    let mut p = 8;
    while p + 2 <= f.len() {
        let length = ((f[p] as usize) << 1) | (f[p + 1] as usize >> 7);
        let frame_type = f[p + 1] & 0x0F;

        if length == 0 || p + 2 + length > f.len() {
            break;
        }

        let d = &f[p + 2..p + 2 + length];
        if frame_type == 0 && d.len() >= 4 {
            let product = (((d[0] & 0x1F) as u16) << 6) | (d[1] >> 2) as u16;
            u.products.push(product);

            let a_flag = d[0] & 0x40 != 0;
            let g_flag = d[0] & 0x20 != 0;

            let segmented = d[1] & 0x02 != 0;
            let time_option = ((d[1] & 1) << 1) | (d[2] >> 7);
            let header = match time_option {
                0 => 4,
                1 | 2 => 5,
                _ => 6,
            };

            if product == PRODUCT_TEXT && !(a_flag || g_flag || segmented) && d.len() > header {
                let text = dlac_text(&d[header..]);
                let text = text.trim();

                if !text.is_empty() {
                    u.texts.push(text.to_string());
                }
            }
        }

        p += 2 + length;
    }

    Some(u)
}
