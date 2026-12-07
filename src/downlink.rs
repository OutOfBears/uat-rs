//! Downlink (aircraft, TIS-B, ADS-R) message decoding.

pub const BASE40: &[u8; 40] = b"0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ  ..";

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AltitudeKind {
    Barometric,
    Geometric,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Altitude {
    pub feet: i32,
    pub kind: AltitudeKind,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Velocity {
    pub ground_speed: u32,
    pub track: u32,
    pub vertical_rate: Option<i32>,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ModeStatus {
    pub emitter_category: u8,
    pub callsign: Option<String>,
    pub squawk: Option<String>,
    pub emergency: u8,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Downlink {
    pub payload_type: u8,
    pub qualifier: u8,
    pub address: u32,
    pub position: Option<(f64, f64)>,
    pub altitude: Option<Altitude>,
    pub on_ground: bool,
    pub velocity: Option<Velocity>,
    pub mode_status: Option<ModeStatus>,
}

impl Downlink {
    pub fn emergency(&self) -> Option<&'static str> {
        self.mode_status
            .as_ref()
            .and_then(|m| emergency_name(m.emergency))
    }
}

pub fn qualifier_name(q: u8) -> &'static str {
    match q {
        0 => "ADS-B",
        1 => "ADS-B (self-assigned)",
        2 => "TIS-B",
        3 => "TIS-B (track id)",
        4 => "surface vehicle",
        5 => "fixed beacon",
        6 => "ADS-R",
        _ => "reserved",
    }
}

pub fn emergency_name(code: u8) -> Option<&'static str> {
    Some(match code {
        0 => return None,
        1 => "general emergency",
        2 => "medical",
        3 => "minimum fuel",
        4 => "no comms",
        5 => "unlawful interference",
        6 => "downed aircraft",
        _ => "reserved",
    })
}

pub fn decode(f: &[u8]) -> Option<Downlink> {
    if f.len() < 18 {
        return None;
    }

    let b = |i: usize| f[i] as u32;
    let payload_type = f[0] >> 3;

    let qualifier = f[0] & 7;
    let address = (b(1) << 16) | (b(2) << 8) | b(3);

    let raw_lat = (b(4) << 15) | (b(5) << 7) | (b(6) >> 1);
    let raw_lon = ((b(6) & 1) << 23) | (b(7) << 15) | (b(8) << 7) | (b(9) >> 1);

    let nic = f[11] & 0x0F;
    let position = (nic != 0 || raw_lat != 0 || raw_lon != 0).then(|| {
        let lat = raw_lat as f64 * 360.0 / 16_777_216.0;
        let lon = raw_lon as f64 * 360.0 / 16_777_216.0;
        (
            if lat > 90.0 { lat - 180.0 } else { lat },
            if lon > 180.0 { lon - 360.0 } else { lon },
        )
    });

    let raw_alt = (b(10) << 4) | (b(11) >> 4);
    let altitude = (raw_alt != 0).then(|| Altitude {
        feet: (raw_alt as i32 - 1) * 25 - 1000,
        kind: if f[9] & 1 != 0 {
            AltitudeKind::Geometric
        } else {
            AltitudeKind::Barometric
        },
    });

    let air_ground = (f[12] >> 6) & 3;
    let raw_ns = ((b(12) & 0x1F) << 6) | (b(13) >> 2);
    let raw_ew = ((b(13) & 0x03) << 9) | (b(14) << 1) | (b(15) >> 7);

    let mut velocity = None;

    if air_ground <= 1 && raw_ns & 0x3FF != 0 && raw_ew & 0x3FF != 0 {
        let scale = if air_ground == 1 { 4 } else { 1 };
        let signed = |raw: u32| {
            let v = ((raw & 0x3FF) as i32 - 1) * scale;
            if raw & 0x400 != 0 { -v } else { v }
        };

        let (ns, ew) = (signed(raw_ns) as f64, signed(raw_ew) as f64);
        let raw_vv = ((b(15) & 0x7F) << 4) | (b(16) >> 4);
        let vertical_rate = (raw_vv & 0x1FF != 0).then(|| {
            let v = ((raw_vv & 0x1FF) as i32 - 1) * 64;
            if raw_vv & 0x200 != 0 { -v } else { v }
        });

        velocity = Some(Velocity {
            ground_speed: ns.hypot(ew).round() as u32,
            track: (ew.atan2(ns).to_degrees().rem_euclid(360.0).round() as u32) % 360,
            vertical_rate,
        });
    }

    let mode_status = (matches!(payload_type, 1 | 3) && f.len() >= 34).then(|| {
        let r1 = (b(17) << 8) | b(18);
        let r2 = (b(19) << 8) | b(20);
        let r3 = (b(21) << 8) | b(22);
        let codes = [
            (r1 / 40) % 40,
            r1 % 40,
            (r2 / 1600) % 40,
            (r2 / 40) % 40,
            r2 % 40,
            (r3 / 1600) % 40,
            (r3 / 40) % 40,
            r3 % 40,
        ];

        let text: String = codes.iter().map(|&c| BASE40[c as usize] as char).collect();
        let text = text.trim().to_string();
        let is_callsign = f[26] & 0x02 != 0;

        ModeStatus {
            emitter_category: ((r1 / 1600) % 40) as u8,
            squawk: (!is_callsign && !text.is_empty()).then(|| text.chars().take(4).collect()),
            callsign: is_callsign.then_some(text),
            emergency: (f[23] >> 5) & 7,
        }
    });

    Some(Downlink {
        payload_type,
        qualifier,
        address,
        position,
        altitude,
        on_ground: air_ground == 2,
        velocity,
        mode_status,
    })
}
