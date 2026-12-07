use crate::downlink::{self, AltitudeKind, BASE40};
use crate::synth::{self, downlink_bits, modulate, uplink_bits};
use crate::uplink::{self, PRODUCT_TEXT};
use crate::{Demodulator, Frame, FrameKind, Iq, SYNC_BITS, rs};

struct Rng(u64);

impl Rng {
    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }

    fn below(&mut self, n: usize) -> usize {
        (self.next() % n as u64) as usize
    }

    fn byte(&mut self) -> u8 {
        self.next() as u8
    }

    fn nonzero_byte(&mut self) -> u8 {
        1 + self.below(255) as u8
    }

    fn bytes(&mut self, n: usize) -> Vec<u8> {
        (0..n).map(|_| self.byte()).collect()
    }

    fn positions(&mut self, len: usize, n: usize) -> Vec<usize> {
        let mut out = Vec::new();

        while out.len() < n {
            let p = self.below(len);

            if !out.contains(&p) {
                out.push(p);
            }
        }

        out
    }
    fn normal(&mut self) -> f32 {
        let u1 = (self.next() >> 11) as f64 / (1u64 << 53) as f64 + 1e-12;
        let u2 = (self.next() >> 11) as f64 / (1u64 << 53) as f64;

        ((-2.0 * u1.ln()).sqrt() * (2.0 * std::f64::consts::PI * u2).cos()) as f32
    }
}

fn add_noise(sig: &mut [Iq], sigma: f32, rng: &mut Rng) {
    for s in sig {
        s.re += rng.normal() * sigma;
        s.im += rng.normal() * sigma;
    }
}

fn gap(n: usize) -> Vec<Iq> {
    vec![Iq::default(); n]
}

fn corrupt_byte(bits: &mut [u8], byte: usize, bit: usize) {
    bits[SYNC_BITS + byte * 8 + bit] ^= 1;
}

fn run(sig: &[Iq], chunk: usize) -> (Vec<Frame>, Demodulator) {
    let mut d = Demodulator::new();
    let mut frames = Vec::new();

    for c in sig.chunks(chunk) {
        frames.extend(d.feed(c));
    }

    frames.extend(d.finish());
    (frames, d)
}

fn hex(s: &str) -> Vec<u8> {
    (0..s.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap())
        .collect()
}

#[derive(Clone)]
struct Tx {
    payload_type: u8,
    qualifier: u8,
    address: u32,
    lat: f64,
    lon: f64,
    nic: u8,
    geometric: bool,
    alt_ft: Option<i32>,
    air_ground: u8,
    ns: i32,
    ew: i32,
    vv_fpm: i32,
    category: u32,
    ident: &'static str,
    callsign_flag: bool,
    emergency: u8,
}

impl Default for Tx {
    fn default() -> Self {
        Tx {
            payload_type: 1,
            qualifier: 0,
            address: 0xA1B2C3,
            lat: 42.3601,
            lon: -71.0589,
            nic: 8,
            geometric: false,
            alt_ft: Some(4500),
            air_ground: 0,
            ns: 100,
            ew: 50,
            vv_fpm: 0,
            category: 1,
            ident: "N123AB",
            callsign_flag: true,
            emergency: 0,
        }
    }
}

fn raw_angle(deg: f64, wrap: f64) -> u32 {
    let d = if deg < 0.0 { deg + wrap } else { deg };
    (d * 16_777_216.0 / 360.0).round() as u32
}

fn signed11(v: i32, scale: i32) -> u32 {
    if v == 0 {
        return 0;
    }
    let mag = (v.unsigned_abs() as i32 / scale + 1) as u32;
    if v < 0 { 0x400 | mag } else { mag }
}

impl Tx {
    fn bytes(&self) -> Vec<u8> {
        let len = if self.payload_type == 0 { 18 } else { 34 };
        let mut f = vec![0u8; len];

        f[0] = (self.payload_type << 3) | self.qualifier;
        f[1..4].copy_from_slice(&self.address.to_be_bytes()[1..]);

        let (rl, rn) = if self.lat == 0.0 && self.lon == 0.0 {
            (0, 0)
        } else {
            (raw_angle(self.lat, 180.0), raw_angle(self.lon, 360.0))
        };

        f[4] = (rl >> 15) as u8;
        f[5] = (rl >> 7) as u8;
        f[6] = (((rl & 0x7F) << 1) | ((rn >> 23) & 1)) as u8;
        f[7] = (rn >> 15) as u8;
        f[8] = (rn >> 7) as u8;
        f[9] = (((rn & 0x7F) << 1) as u8) | self.geometric as u8;

        let ra = self.alt_ft.map_or(0, |ft| ((ft + 1000) / 25 + 1) as u32);
        f[10] = (ra >> 4) as u8;
        f[11] = (((ra & 0xF) << 4) as u8) | self.nic;

        let scale = if self.air_ground == 1 { 4 } else { 1 };
        let ns = signed11(self.ns, scale);
        let ew = signed11(self.ew, scale);

        let vv = signed11(self.vv_fpm, 64) & 0x7FF;
        let vv = if self.vv_fpm < 0 {
            (vv & 0x1FF) | 0x200
        } else {
            vv
        };

        f[12] = (self.air_ground << 6) | ((ns >> 6) & 0x1F) as u8;
        f[13] = (((ns & 0x3F) << 2) | ((ew >> 9) & 3)) as u8;

        f[14] = (ew >> 1) as u8;
        f[15] = (((ew & 1) << 7) | ((vv >> 4) & 0x7F)) as u8;
        f[16] = ((vv & 0xF) << 4) as u8;

        if len == 34 {
            let mut padded = format!("{:<8}", self.ident).into_bytes();
            padded.truncate(8);

            let c: Vec<u32> = padded
                .iter()
                .map(|ch| BASE40.iter().position(|b| b == ch).unwrap() as u32)
                .collect();

            let r1 = self.category * 1600 + c[0] * 40 + c[1];
            let r2 = c[2] * 1600 + c[3] * 40 + c[4];
            let r3 = c[5] * 1600 + c[6] * 40 + c[7];

            f[17..19].copy_from_slice(&(r1 as u16).to_be_bytes());
            f[19..21].copy_from_slice(&(r2 as u16).to_be_bytes());
            f[21..23].copy_from_slice(&(r3 as u16).to_be_bytes());
            f[23] = self.emergency << 5;
            f[26] = if self.callsign_flag { 0x02 } else { 0 };
        }

        f
    }
}

struct Apdu {
    product: u16,
    a_flag: bool,
    g_flag: bool,
    segmented: bool,
    time_option: u8,
    body: Vec<u8>,
}

impl Apdu {
    fn text(product: u16, text: &str) -> Self {
        Apdu {
            product,
            a_flag: false,
            g_flag: false,
            segmented: false,
            time_option: 0,
            body: uplink::dlac_encode(text),
        }
    }

    fn bytes(&self) -> Vec<u8> {
        let header = match self.time_option {
            0 => 4,
            1 | 2 => 5,
            _ => 6,
        };

        let mut d = vec![0u8; header];
        d[0] = ((self.a_flag as u8) << 6)
            | ((self.g_flag as u8) << 5)
            | ((self.product >> 6) & 0x1F) as u8;

        d[1] = (((self.product & 0x3F) as u8) << 2)
            | ((self.segmented as u8) << 1)
            | (self.time_option >> 1);

        d[2] = (self.time_option & 1) << 7 | 0x38;
        d[3] = 0x30;

        d.extend_from_slice(&self.body);
        d
    }
}

fn uplink_payload(lat: f64, lon: f64, frames: &[(u8, Vec<u8>)]) -> [u8; 432] {
    let mut app = [0u8; 432];

    let rl = raw_angle(lat, 180.0);
    let rn = raw_angle(lon, 360.0);

    app[0] = (rl >> 15) as u8;
    app[1] = (rl >> 7) as u8;

    app[2] = (((rl & 0x7F) << 1) | ((rn >> 23) & 1)) as u8;
    app[3] = (rn >> 15) as u8;

    app[4] = (rn >> 7) as u8;
    app[5] = (((rn & 0x7F) << 1) | 1) as u8;

    let mut p = 8;
    for (ftype, body) in frames {
        app[p] = (body.len() >> 1) as u8;
        app[p + 1] = (((body.len() & 1) << 7) as u8) | ftype;
        app[p + 2..p + 2 + body.len()].copy_from_slice(body);

        p += 2 + body.len();
    }
    app
}

const METAR: &str = "METAR KPSF 061453Z 27008KT 10SM CLR 02/M08 A3012";

mod gf256 {
    use super::*;

    #[test]
    fn every_nonzero_element_has_an_inverse() {
        for a in 1..=255u8 {
            assert_eq!(rs::mul(a, rs::div(1, a)), 1, "a = {a}");
        }
    }

    #[test]
    fn mul_and_div_agree() {
        let mut rng = Rng(7);

        for _ in 0..2000 {
            let (a, b) = (rng.byte(), rng.nonzero_byte());

            assert_eq!(rs::div(rs::mul(a, b), b), a);
            assert_eq!(rs::mul(a, b), rs::mul(b, a));
        }

        assert_eq!(rs::mul(0, 77), 0);
        assert_eq!(rs::div(0, 77), 0);
    }

    #[test]
    fn alpha_has_order_255() {
        assert_eq!(rs::pow(0), 1);
        assert_eq!(rs::pow(255), 1);
        assert_eq!(rs::pow(-1), rs::div(1, rs::pow(1)));

        let mut seen = [false; 256];
        for e in 0..255 {
            let v = rs::pow(e) as usize;
            assert!(!seen[v], "alpha^{e} repeats");
            seen[v] = true;
        }

        assert!(!seen[0]);
    }

    #[test]
    #[should_panic]
    fn division_by_zero_panics() {
        rs::div(5, 0);
    }
}

mod reed_solomon {
    use super::*;
    const CODES: [(usize, usize); 3] = [(18, 12), (34, 14), (72, 20)];

    #[test]
    fn generator_matches_python_reference() {
        assert_eq!(
            rs::generator(12),
            [1, 101, 86, 131, 139, 181, 207, 66, 236, 151, 54, 63, 210]
        );
    }

    #[test]
    fn generator_has_roots_alpha_120_onwards() {
        for nroots in [12, 14, 20] {
            let g = rs::generator(nroots);

            for i in 0..nroots as i32 {
                let x = rs::pow(120 + i);
                let y = g.iter().fold(0, |y, &c| rs::mul(y, x) ^ c);

                assert_eq!(y, 0, "nroots {nroots}, root {i}");
            }
        }
    }

    #[test]
    fn matches_reference() {
        let cases = [
            (
                18,
                12,
                "36a4f0f1202561575fb545d2",
                "a58e527694c34f570dcf3748",
            ),
            (
                34,
                14,
                "30158eb348d7fa40a160b1ccfeb0",
                "16aa525cb61c88c4e981c0a470a3",
            ),
            (
                72,
                20,
                "e4dd256da6f6c697f287ee73d371b700277f8829",
                "8cc7a1e5e2d407a35be3b5df47e9e3cba08c4059",
            ),
        ];

        for (k, nroots, counting, stepped) in cases {
            let a: Vec<u8> = (0..k as u32).map(|i| i as u8).collect();
            let b: Vec<u8> = (0..k as u32).map(|i| ((i * 37 + 11) & 255) as u8).collect();

            assert_eq!(
                rs::encode(&a, nroots)[k..],
                hex(counting)[..],
                "RS({},{k}) counting",
                k + nroots
            );

            assert_eq!(
                rs::encode(&b, nroots)[k..],
                hex(stepped)[..],
                "RS({},{k}) stepped",
                k + nroots
            );
        }
    }

    #[test]
    fn encoding_is_systematic() {
        let mut rng = Rng(1);

        for (k, nroots) in CODES {
            let data = rng.bytes(k);
            let cw = rs::encode(&data, nroots);

            assert_eq!(cw.len(), k + nroots);
            assert_eq!(&cw[..k], &data[..]);
        }
    }

    #[test]
    fn clean_codeword_needs_no_correction() {
        let mut rng = Rng(2);

        for (k, nroots) in CODES {
            let mut cw = rs::encode(&rng.bytes(k), nroots);
            let before = cw.clone();

            assert_eq!(rs::decode(&mut cw, nroots), Some(0));
            assert_eq!(cw, before);
        }
    }

    #[test]
    fn corrects_every_error_count_up_to_the_limit() {
        let mut rng = Rng(3);

        for (k, nroots) in CODES {
            for nerr in 0..=nroots / 2 {
                for _ in 0..40 {
                    let original = rs::encode(&rng.bytes(k), nroots);
                    let mut cw = original.clone();

                    for p in rng.positions(cw.len(), nerr) {
                        cw[p] ^= rng.nonzero_byte();
                    }

                    assert_eq!(
                        rs::decode(&mut cw, nroots),
                        Some(nerr),
                        "RS({},{k}) {nerr} errors",
                        k + nroots
                    );

                    assert_eq!(cw, original);
                }
            }
        }
    }

    #[test]
    fn corrects_errors_at_both_ends() {
        for (k, nroots) in CODES {
            let original = rs::encode(&vec![0x5A; k], nroots);
            let n = original.len();

            for positions in [
                vec![0],
                vec![n - 1],
                vec![0, n - 1],
                (k..k + nroots / 2).collect(),
            ] {
                let mut cw = original.clone();

                for &p in &positions {
                    cw[p] ^= 0xFF;
                }

                assert_eq!(rs::decode(&mut cw, nroots), Some(positions.len()));
                assert_eq!(cw, original);
            }
        }
    }

    #[test]
    fn all_zero_codeword_is_valid() {
        let mut cw = vec![0u8; 48];
        assert_eq!(rs::decode(&mut cw, 14), Some(0));
    }

    #[test]
    fn rejects_blocks_beyond_the_limit_and_leaves_them_untouched() {
        let mut rng = Rng(4);

        for (k, nroots) in CODES {
            let trials = 300;
            let mut rejected = 0;

            for _ in 0..trials {
                let original = rs::encode(&rng.bytes(k), nroots);
                let mut cw = original.clone();

                for p in rng.positions(cw.len(), nroots / 2 + 1) {
                    cw[p] ^= rng.nonzero_byte();
                }

                let corrupted = cw.clone();
                match rs::decode(&mut cw, nroots) {
                    None => {
                        rejected += 1;
                        assert_eq!(cw, corrupted, "a rejected block must not be modified");
                    }
                    Some(_) => assert_ne!(cw, original),
                }
            }
            assert!(
                rejected * 100 >= trials * 95,
                "RS({},{k}) rejected only {rejected}/{trials}",
                k + nroots
            );
        }
    }

    #[test]
    fn rejects_impossible_lengths() {
        assert_eq!(rs::decode(&mut [1, 2, 3], 12), None);
        assert_eq!(rs::decode(&mut vec![0; 256], 12), None);
    }
}

mod downlink_messages {
    use super::*;

    fn decode(tx: &Tx) -> downlink::Downlink {
        downlink::decode(&tx.bytes()).expect("decodes")
    }

    #[test]
    fn long_frame_with_callsign() {
        let m = decode(&Tx::default());

        assert_eq!(m.payload_type, 1);
        assert_eq!(m.qualifier, 0);
        assert_eq!(m.address, 0xA1B2C3);

        let (lat, lon) = m.position.unwrap();
        assert!(
            (lat - 42.3601).abs() < 1e-4 && (lon + 71.0589).abs() < 1e-4,
            "{lat},{lon}"
        );

        assert_eq!(m.altitude.unwrap().feet, 4500);
        assert_eq!(m.altitude.unwrap().kind, AltitudeKind::Barometric);

        assert!(!m.on_ground);

        let v = m.velocity.unwrap();
        assert_eq!((v.ground_speed, v.track, v.vertical_rate), (112, 27, None));

        let s = m.mode_status.as_ref().unwrap();
        assert_eq!(s.callsign.as_deref(), Some("N123AB"));
        assert_eq!(s.squawk, None);
        assert_eq!(s.emitter_category, 1);
        assert_eq!(s.emergency, 0);
        assert_eq!(m.emergency(), None);
    }

    #[test]
    fn southern_and_eastern_hemispheres() {
        let m = decode(&Tx {
            lat: -33.8688,
            lon: 151.2093,
            ..Tx::default()
        });

        let (lat, lon) = m.position.unwrap();
        assert!(
            (lat + 33.8688).abs() < 1e-4 && (lon - 151.2093).abs() < 1e-4,
            "{lat},{lon}"
        );
    }

    #[test]
    fn no_position_when_lat_lon_and_nic_are_zero() {
        let m = decode(&Tx {
            lat: 0.0,
            lon: 0.0,
            nic: 0,
            ..Tx::default()
        });

        assert_eq!(m.position, None);
    }

    #[test]
    fn geometric_and_negative_altitude() {
        let m = decode(&Tx {
            alt_ft: Some(-500),
            geometric: true,
            ..Tx::default()
        });

        let alt = m.altitude.unwrap();
        assert_eq!((alt.feet, alt.kind), (-500, AltitudeKind::Geometric));
    }

    #[test]
    fn altitude_zero_means_unavailable() {
        assert_eq!(
            decode(&Tx {
                alt_ft: None,
                ..Tx::default()
            })
            .altitude,
            None
        );
    }

    #[test]
    fn descending_south_west() {
        let m = decode(&Tx {
            ns: -200,
            ew: -200,
            vv_fpm: -1280,
            ..Tx::default()
        });

        let v = m.velocity.unwrap();
        assert_eq!(v.ground_speed, 283);
        assert_eq!(v.track, 225);
        assert_eq!(v.vertical_rate, Some(-1280));
    }

    #[test]
    fn climbing_due_east() {
        let v = decode(&Tx {
            ns: 1,
            ew: 250,
            vv_fpm: 640,
            ..Tx::default()
        })
        .velocity
        .unwrap();

        assert_eq!(
            (v.ground_speed, v.track, v.vertical_rate),
            (250, 90, Some(640))
        );
    }

    #[test]
    fn supersonic_velocity_is_scaled_by_four() {
        let v = decode(&Tx {
            air_ground: 1,
            ns: 1200,
            ew: 4,
            ..Tx::default()
        })
        .velocity
        .unwrap();

        assert_eq!(v.ground_speed, 1200);
    }

    #[test]
    fn on_ground_has_no_airborne_velocity() {
        let m = decode(&Tx {
            air_ground: 2,
            ..Tx::default()
        });

        assert!(m.on_ground);
        assert_eq!(m.velocity, None);
    }

    #[test]
    fn missing_velocity_component_means_no_velocity() {
        assert_eq!(
            decode(&Tx {
                ew: 0,
                ..Tx::default()
            })
            .velocity,
            None
        );
    }

    #[test]
    fn squawk_and_emergency() {
        let m = decode(&Tx {
            ident: "7700",
            callsign_flag: false,
            emergency: 1,
            ..Tx::default()
        });

        let s = m.mode_status.as_ref().unwrap();

        assert_eq!(s.squawk.as_deref(), Some("7700"));
        assert_eq!(s.callsign, None);
        assert_eq!(m.emergency(), Some("general emergency"));
    }

    #[test]
    fn every_emergency_code_has_a_name() {
        for code in 1..=7 {
            let m = decode(&Tx {
                emergency: code,
                ..Tx::default()
            });

            assert!(m.emergency().is_some(), "code {code}");
        }

        assert_eq!(downlink::emergency_name(5), Some("unlawful interference"));
    }

    #[test]
    fn basic_frame_has_no_mode_status() {
        let f = Tx {
            payload_type: 0,
            ..Tx::default()
        }
        .bytes();

        assert_eq!(f.len(), 18);

        let m = downlink::decode(&f).unwrap();
        assert_eq!(m.payload_type, 0);
        assert_eq!(m.mode_status, None);
        assert_eq!(m.altitude.unwrap().feet, 4500);
    }

    #[test]
    fn payload_type_2_has_no_mode_status() {
        assert_eq!(
            decode(&Tx {
                payload_type: 2,
                ..Tx::default()
            })
            .mode_status,
            None
        );
    }

    #[test]
    fn tis_b_qualifier() {
        let m = decode(&Tx {
            qualifier: 2,
            ..Tx::default()
        });

        assert_eq!(downlink::qualifier_name(m.qualifier), "TIS-B");
    }

    #[test]
    fn too_short_payload_is_rejected() {
        assert!(downlink::decode(&[0u8; 17]).is_none());
    }
}

mod uplink_messages {
    use super::*;

    #[test]
    fn dlac_round_trip() {
        let text = "METAR KBOS 061454Z 31012G20KT 10SM FEW250 M02/M14 A3021";
        assert_eq!(uplink::dlac_text(&uplink::dlac_encode(text)), text);
    }

    #[test]
    fn dlac_maps_newlines_and_uppercases() {
        let enc = uplink::dlac_encode("taf kbos\nfm061800");
        assert_eq!(uplink::dlac_text(&enc), "TAF KBOS\nFM061800");
    }

    #[test]
    fn dlac_stops_at_end_of_text() {
        let mut enc = uplink::dlac_encode("ONE");
        enc.extend(uplink::dlac_encode("TWO"));
        assert_eq!(uplink::dlac_text(&enc), "ONE");
    }

    #[test]
    fn dlac_table_is_complete() {
        assert_eq!(uplink::DLAC.len(), 64);
        assert_eq!(uplink::DLAC[1], b'A');
        assert_eq!(uplink::DLAC[48], b'0');
    }

    #[test]
    fn station_position_and_metar() {
        let p = uplink_payload(42.5, -73.2, &[(0, Apdu::text(PRODUCT_TEXT, METAR).bytes())]);
        let u = uplink::decode(&p).unwrap();

        assert!((u.position.0 - 42.5).abs() < 1e-4 && (u.position.1 + 73.2).abs() < 1e-4);
        assert_eq!(u.products, [PRODUCT_TEXT]);
        assert_eq!(u.texts, [METAR]);
    }

    #[test]
    fn lists_every_product_in_order() {
        let radar = Apdu {
            body: vec![0xAA; 40],
            ..Apdu::text(63, "")
        };

        let notam = Apdu::text(8, "NOTAM TEXT IS NOT DECODED");
        let p = uplink_payload(
            30.0,
            -90.0,
            &[
                (0, radar.bytes()),
                (0, Apdu::text(PRODUCT_TEXT, METAR).bytes()),
                (0, notam.bytes()),
            ],
        );

        let u = uplink::decode(&p).unwrap();
        assert_eq!(u.products, [63, PRODUCT_TEXT, 8]);
        assert_eq!(u.texts, [METAR]);

        let names: Vec<_> = u
            .products
            .iter()
            .map(|&p| uplink::product_name(p).unwrap())
            .collect();

        assert_eq!(
            names,
            ["regional NEXRAD", "text (METAR/TAF/PIREP)", "NOTAM"]
        );

        assert_eq!(uplink::product_name(9999), None);
    }

    #[test]
    fn segmented_and_flagged_text_is_listed_but_not_decoded() {
        let seg = Apdu {
            segmented: true,
            ..Apdu::text(PRODUCT_TEXT, METAR)
        };

        let a = Apdu {
            a_flag: true,
            ..Apdu::text(PRODUCT_TEXT, METAR)
        };

        let g = Apdu {
            g_flag: true,
            ..Apdu::text(PRODUCT_TEXT, METAR)
        };

        let p = uplink_payload(
            30.0,
            -90.0,
            &[(0, seg.bytes()), (0, a.bytes()), (0, g.bytes())],
        );

        let u = uplink::decode(&p).unwrap();
        assert_eq!(u.products, [PRODUCT_TEXT; 3]);
        assert!(u.texts.is_empty());
    }

    #[test]
    fn every_time_option_finds_the_text() {
        for t in 0..4 {
            let apdu = Apdu {
                time_option: t,
                ..Apdu::text(PRODUCT_TEXT, METAR)
            };

            let u = uplink::decode(&uplink_payload(30.0, -90.0, &[(0, apdu.bytes())])).unwrap();
            assert_eq!(u.texts, [METAR], "time option {t}");
        }
    }

    #[test]
    fn non_apdu_frames_are_skipped() {
        let p = uplink_payload(
            30.0,
            -90.0,
            &[
                (14, vec![1, 2, 3, 4, 5]),
                (0, Apdu::text(PRODUCT_TEXT, METAR).bytes()),
            ],
        );

        let u = uplink::decode(&p).unwrap();
        assert_eq!(u.products, [PRODUCT_TEXT]);
    }

    #[test]
    fn empty_and_overrunning_frames_stop_parsing() {
        let u = uplink::decode(&uplink_payload(30.0, -90.0, &[])).unwrap();
        assert!(u.products.is_empty());

        let mut p = uplink_payload(30.0, -90.0, &[(0, Apdu::text(PRODUCT_TEXT, METAR).bytes())]);
        p[8] = 0xFF;

        assert!(uplink::decode(&p).unwrap().products.is_empty());
    }

    #[test]
    fn too_short_payload_is_rejected() {
        assert!(uplink::decode(&[0u8; 7]).is_none());
    }
}

mod demodulator {
    use super::*;

    fn scenario(rng: &mut Rng) -> Vec<Iq> {
        let mut down = downlink_bits(&Tx::default().bytes());
        corrupt_byte(&mut down, 7, 3);
        corrupt_byte(&mut down, 25, 0);

        let mut up = uplink_bits(&uplink_payload(
            42.5,
            -73.2,
            &[(0, Apdu::text(PRODUCT_TEXT, METAR).bytes())],
        ));

        corrupt_byte(&mut up, 100, 6);

        let mut sig = gap(3000);
        sig.extend(modulate(&down, 15_000.0));
        sig.extend(gap(5000));

        sig.extend(modulate(&up, -10_000.0));
        sig.extend(gap(20_000));

        add_noise(&mut sig, 0.25, rng);
        sig
    }

    #[test]
    fn decodes_downlink_and_uplink_in_noise() {
        let sig = scenario(&mut Rng(1));
        let (frames, d) = run(&sig, 4096);
        assert_eq!(frames.len(), 2, "{frames:?}");

        let down = &frames[0];
        assert_eq!(down.kind, FrameKind::Long);
        assert_eq!(down.payload, Tx::default().bytes());

        assert!((2..=7).contains(&down.errors), "errors {}", down.errors);
        assert!(down.sample.abs_diff(3000) <= 2, "sample {}", down.sample);
        assert!((down.seconds() - 3000.0 / 2_083_334.0).abs() < 1e-5);

        let m = downlink::decode(&down.payload).unwrap();
        assert_eq!(m.mode_status.unwrap().callsign.as_deref(), Some("N123AB"));

        let up = &frames[1];
        assert_eq!(up.kind, FrameKind::Uplink);
        assert!(up.is_uplink());
        assert!(up.errors >= 1, "errors {}", up.errors);
        assert_eq!(up.payload.len(), 432);

        let u = uplink::decode(&up.payload).unwrap();
        assert_eq!(u.texts, [METAR]);

        let s = d.stats();
        assert_eq!((s.downlink, s.uplink), (1, 1));
        assert_eq!(s.samples, sig.len() as u64);
    }

    #[test]
    fn chunk_size_does_not_change_the_result() {
        let sig = scenario(&mut Rng(2));

        let (reference, _) = run(&sig, sig.len());
        assert_eq!(reference.len(), 2);

        for chunk in [1, 7, 333, 4096, 100_000] {
            let (frames, _) = run(&sig, chunk);
            assert_eq!(frames, reference, "chunk size {chunk}");
        }
    }

    #[test]
    fn rtl_sdr_bytes_with_odd_chunk_boundaries() {
        let sig = scenario(&mut Rng(3));
        let (reference, _) = run(&sig, 4096);
        let bytes = synth::to_u8(&sig, 90.0);

        for chunk in [1, 1001, 65_537] {
            let mut d = Demodulator::new();
            let mut frames = Vec::new();

            for c in bytes.chunks(chunk) {
                frames.extend(d.feed_u8(c));
            }

            frames.extend(d.finish());
            assert_eq!(frames.len(), 2, "chunk {chunk}");
            assert_eq!(frames[0].payload, reference[0].payload);
            assert_eq!(frames[1].payload, reference[1].payload);

            assert_eq!(d.stats().samples, sig.len() as u64);
        }
    }

    #[test]
    fn basic_frame() {
        let tx = Tx {
            payload_type: 0,
            address: 0x123456,
            ..Tx::default()
        };

        let mut sig = gap(500);
        sig.extend(modulate(&downlink_bits(&tx.bytes()), 0.0));
        sig.extend(gap(500));

        let (frames, _) = run(&sig, 4096);
        assert_eq!(frames.len(), 1);
        assert_eq!(frames[0].kind, FrameKind::Basic);
        assert_eq!(frames[0].payload, tx.bytes());
        assert_eq!(
            downlink::decode(&frames[0].payload).unwrap().address,
            0x123456
        );
    }

    #[test]
    fn back_to_back_frames_all_decode_in_order() {
        let mut rng = Rng(5);
        let addresses = [0x111111, 0x222222, 0x333333, 0x444444];
        let mut sig = gap(200);

        for &a in &addresses {
            sig.extend(modulate(
                &downlink_bits(
                    &Tx {
                        address: a,
                        ..Tx::default()
                    }
                    .bytes(),
                ),
                5_000.0,
            ));

            sig.extend(gap(60));
        }

        add_noise(&mut sig, 0.2, &mut rng);

        let (frames, _) = run(&sig, 4096);
        let got: Vec<u32> = frames
            .iter()
            .map(|f| downlink::decode(&f.payload).unwrap().address)
            .collect();

        assert_eq!(got, addresses);
        assert!(frames.windows(2).all(|w| w[0].sample < w[1].sample));
    }

    #[test]
    fn frame_at_the_very_end_needs_finish() {
        let mut sig = gap(100);
        sig.extend(modulate(&downlink_bits(&Tx::default().bytes()), 0.0));

        let mut d = Demodulator::new();
        assert!(d.feed(&sig).is_empty(), "not enough lookahead yet");

        let frames = d.finish();
        assert_eq!(frames.len(), 1);
        assert_eq!(frames[0].payload, Tx::default().bytes());
    }

    #[test]
    fn noise_alone_produces_no_frames() {
        let mut rng = Rng(6);
        let mut sig = gap(1_000_000);
        add_noise(&mut sig, 1.0, &mut rng);

        let (frames, d) = run(&sig, 65_536);
        assert!(frames.is_empty(), "{frames:?}");
        assert_eq!(d.stats().downlink + d.stats().uplink, 0);
    }

    #[test]
    fn too_many_byte_errors_are_rejected() {
        let mut bits = downlink_bits(&Tx::default().bytes());
        for byte in [1, 4, 9, 13, 18, 22, 27, 31, 36, 40, 44] {
            corrupt_byte(&mut bits, byte, 2);
        }

        let mut sig = gap(500);
        sig.extend(modulate(&bits, 0.0));
        sig.extend(gap(500));

        let (frames, d) = run(&sig, 4096);
        assert!(frames.is_empty());
        assert!(d.stats().rs_fail >= 1);
        assert!(d.stats().sync >= 1);
    }

    #[test]
    fn exactly_the_correctable_number_of_errors() {
        let mut bits = downlink_bits(&Tx::default().bytes());
        for byte in [0, 6, 12, 20, 30, 39, 47] {
            corrupt_byte(&mut bits, byte, 5);
        }

        let mut sig = gap(500);
        sig.extend(modulate(&bits, 0.0));
        sig.extend(gap(500));

        let (frames, _) = run(&sig, 4096);
        assert_eq!(frames.len(), 1);
        assert_eq!(frames[0].errors, 7);
        assert_eq!(frames[0].payload, Tx::default().bytes());
    }

    fn with_sync_errors(n: usize) -> Vec<Frame> {
        let mut bits = downlink_bits(&Tx::default().bytes());
        for i in 0..n {
            bits[i * 7 % SYNC_BITS] ^= 1;
        }

        let mut sig = gap(500);
        sig.extend(modulate(&bits, 0.0));
        sig.extend(gap(500));
        run(&sig, 4096).0
    }

    #[test]
    fn sync_tolerates_four_bit_errors() {
        assert_eq!(with_sync_errors(4).len(), 1);
    }

    #[test]
    fn sync_with_six_bit_errors_is_missed() {
        assert!(with_sync_errors(6).is_empty());
    }

    #[test]
    fn large_tuning_offsets() {
        for offset in [-60_000.0, 60_000.0] {
            let mut sig = gap(500);
            sig.extend(modulate(&downlink_bits(&Tx::default().bytes()), offset));
            sig.extend(gap(500));

            let (frames, _) = run(&sig, 4096);
            assert_eq!(frames.len(), 1, "offset {offset}");
        }
    }
}

mod reader {
    use super::*;
    use crate::read_frames;
    use std::io::{self, Cursor, Read};

    fn recording() -> Vec<u8> {
        let mut rng = Rng(11);
        let mut sig = gap(1000);

        sig.extend(modulate(&downlink_bits(&Tx::default().bytes()), 8_000.0));
        sig.extend(gap(3000));

        let up = uplink_payload(42.5, -73.2, &[(0, Apdu::text(PRODUCT_TEXT, METAR).bytes())]);
        sig.extend(modulate(&uplink_bits(&up), -8_000.0));
        sig.extend(gap(1000));

        add_noise(&mut sig, 0.15, &mut rng);
        synth::to_u8(&sig, 90.0)
    }

    struct Trickle {
        data: Cursor<Vec<u8>>,
        max: usize,
        reads: usize,
    }

    impl Read for Trickle {
        fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
            self.reads += 1;

            if self.reads.is_multiple_of(3) {
                return Err(io::ErrorKind::Interrupted.into());
            }

            let n = buf.len().min(self.max);
            self.data.read(&mut buf[..n])
        }
    }

    struct Failing(Cursor<Vec<u8>>);

    impl Read for Failing {
        fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
            match self.0.read(buf)? {
                0 => Err(io::Error::other("radio unplugged")),
                n => Ok(n),
            }
        }
    }

    #[test]
    fn cursor_matches_feeding_bytes_directly() {
        let bytes = recording();

        let mut d = Demodulator::new();
        let mut expected = d.feed_u8(&bytes);

        expected.extend(d.finish());
        assert_eq!(expected.len(), 2);

        let frames: Vec<Frame> = read_frames(Cursor::new(&bytes))
            .collect::<io::Result<_>>()
            .unwrap();

        assert_eq!(frames, expected);
    }

    #[test]
    fn borrowed_slices_work_as_readers() {
        let bytes = recording();

        let frames: Vec<Frame> = read_frames(&bytes[..]).collect::<io::Result<_>>().unwrap();
        assert_eq!(frames.len(), 2);
        assert_eq!(frames[0].kind, FrameKind::Long);
        assert_eq!(frames[1].kind, FrameKind::Uplink);
    }

    #[test]
    fn small_reads_and_interruptions_change_nothing() {
        let bytes = recording();
        let expected: Vec<Frame> = read_frames(Cursor::new(&bytes))
            .map(Result::unwrap)
            .collect();

        for max in [1, 3, 4097] {
            let src = Trickle {
                data: Cursor::new(bytes.clone()),
                max,
                reads: 0,
            };

            let frames: Vec<Frame> = read_frames(src).collect::<io::Result<_>>().unwrap();
            assert_eq!(frames, expected, "max read {max}");
        }
    }

    #[test]
    fn stats_and_into_inner() {
        let bytes = recording();
        let mut frames = read_frames(Cursor::new(bytes.clone()));
        assert_eq!(frames.by_ref().count(), 2);

        let s = frames.stats();
        assert_eq!(s.samples, bytes.len() as u64 / 2);
        assert_eq!((s.downlink, s.uplink), (1, 1));

        let (cursor, demod) = frames.into_inner();
        assert_eq!(cursor.position(), bytes.len() as u64);
        assert_eq!(demod.stats(), s);
    }

    #[test]
    fn existing_demodulator_keeps_its_state() {
        let bytes = recording();
        let (head, tail) = bytes.split_at(bytes.len() / 3 + 1);

        let mut d = Demodulator::new();
        let mut frames = d.feed_u8(head);
        frames.extend(d.frames(Cursor::new(tail)).map(Result::unwrap));

        let expected: Vec<Frame> = read_frames(Cursor::new(&bytes))
            .map(Result::unwrap)
            .collect();

        assert_eq!(frames, expected);
    }

    #[test]
    fn read_error_is_reported_once_then_iteration_ends() {
        let mut it = read_frames(Failing(Cursor::new(recording())));

        let results: Vec<_> = it.by_ref().collect();
        let err = results.last().unwrap().as_ref().unwrap_err();

        assert_eq!(err.to_string(), "radio unplugged");
        assert!(it.next().is_none());
    }

    #[test]
    fn empty_input_yields_nothing() {
        assert!(read_frames(io::empty()).next().is_none());
    }
}
