use uat_rs::{FrameKind, downlink, read_frames, uplink};

fn main() -> std::io::Result<()> {
    for frame in read_frames(std::io::stdin().lock()) {
        let frame = frame?;
        match frame.kind {
            FrameKind::Uplink => {
                let Some(u) = uplink::decode(&frame.payload) else {
                    continue;
                };

                println!("FIS-B station {:?}, products {:?}", u.position, u.products);
                for text in &u.texts {
                    println!("  {text}");
                }
            }

            _ => {
                let Some(m) = downlink::decode(&frame.payload) else {
                    continue;
                };

                let call = m.mode_status.as_ref().and_then(|s| s.callsign.as_deref());
                println!(
                    "{:06X} {:<8} alt {:?} pos {:?} [RS fixed {}]",
                    m.address,
                    call.unwrap_or(""),
                    m.altitude.map(|a| a.feet),
                    m.position,
                    frame.errors
                );
            }
        }
    }
    Ok(())
}
