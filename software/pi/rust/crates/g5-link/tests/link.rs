//! Host-side tests of the framed link with fake transports (no hardware).
use std::sync::Arc;

use g5_link::{FrameRx, FrameTx, RxError, Stats};
use g5_protocol::{
    DevFrame, DevMsg, HostFrame, HostMsg, LogLevel, MAX_FRAME, PROTO_VERSION, Version, encode_frame,
};
use tokio::io::AsyncWriteExt;

fn dev_hello() -> DevFrame {
    DevFrame {
        t_ms: 5,
        msg: DevMsg::Hello {
            proto_version: PROTO_VERSION,
            fw_version: Version {
                major: 0,
                minor: 1,
                patch: 0,
            },
            features: 1,
        },
    }
}

#[tokio::test]
async fn roundtrip_both_ways_over_duplex() {
    let (host, dev) = tokio::io::duplex(4096);
    let (host_r, host_w) = tokio::io::split(host);
    let (dev_r, dev_w) = tokio::io::split(dev);
    let hs = Arc::new(Stats::default());
    let ds = Arc::new(Stats::default());
    let mut host_tx = FrameTx::new(host_w, hs.clone());
    let mut host_rx: FrameRx<_, DevFrame> = FrameRx::new(host_r, hs.clone());
    let mut dev_tx = FrameTx::new(dev_w, ds.clone());
    let mut dev_rx: FrameRx<_, HostFrame> = FrameRx::new(dev_r, ds.clone());

    let hello = HostFrame {
        seq: 1,
        msg: HostMsg::Hello {
            proto_version: PROTO_VERSION,
            host_version: Version::default(),
        },
    };
    host_tx.send(&hello).await.unwrap();
    host_tx
        .send(&HostFrame {
            seq: 2,
            msg: HostMsg::Heartbeat,
        })
        .await
        .unwrap();
    assert_eq!(dev_rx.recv().await.unwrap(), hello);
    assert_eq!(dev_rx.recv().await.unwrap().msg, HostMsg::Heartbeat);

    dev_tx.send(&dev_hello()).await.unwrap();
    assert_eq!(host_rx.recv().await.unwrap(), dev_hello());
    assert_eq!(Stats::get(&hs.tx_frames), 2);
    assert_eq!(Stats::get(&hs.rx_frames), 1);
    assert_eq!(Stats::get(&hs.bad_frames), 0);
}

#[tokio::test]
async fn skips_boot_log_and_corrupt_frames() {
    let (host, mut dev) = tokio::io::duplex(8192);
    let stats = Arc::new(Stats::default());
    let mut rx: FrameRx<_, DevFrame> = FrameRx::new(host, stats.clone());

    // ROM boot text (no 0x00 inside), then a frame with a flipped byte, then a good frame.
    let mut bytes =
        b"ESP-ROM:esp32s3-20210327\r\nrst:0x1 (POWERON),boot:0x8 (SPI_FAST_FLASH_BOOT)\r\n"
            .to_vec();
    bytes.push(0);
    let mut f = [0u8; MAX_FRAME];
    let n = encode_frame(
        &DevFrame {
            t_ms: 1,
            msg: DevMsg::log(LogLevel::Info, "x"),
        },
        &mut f,
    )
    .unwrap();
    let mut bad = f[..n].to_vec();
    bad[2] ^= 0x55;
    if bad[2] == 0 {
        bad[2] = 0x7f;
    }
    bytes.extend_from_slice(&bad);
    let n = encode_frame(&dev_hello(), &mut f).unwrap();
    bytes.extend_from_slice(&f[..n]);
    // Deliver in 3-byte chunks to exercise partial reads.
    let writer = tokio::spawn(async move {
        for c in bytes.chunks(3) {
            dev.write_all(c).await.unwrap();
        }
        dev
    });
    assert_eq!(rx.recv().await.unwrap(), dev_hello());
    assert_eq!(Stats::get(&stats.bad_frames), 2);
    let burst = rx.take_bad(std::time::Duration::from_secs(1)).unwrap();
    assert_eq!(burst.chunks, 2);
    assert!(
        burst
            .text
            .starts_with("ESP-ROM:esp32s3-20210327 | rst:0x1 (POWERON)"),
        "{}",
        burst.text
    );
    assert!(
        rx.take_bad(std::time::Duration::from_secs(1)).is_none(),
        "taken once per burst"
    );
    // Closing the device end reads as Closed (unplug).
    drop(writer.await.unwrap());
    assert!(matches!(rx.recv().await, Err(RxError::Closed)));
}

/// A panic message longer than a frame is kept as text, and the next frame still decodes.
#[tokio::test]
async fn long_panic_text_is_kept_and_next_frame_decodes() {
    let (host, mut dev) = tokio::io::duplex(8192);
    let stats = Arc::new(Stats::default());
    let mut rx: FrameRx<_, DevFrame> = FrameRx::new(host, stats.clone());
    let mut bytes = b"\r\n\r\n!! panicked at src/drive.rs:42:9: index out of bounds ".to_vec();
    bytes.extend(std::iter::repeat_n(b'x', 600));
    bytes.extend_from_slice(b" END\r\n");
    bytes.push(0);
    let mut f = [0u8; MAX_FRAME];
    let n = encode_frame(&dev_hello(), &mut f).unwrap();
    bytes.extend_from_slice(&f[..n]);
    dev.write_all(&bytes).await.unwrap();
    assert_eq!(rx.recv().await.unwrap(), dev_hello());
    let b = rx.take_bad(std::time::Duration::from_secs(1)).unwrap();
    assert_eq!(b.chunks, 1);
    assert_eq!(b.bytes, bytes.len() - n - 1);
    assert!(
        b.text.starts_with("!! panicked at src/drive.rs:42:9"),
        "{}",
        b.text
    );
    assert!(b.text.len() <= g5_link::BAD_KEEP);
}

/// Text with no 0x00 after it (the ESP32 died mid-message) is flushed once the line is idle.
#[tokio::test]
async fn stalled_text_is_flushed_after_idle() {
    let (host, mut dev) = tokio::io::duplex(8192);
    let stats = Arc::new(Stats::default());
    let mut rx: FrameRx<_, DevFrame> = FrameRx::new(host, stats.clone());
    dev.write_all(b"Guru Meditation Error").await.unwrap();
    // Let recv() buffer the bytes, then give up waiting.
    let _ = tokio::time::timeout(std::time::Duration::from_millis(50), rx.recv()).await;
    assert!(
        rx.take_bad(std::time::Duration::from_secs(5)).is_none(),
        "not idle long enough yet"
    );
    let b = rx.take_bad(std::time::Duration::from_millis(10)).unwrap();
    assert_eq!(b.text, "Guru Meditation Error");
    assert_eq!(b.last_error, None);
}

/// Same over a real pseudo-terminal pair, which is what a USB serial port looks like to us.
#[cfg(all(unix, feature = "serial"))]
#[tokio::test]
async fn roundtrip_over_pty_pair() {
    let (a, b) = g5_link::serial::SerialStream::pair().expect("pty pair");
    let stats = Arc::new(Stats::default());
    let (_ar, aw) = tokio::io::split(a);
    let (br, _bw) = tokio::io::split(b);
    let mut tx = FrameTx::new(aw, stats.clone());
    let mut rx: FrameRx<_, HostFrame> = FrameRx::new(br, stats.clone());
    for seq in 0..20u16 {
        tx.send(&HostFrame {
            seq,
            msg: HostMsg::SetMotors {
                left: seq as i16 * 100,
                right: -1,
            },
        })
        .await
        .unwrap();
    }
    for seq in 0..20u16 {
        let f = rx.recv().await.unwrap();
        assert_eq!(f.seq, seq);
    }
}

/// Firmware 5fcc57a writes 0x00 before every frame: boot text then ends on its own and the
/// boot Hello decodes; the extra delimiters are not counted as bad frames.
#[tokio::test]
async fn leading_delimiter_per_frame() {
    let (host, mut dev) = tokio::io::duplex(8192);
    let stats = Arc::new(Stats::default());
    let mut rx: FrameRx<_, DevFrame> = FrameRx::new(host, stats.clone());
    let mut bytes = b"ESP-ROM:esp32s3-20210327\r\n".to_vec();
    let mut f = [0u8; MAX_FRAME];
    for _ in 0..3 {
        bytes.push(0);
        let n = encode_frame(&dev_hello(), &mut f).unwrap();
        bytes.extend_from_slice(&f[..n]);
    }
    dev.write_all(&bytes).await.unwrap();
    for _ in 0..3 {
        assert_eq!(rx.recv().await.unwrap(), dev_hello());
    }
    assert_eq!(Stats::get(&stats.bad_frames), 1, "only the ROM text");
    assert_eq!(
        rx.take_bad(std::time::Duration::from_secs(1)).unwrap().text,
        "ESP-ROM:esp32s3-20210327"
    );
}

/// 115200-baud boot text read at 921600 (mostly 0x00 / 0x80) is recognised as boot noise;
/// readable panic text is not.
#[tokio::test]
async fn slow_baud_boot_text_is_recognised() {
    let (host, mut dev) = tokio::io::duplex(16384);
    let stats = Arc::new(Stats::default());
    let mut rx: FrameRx<_, DevFrame> = FrameRx::new(host, stats.clone());
    // Shape of the team's capture: 0x00/0x80 runs, about half zeros, a few other bytes.
    let mut bytes = Vec::new();
    for i in 0..1800u32 {
        bytes.extend_from_slice(if i % 37 == 0 {
            &[0xf8, 0x00]
        } else {
            &[0x80, 0x00]
        });
    }
    let mut f = [0u8; MAX_FRAME];
    let n = encode_frame(&dev_hello(), &mut f).unwrap();
    bytes.extend_from_slice(&f[..n]);
    dev.write_all(&bytes).await.unwrap();
    assert_eq!(rx.recv().await.unwrap(), dev_hello());
    let b = rx.take_bad(std::time::Duration::from_secs(1)).unwrap();
    assert!(b.is_slow_baud_boot_text(), "{b:?}");
    assert!(b.bytes + b.zeros >= 3600);

    dev.write_all(b"panicked at src/x.rs:1:1: boom\x00")
        .await
        .unwrap();
    let _ = tokio::time::timeout(std::time::Duration::from_millis(50), rx.recv()).await;
    let b = rx.take_bad(std::time::Duration::from_secs(1)).unwrap();
    assert!(!b.is_slow_baud_boot_text());
    assert_eq!(b.text, "panicked at src/x.rs:1:1: boom");
}
