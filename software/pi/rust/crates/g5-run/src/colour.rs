//! Colour sensor (TCS34725 on the CJMCU-34725 board, I2C 0x29, read by the ESP32 firmware and
//! sent raw in `Telemetry.colour`) as a traffic-light backup. Pure logic, no I/O: the `[colour]`
//! section of config/robot.toml ([`ColourCfg`]), the one-sample rule ([`classify`]) and the
//! vote debouncer ([`Debouncer`]). robotd runs it on every telemetry frame and writes
//! `"colour_light"` into its status JSON. Rules agreed by the team on 2026-11-24.

use serde::Deserialize;

use crate::Error;

/// Classified colour, one sample or debounced. Serialised lowercase in robotd JSON.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ColourState {
    /// Lamp not in view, too dark, or no clear winner.
    #[default]
    None,
    Red,
    Green,
    /// Clear channel at or above `sat_clear`: the ratios are not trusted.
    Sat,
}

impl ColourState {
    pub fn name(self) -> &'static str {
        match self {
            ColourState::None => "none",
            ColourState::Red => "red",
            ColourState::Green => "green",
            ColourState::Sat => "sat",
        }
    }
}

/// `[colour] light_mode` (contract point 3).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum LightMode {
    /// Show and record only (default). Nothing in the run or the interlocks changes.
    #[default]
    Off,
    /// A debounced red/green stands in for the camera when the camera has no fresh red/green
    /// (contract point 6).
    Backup,
    /// Colour sensor and camera fused (robotd colour.rs `fuse`, team 2026-11-27): red from
    /// either source = red (a camera red holds `red_hold_ms`), green only from a confident source
    /// (colour green held `green_votes` samples, or `cam_green_frames` camera greens in a row)
    /// with no red anywhere inside `red_hold_ms`; otherwise none.
    Fuse,
}

/// `[colour]` of config/robot.toml. Pi-side only, never pushed to the ESP32. Missing keys take
/// these defaults (contract point 3, 2026-11-24; estimates until `the colour calibration step (team calibration tool, not in this repo)` runs).
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct ColourCfg {
    pub light_mode: LightMode,
    /// counts: clear below this = lamp not in view.
    pub min_clear: f64,
    /// counts: clear at or above this = saturated (75 % of the 21504 full scale of 21 cycles
    /// x 1024, esp32/src/config/mod.rs; contract point 2).
    pub sat_clear: f64,
    /// r/(r+g+b) at or above this (and above g's share) = red.
    pub red_r_frac: f64,
    /// g/(r+g+b) at or above this (and above r's share) = green.
    pub green_g_frac: f64,
    /// Debounce: a state needs this many of the last `window` samples.
    pub votes: u32,
    /// Debounce window, samples.
    pub window: u32,
    /// White/room-light rejection: the winning share must beat the larger of the other two by
    /// at least this (rf - max(gf, bf) >= margin). 0 = off (contract point 4 as before).
    pub margin: f64,
    /// Hysteresis: while the debounced state is red (green) a sample stays red (green) down to
    /// red_r_frac - hyst (green_g_frac - hyst). 0 = off.
    pub hyst: f64,
    /// counts per channel. 0 = off (clear >= sat_clear is always Sat, as before). Else with
    /// clear >= sat_clear: every r, g, b below this -> classified on ratios (low confidence);
    /// any channel at or above it -> Sat, or Red when the ratios say red (never Green).
    pub sat_channel: f64,
    /// fuse: a colour green counts only after this many debounced green samples in a row.
    pub green_votes: u32,
    /// fuse: ms a red (camera or colour) keeps the fused light red after its last red reading.
    pub red_hold_ms: f64,
    /// fuse: a camera red counts as red at or above this conf (any camera red still blocks green).
    pub cam_red_conf: f64,
    /// fuse: a camera green frame counts only at or above this conf.
    pub cam_green_conf: f64,
    /// fuse: camera-only green needs this many fresh confident green frames in a row.
    pub cam_green_frames: u32,
}

impl Default for ColourCfg {
    fn default() -> Self {
        ColourCfg {
            light_mode: LightMode::Off,
            min_clear: 100.0,
            sat_clear: 16128.0,
            red_r_frac: 0.55,
            green_g_frac: 0.45,
            votes: 3,
            window: 5,
            margin: 0.0,
            hyst: 0.0,
            sat_channel: 0.0,
            green_votes: 3,
            red_hold_ms: 800.0,
            cam_red_conf: 0.0,
            cam_green_conf: 0.5,
            cam_green_frames: 2,
        }
    }
}

/// Largest accepted `window` (samples; one sample about every 55 to 61 ms, see esp32/src/colour.rs).
pub const MAX_WINDOW: u32 = 50;

impl ColourCfg {
    /// Read only `[colour]` from robot.toml text (other sections ignored) and validate it.
    pub fn from_toml_str(text: &str) -> Result<Self, Error> {
        #[derive(Deserialize)]
        struct Only {
            #[serde(default)]
            colour: ColourCfg,
        }
        let o: Only = toml::from_str(text).map_err(|e| Error::new(format!("robot.toml: {e}")))?;
        let mut errs = Vec::new();
        o.colour.check(&mut errs);
        if errs.is_empty() {
            Ok(o.colour)
        } else {
            Err(Error::new(errs.join("; ")))
        }
    }

    /// Range checks; each problem is pushed as "robot.toml [colour] ...".
    pub fn check(&self, errs: &mut Vec<String>) {
        let mut chk = |ok: bool, what: &str| {
            if !ok {
                errs.push(format!("robot.toml [colour] {what}"));
            }
        };
        chk(
            self.min_clear >= 0.0 && self.min_clear <= 65535.0,
            "min_clear must be in 0..=65535",
        );
        chk(
            self.sat_clear > self.min_clear && self.sat_clear <= 65535.0,
            "sat_clear must be above min_clear and <= 65535",
        );
        chk(
            self.red_r_frac > 0.0 && self.red_r_frac <= 1.0,
            "red_r_frac must be in (0, 1]",
        );
        chk(
            self.green_g_frac > 0.0 && self.green_g_frac <= 1.0,
            "green_g_frac must be in (0, 1]",
        );
        chk(
            (1..=MAX_WINDOW).contains(&self.window),
            &format!("window must be in 1..={MAX_WINDOW}"),
        );
        chk(
            self.votes >= 1 && self.votes <= self.window,
            "votes must be in 1..=window",
        );
        // A strict majority: two states can never both reach `votes` (no ties).
        chk(
            2 * self.votes > self.window,
            "votes must be more than half of window (2 x votes > window)",
        );
        chk(
            (0.0..=0.5).contains(&self.margin),
            "margin must be in 0..=0.5",
        );
        chk(
            self.hyst >= 0.0
                && self.hyst < self.red_r_frac
                && self.hyst < self.green_g_frac
                && self.hyst <= 0.3,
            "hyst must be in 0..=0.3 and below red_r_frac and green_g_frac",
        );
        chk(
            self.sat_channel >= 0.0 && self.sat_channel <= 65535.0,
            "sat_channel must be in 0..=65535 (0 = off)",
        );
        chk(
            (1..=MAX_WINDOW).contains(&self.green_votes),
            &format!("green_votes must be in 1..={MAX_WINDOW}"),
        );
        chk(
            (0.0..=5000.0).contains(&self.red_hold_ms),
            "red_hold_ms must be in 0..=5000",
        );
        chk(
            (0.0..=1.0).contains(&self.cam_red_conf),
            "cam_red_conf must be in 0..=1",
        );
        chk(
            (0.0..=1.0).contains(&self.cam_green_conf),
            "cam_green_conf must be in 0..=1",
        );
        chk(
            (1..=20).contains(&self.cam_green_frames),
            "cam_green_frames must be in 1..=20",
        );
    }
}

/// One sample -> state (contract point 4). With s = r+g+b, rf = r/s, gf = g/s:
/// c >= sat_clear -> Sat; else c < min_clear or s == 0 -> None; else rf >= red_r_frac and
/// rf > gf -> Red; else gf >= green_g_frac and gf > rf -> Green; else None.
/// With the hardening keys at their defaults (margin, hyst, sat_channel = 0) this is exactly
/// [`classify_ex`] with `prev` = None.
pub fn classify(cfg: &ColourCfg, r: u16, g: u16, b: u16, c: u16) -> ColourState {
    classify_ex(cfg, ColourState::None, r, g, b, c).0
}

/// One sample -> (state, low confidence). `prev` = the current debounced state (hysteresis).
/// Low confidence = classified on ratios although clear >= sat_clear (`sat_channel` on).
pub fn classify_ex(
    cfg: &ColourCfg,
    prev: ColourState,
    r: u16,
    g: u16,
    b: u16,
    c: u16,
) -> (ColourState, bool) {
    let cf = f64::from(c);
    let s = f64::from(r) + f64::from(g) + f64::from(b);
    if cf >= cfg.sat_clear {
        if cfg.sat_channel <= 0.0 || s == 0.0 {
            return (ColourState::Sat, false);
        }
        let st = ratios(cfg, prev, r, g, b, s);
        let any_sat = f64::from(r.max(g).max(b)) >= cfg.sat_channel;
        return match (any_sat, st) {
            (false, st) => (st, true),
            (true, ColourState::Red) => (ColourState::Red, true),
            (true, _) => (ColourState::Sat, false),
        };
    }
    if cf < cfg.min_clear || s == 0.0 {
        return (ColourState::None, false);
    }
    (ratios(cfg, prev, r, g, b, s), false)
}

fn ratios(cfg: &ColourCfg, prev: ColourState, r: u16, g: u16, b: u16, s: f64) -> ColourState {
    let (rf, gf, bf) = (f64::from(r) / s, f64::from(g) / s, f64::from(b) / s);
    let rt = cfg.red_r_frac
        - if prev == ColourState::Red {
            cfg.hyst
        } else {
            0.0
        };
    let gt = cfg.green_g_frac
        - if prev == ColourState::Green {
            cfg.hyst
        } else {
            0.0
        };
    let beats = |x: f64, a: f64, b: f64| cfg.margin <= 0.0 || x - a.max(b) >= cfg.margin;
    if rf >= rt && rf > gf && beats(rf, gf, bf) {
        ColourState::Red
    } else if gf >= gt && gf > rf && beats(gf, rf, bf) {
        ColourState::Green
    } else {
        ColourState::None
    }
}

/// Debounced state and its confidence: the share of the window (`window` samples, empty slots
/// count against it) that agrees with `state`, 0..1.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Debounced {
    pub state: ColourState,
    pub conf: f64,
    /// At least one vote for `state` was a low-confidence sample (ratios read while saturated).
    pub low_conf: bool,
}

/// ms: an identical raw sample (all four channels equal) arriving sooner than this after the
/// last counted one is the same ESP32 reading seen again in a second telemetry frame (20 Hz
/// telemetry vs one new sample about every 55 to 61 ms, see esp32/src/colour.rs) and is not
/// counted again. After this long an identical reading counts as a new sample (a steady dark or
/// saturated reading keeps moving the window).
pub const REPEAT_MS: f64 = 100.0;

/// ms: a gap this long between two frames (telemetry stalled) drops every vote before the new
/// sample counts, so votes from before the gap never decide the state after it (contract
/// point 6, review 2026-11-24).
pub const GAP_MS: f64 = 3.0 * REPEAT_MS;

/// ms: the same raw sample classified red or green for longer than this is counted as None (a
/// chip that still answers but stopped converting must not hold red or green forever).
pub const STUCK_MS: f64 = 1000.0;

/// Vote debouncer over the last `window` samples (contract point 4).
#[derive(Debug, Clone, Default)]
pub struct Debouncer {
    /// Oldest first, at most `window` long: (state, low confidence).
    hist: std::collections::VecDeque<(ColourState, bool)>,
    /// Samples counted so far (a repeated frame does not count): lets a caller tell a new vote
    /// from a repeat.
    pub samples: u64,
    /// Last counted raw sample [r, g, b, c], when it was last counted and when that exact sample
    /// was first seen (ms, caller's clock).
    last: Option<([u16; 4], f64, f64)>,
    /// Time of the previous frame with colour (gap check).
    prev_t: Option<f64>,
    out: Option<Debounced>,
}

impl Debouncer {
    pub fn new() -> Self {
        Self::default()
    }

    /// Feed one telemetry frame's colour (`None` = sensor missing or read failed) at time
    /// `t_ms`. `None` empties the window and returns `None` (robotd shows null); the window
    /// then refills from scratch. A gap of more than [`GAP_MS`] since the previous frame also
    /// empties it first. Returns the debounced state after this frame.
    pub fn push(&mut self, cfg: &ColourCfg, raw: Option<[u16; 4]>, t_ms: f64) -> Option<Debounced> {
        let Some(raw) = raw else {
            self.hist.clear();
            self.last = None;
            self.prev_t = None;
            self.out = None;
            return None;
        };
        if self.prev_t.is_some_and(|p| t_ms - p > GAP_MS) {
            self.hist.clear();
            self.last = None;
        }
        self.prev_t = Some(t_ms);
        let mut first = t_ms;
        if let Some((prev, at, since)) = self.last
            && prev == raw
        {
            if t_ms - at < REPEAT_MS {
                return self.out;
            }
            first = since;
        }
        self.last = Some((raw, t_ms, first));
        let window = cfg.window.max(1) as usize;
        let prev = self.out.map_or(ColourState::None, |d| d.state);
        let (mut st, low) = classify_ex(cfg, prev, raw[0], raw[1], raw[2], raw[3]);
        if t_ms - first > STUCK_MS && matches!(st, ColourState::Red | ColourState::Green) {
            st = ColourState::None;
        }
        self.samples += 1;
        self.hist.push_back((st, low));
        while self.hist.len() > window {
            self.hist.pop_front();
        }
        let count = |st: ColourState| self.hist.iter().filter(|&&(h, _)| h == st).count();
        let state = [ColourState::Red, ColourState::Green, ColourState::Sat]
            .into_iter()
            .find(|&st| count(st) >= cfg.votes as usize)
            .unwrap_or(ColourState::None);
        let conf = count(state) as f64 / window as f64;
        let low_conf = self.hist.iter().any(|&(h, l)| h == state && l);
        self.out = Some(Debounced {
            state,
            conf,
            low_conf,
        });
        self.out
    }

    /// The state after the last frame (None = no colour in the last frame).
    pub fn current(&self) -> Option<Debounced> {
        self.out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ColourState::{Green, None as No, Red, Sat};

    fn cfg() -> ColourCfg {
        ColourCfg::default()
    }

    #[test]
    fn classify_table() {
        let c = cfg();
        // (name, r, g, b, clear, expected)
        let rows: &[(&str, u16, u16, u16, u16, ColourState)] = &[
            ("dark", 10, 10, 10, 30, No),
            ("all zero", 0, 0, 0, 0, No),
            ("r+g+b = 0 with clear in range", 0, 0, 0, 500, No),
            ("clear just under min_clear", 90, 5, 4, 99, No),
            ("clear at min_clear", 90, 5, 4, 100, Red),
            ("clear just under sat_clear", 9000, 2000, 1000, 16127, Red),
            ("clear at sat_clear", 9000, 2000, 1000, 16128, Sat),
            ("saturated whatever the ratios", 0, 0, 0, 21504, Sat),
            ("red", 600, 200, 200, 1000, Red),
            ("red share just under 0.55", 54, 26, 20, 1000, No),
            ("red share at 0.55", 55, 25, 20, 1000, Red),
            ("green", 200, 500, 300, 1000, Green),
            ("green share just under 0.45", 30, 44, 26, 1000, No),
            ("green share at 0.45", 30, 45, 25, 1000, Green),
            ("blue/white", 300, 300, 400, 1000, No),
            ("yellow (r = g)", 450, 450, 100, 1000, No),
        ];
        for &(name, r, g, b, cl, want) in rows {
            assert_eq!(classify(&c, r, g, b, cl), want, "{name}");
        }
    }

    #[test]
    fn red_green_tie_is_none() {
        // Thresholds low enough that both shares pass: equal shares pick neither.
        let c = ColourCfg {
            red_r_frac: 0.3,
            green_g_frac: 0.3,
            ..cfg()
        };
        assert_eq!(classify(&c, 400, 400, 200, 1000), No);
        assert_eq!(classify(&c, 401, 400, 199, 1000), Red);
        assert_eq!(classify(&c, 400, 401, 199, 1000), Green);
    }

    const RED: [u16; 4] = [600, 200, 200, 1000];
    const GREEN: [u16; 4] = [200, 500, 300, 1000];
    const DARK: [u16; 4] = [1, 1, 1, 5];

    /// Distinct raw samples of the same colour (noise), like a real sensor.
    fn jit(s: [u16; 4], i: u16) -> [u16; 4] {
        [s[0] + i, s[1], s[2], s[3] + i]
    }

    #[test]
    fn debounce_votes_of_window() {
        let c = cfg();
        let mut d = Debouncer::new();
        let mut t = 0.0;
        let mut step = |d: &mut Debouncer, s: [u16; 4], i: u16| {
            t += 50.0;
            d.push(&c, Some(jit(s, i)), t).unwrap()
        };
        // 1 and 2 reds: not yet
        assert_eq!(step(&mut d, RED, 0).state, No);
        assert_eq!(step(&mut d, RED, 1).state, No);
        // 3 of 5: red, conf 3/5
        let o = step(&mut d, RED, 2);
        assert_eq!(o.state, Red);
        assert!((o.conf - 0.6).abs() < 1e-9, "{o:?}");
        let o = step(&mut d, RED, 3);
        assert!((o.conf - 0.8).abs() < 1e-9, "{o:?}");
        assert!((step(&mut d, RED, 4).conf - 1.0).abs() < 1e-9);
        // greens push reds out: [R R G G G]... red holds until 3 greens
        assert_eq!(step(&mut d, GREEN, 0).state, Red);
        assert_eq!(step(&mut d, GREEN, 1).state, Red);
        assert_eq!(step(&mut d, GREEN, 2).state, Green);
    }

    #[test]
    fn debounce_flicker_never_wins() {
        let c = cfg();
        let mut d = Debouncer::new();
        // alternating red / dark: at most 3 reds in 5 only when 3 land in the window
        let seq = [RED, DARK, RED, DARK, GREEN, DARK, RED, DARK, GREEN, DARK];
        for (i, s) in seq.iter().enumerate() {
            let o = d
                .push(&c, Some(jit(*s, i as u16)), 50.0 * i as f64)
                .unwrap();
            assert_eq!(o.state, No, "sample {i}: {o:?}");
        }
        // single red blips in a green stream: green holds
        let mut d = Debouncer::new();
        for i in 0..20u16 {
            let s = if i % 4 == 3 { RED } else { GREEN };
            let o = d.push(&c, Some(jit(s, i)), 50.0 * f64::from(i)).unwrap();
            if i >= 2 {
                assert_eq!(o.state, Green, "sample {i}: {o:?}");
            }
        }
    }

    #[test]
    fn repeated_frame_is_not_a_second_vote() {
        let c = cfg();
        let mut d = Debouncer::new();
        // two distinct red samples, each seen again in a second frame 25 ms later (within
        // REPEAT_MS): the copies are not votes.
        assert_eq!(d.push(&c, Some(jit(RED, 0)), 0.0).unwrap().state, No);
        assert_eq!(d.push(&c, Some(jit(RED, 0)), 25.0).unwrap().state, No);
        assert_eq!(d.push(&c, Some(jit(RED, 1)), 50.0).unwrap().state, No);
        assert_eq!(d.push(&c, Some(jit(RED, 1)), 75.0).unwrap().state, No);
        // the third distinct sample makes 3 votes
        assert_eq!(d.push(&c, Some(jit(RED, 2)), 100.0).unwrap().state, Red);
        // a steady identical reading still counts once per REPEAT_MS (window keeps moving)
        let mut d = Debouncer::new();
        let mut t = 0.0;
        let mut last = None;
        for _ in 0..6 {
            last = d.push(&c, Some(GREEN), t);
            t += 50.0;
        }
        // frames at 0, 50, 100, 150, 200, 250: counted at 0, 100, 200 -> 3 votes
        assert_eq!(last.unwrap().state, Green);
    }

    #[test]
    fn window_refills_after_none() {
        let c = cfg();
        let mut d = Debouncer::new();
        for i in 0..5u16 {
            d.push(&c, Some(jit(RED, i)), 50.0 * f64::from(i));
        }
        assert_eq!(d.current().unwrap().state, Red);
        // sensor lost: null, window emptied
        assert_eq!(d.push(&c, None, 300.0), None);
        assert_eq!(d.current(), None);
        // back: needs 3 fresh votes again (old reds are gone)
        let o = d.push(&c, Some(jit(RED, 9)), 350.0).unwrap();
        assert_eq!(o.state, No);
        assert!((o.conf - 0.0).abs() < 1e-9);
        assert_eq!(d.push(&c, Some(jit(RED, 10)), 400.0).unwrap().state, No);
        let o = d.push(&c, Some(jit(RED, 11)), 450.0).unwrap();
        assert_eq!(o.state, Red);
        // the same raw sample as before the gap is a new vote after None
        let mut d = Debouncer::new();
        d.push(&c, Some(RED), 0.0);
        d.push(&c, None, 10.0);
        d.push(&c, Some(RED), 20.0);
        assert_eq!(d.hist.len(), 1);
    }

    #[test]
    fn votes_before_a_telemetry_gap_are_dropped() {
        let c = cfg();
        let mut d = Debouncer::new();
        for i in 0..5u16 {
            d.push(&c, Some(jit(GREEN, i)), 50.0 * f64::from(i));
        }
        assert_eq!(d.current().unwrap().state, Green);
        // telemetry stalls 400 ms (no None frame), the lamp turned red meanwhile
        let o = d.push(&c, Some(jit(RED, 0)), 200.0 + 400.0).unwrap();
        assert_eq!(o.state, No, "{o:?}");
        assert_eq!(d.hist.len(), 1);
        // a gap of exactly GAP_MS keeps the window
        let mut d = Debouncer::new();
        for i in 0..3u16 {
            d.push(&c, Some(jit(GREEN, i)), 50.0 * f64::from(i));
        }
        let o = d.push(&c, Some(jit(GREEN, 9)), 100.0 + GAP_MS).unwrap();
        assert_eq!(o.state, Green);
        // then red votes take over normally
        for i in 0..3u16 {
            d.push(&c, Some(jit(RED, i)), 400.0 + 50.0 * f64::from(i + 1));
        }
        assert_eq!(d.current().unwrap().state, Red);
    }

    #[test]
    fn identical_red_or_green_for_over_a_second_is_none() {
        let c = cfg();
        for s in [GREEN, RED] {
            let mut d = Debouncer::new();
            let mut t = 0.0;
            let mut seen = Vec::new();
            while t <= 1600.0 {
                seen.push((t, d.push(&c, Some(s), t).unwrap().state));
                t += 50.0;
            }
            let want = if s == GREEN { Green } else { Red };
            assert!(seen.iter().any(|&(_, st)| st == want), "{seen:?}");
            assert_eq!(seen.last().unwrap().1, No, "{seen:?}");
            // a new (different) sample starts the clock again
            let o = d.push(&c, Some(jit(s, 1)), t);
            assert_eq!(d.last.unwrap().2, t, "{o:?}");
        }
    }

    #[test]
    fn unknown_colour_key_is_rejected() {
        let e = ColourCfg::from_toml_str("[colour]\nligth_mode = \"backup\"\n").unwrap_err();
        assert!(e.0.contains("ligth_mode"), "{e}");
    }

    #[test]
    fn saturated_debounces_to_sat() {
        let c = cfg();
        let mut d = Debouncer::new();
        let mut o = None;
        for i in 0..3u16 {
            o = d.push(&c, Some([9000, 3000, 2000, 20000 + i]), 50.0 * f64::from(i));
        }
        assert_eq!(o.unwrap().state, Sat);
        assert_eq!(Sat.name(), "sat");
    }

    #[test]
    fn committed_robot_toml_colour_parses() {
        let c = ColourCfg::from_toml_str(include_str!("../../../../../config/robot.toml")).unwrap();
        assert!(c.margin > 0.0 && c.green_votes >= 1, "{c:?}");
    }

    #[test]
    fn white_room_light_is_none_with_margin() {
        // room light 2026-11-24 check: R 59 G 44 B 27 C 129 -> rf 0.45: none either way
        let c = ColourCfg {
            margin: 0.15,
            red_r_frac: 0.45,
            ..cfg()
        };
        assert_eq!(classify(&c, 59, 44, 27, 129), No);
        // warm white: red share passes a low red_r_frac but does not beat g by the margin
        assert_eq!(classify(&c, 480, 330, 190, 1000), No);
        assert_eq!(
            classify(
                &ColourCfg {
                    margin: 0.0,
                    ..c.clone()
                },
                480,
                330,
                190,
                1000
            ),
            Red
        );
        // a real red lamp still passes
        assert_eq!(classify(&c, 700, 180, 120, 1000), Red);
        // green must beat red and blue (cyan-ish white fails)
        assert_eq!(classify(&c, 200, 450, 350, 1000), No);
        assert_eq!(classify(&c, 150, 600, 250, 1000), Green);
    }

    #[test]
    fn hysteresis_keeps_the_current_state() {
        let c = ColourCfg {
            hyst: 0.05,
            ..cfg()
        };
        // rf 0.52: below enter 0.55, above stay 0.50
        assert_eq!(classify_ex(&c, No, 52, 28, 20, 1000).0, No);
        assert_eq!(classify_ex(&c, Red, 52, 28, 20, 1000).0, Red);
        assert_eq!(classify_ex(&c, Green, 52, 28, 20, 1000).0, No);
        assert_eq!(classify_ex(&c, Green, 30, 42, 28, 1000).0, Green);
        assert_eq!(classify_ex(&c, No, 30, 42, 28, 1000).0, No);
        // the debouncer passes its state: red stays red through a dip that would not enter
        let mut d = Debouncer::new();
        for i in 0..3u16 {
            d.push(&c, Some(jit(RED, i)), 50.0 * f64::from(i));
        }
        for i in 3..8u16 {
            let o = d
                .push(&c, Some([52 + i, 28, 20, 1000 + i]), 50.0 * f64::from(i))
                .unwrap();
            assert_eq!(o.state, Red, "{i}");
        }
    }

    #[test]
    fn saturation_with_sat_channel() {
        let c = ColourCfg {
            sat_channel: 20000.0,
            ..cfg()
        };
        // clear saturated, channels not: ratios, low confidence
        assert_eq!(classify_ex(&c, No, 9000, 3000, 2000, 20000), (Red, true));
        assert_eq!(classify_ex(&c, No, 3000, 9000, 4000, 20000), (Green, true));
        // a saturated channel: never green; red stays red
        assert_eq!(classify_ex(&c, No, 5000, 21504, 4000, 21504), (Sat, false));
        assert_eq!(classify_ex(&c, No, 21504, 6000, 4000, 21504), (Red, true));
        assert_eq!(
            classify_ex(&c, No, 21504, 21504, 21504, 21504),
            (Sat, false)
        );
        // off (default): as before
        assert_eq!(
            classify_ex(&cfg(), No, 3000, 9000, 4000, 20000),
            (Sat, false)
        );
        // debounced low_conf flag
        let mut d = Debouncer::new();
        let mut o = None;
        for i in 0..3u16 {
            o = d.push(
                &c,
                Some([3000 + i, 9000, 4000, 20000 + i]),
                50.0 * f64::from(i),
            );
        }
        let o = o.unwrap();
        assert_eq!((o.state, o.low_conf), (Green, true));
        assert_eq!(d.samples, 3);
    }

    #[test]
    fn config_defaults_partial_and_bad_values() {
        let c = ColourCfg::from_toml_str("[run]\nmax_run_s = 1\n").unwrap();
        assert_eq!(c, ColourCfg::default());
        assert_eq!(c.light_mode, LightMode::Off);
        assert_eq!((c.votes, c.window), (3, 5));
        let c = ColourCfg::from_toml_str("[colour]\nlight_mode = \"backup\"\nmin_clear = 50\n")
            .unwrap();
        assert_eq!(c.light_mode, LightMode::Backup);
        assert_eq!(c.min_clear, 50.0);
        assert_eq!(c.sat_clear, 16128.0);
        let c = ColourCfg::from_toml_str("[colour]\nlight_mode = \"fuse\"\n").unwrap();
        assert_eq!(c.light_mode, LightMode::Fuse);
        for (bad, key) in [
            ("light_mode = \"on\"", "light_mode"),
            ("min_clear = -1", "min_clear"),
            ("sat_clear = 50", "sat_clear"),
            ("sat_clear = 70000", "sat_clear"),
            ("red_r_frac = 0", "red_r_frac"),
            ("green_g_frac = 1.5", "green_g_frac"),
            ("window = 0", "window"),
            ("window = 51", "window"),
            ("votes = 6", "votes"),
            ("votes = 2", "votes"),
            ("votes = 0", "votes"),
            ("votes = -1", "votes"),
            ("margin = 0.6", "margin"),
            ("hyst = 0.6", "hyst"),
            ("sat_channel = -1", "sat_channel"),
            ("green_votes = 0", "green_votes"),
            ("red_hold_ms = 9000", "red_hold_ms"),
            ("cam_red_conf = 2", "cam_red_conf"),
            ("cam_green_conf = -0.1", "cam_green_conf"),
            ("cam_green_frames = 0", "cam_green_frames"),
        ] {
            let e = ColourCfg::from_toml_str(&format!("[colour]\n{bad}\n")).unwrap_err();
            assert!(e.0.contains(key), "{bad}: {e}");
        }
        // votes 1 of window 1 is a valid (undebounced) setting
        assert!(ColourCfg::from_toml_str("[colour]\nvotes = 1\nwindow = 1\n").is_ok());
    }
}
