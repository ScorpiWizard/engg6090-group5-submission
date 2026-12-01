//! What robotd sends to the ESP32 (one leg) and what comes back.
//! robotd maps these 1:1 onto the protocol v1 `Leg` / `LegDone` (deg -> cdeg on the wire).

use serde::{Deserialize, Serialize};

/// Which wall a follow-wall leg tracks (also the side of a `SideOpen` stop).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum WallSide {
    Left,
    Right,
    Both,
    Auto,
}

/// How a leg ends (besides timeout, max distance and abort). Axle terms.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum Stop {
    /// Axle travel in mm.
    Distance { mm: u16 },
    /// Axle-to-front-obstacle distance in mm (the ESP32 converts with the front ToF offset).
    FrontWall { mm: u16 },
    /// The side wall disappears. `min_mm` = 0 means "ESP32 default threshold".
    SideOpen { side: WallSide, min_mm: u16 },
    /// Front ToF reading (along the beam, mm) to stop at; the device creeps at
    /// `limits.object_speed_mm_s` near it. Used by the bottle approach.
    Object { mm: u16 },
    /// Like `Object`, but the host vouches that the target is the bottle (camera-aimed
    /// approach with a fresh sighting). Wire name pending in core.
    ObjectConfirmed { mm: u16 },
    /// Only timeout / max distance / abort end the leg.
    None,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum LegKind {
    /// setpoint_mm = axle-to-wall distance, 0 = corridor centre.
    FollowWall {
        side: WallSide,
        setpoint_mm: u16,
        stop: Stop,
    },
    /// Gyro heading hold.
    Straight { stop: Stop },
    /// Relative in-place turn, degrees, + = left (CCW).
    Turn { deg: f32 },
    /// Straight backwards `mm` of axle travel (no rear sensor; the ESP32 caps the speed at
    /// limits.reverse_speed_mm_s and mm at limits.reverse_max_mm). LegDone dist_mm is negative.
    Reverse { mm: u16 },
    /// Bottle aim with the front ToF: sweep +-`half_width_deg` around the current heading at
    /// `speed_mm_s` deg/s (0 = device default), then turn to the centre of the closest
    /// reading within `max_range_mm`. LegDone: Done with yaw_deg = heading change and
    /// dist_mm = closest front reading (along the beam); SensorLost = nothing found (heading
    /// back at the start). Wire: half_width_cdeg = deg x 100.
    ScanAim {
        half_width_deg: f32,
        max_range_mm: u16,
    },
}

/// One leg as robotd sends it. `id` is the wire id (unique per run, 1..), `name` the route id
/// (`in3`, `in3.turn`, `approach`, `approach.turn`, `after_inbound`).
/// For `Turn` legs `speed_mm_s` carries the turn rate in deg/s (the wire Leg has one speed field).
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct LegCmd {
    pub id: u16,
    pub name: String,
    pub kind: LegKind,
    pub speed_mm_s: u16,
    pub timeout_ms: u32,
    pub max_dist_mm: u16,
}

/// How a leg ended (protocol v1 `LegResult`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum LegResult {
    Done,
    Timeout,
    MaxDistance,
    Aborted,
    TooClose,
    SensorLost,
    Refused,
    Stalled,
}

impl LegResult {
    /// Results that earn one slower retry of the same leg. TooClose is not retried (a retry
    /// would drive at the same obstacle again).
    pub fn is_retryable(self) -> bool {
        matches!(
            self,
            LegResult::Timeout
                | LegResult::MaxDistance
                | LegResult::SensorLost
                | LegResult::Stalled
        )
    }
}
