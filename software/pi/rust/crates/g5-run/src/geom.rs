//! Camera bearing -> axle bearing (the camera is off-centre, so its bearing to a near bottle
//! differs from the bearing the robot must turn by). Robot frame: x right, y forward, origin at
//! the axle midpoint; bearings + = left, degrees.

use crate::config::CameraCfg;

/// How far away the bottle is, for the conversion.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum BottleRange {
    /// Camera-to-bottle range in mm (vision `dist_mm`).
    Camera(f64),
    /// Bottle's forward distance from the axle in mm (front ToF in axle terms, or the default).
    AxleY(f64),
}

/// Axle bearing (deg, + = left) of a bottle the camera sees at `cam_bearing_deg` (+ = left; the
/// camera's `yaw_deg` is added). None if the geometry has no answer (bottle behind the camera).
pub fn camera_to_axle_bearing(
    cam: &CameraCfg,
    cam_bearing_deg: f32,
    range: BottleRange,
) -> Option<f32> {
    let b = (cam_bearing_deg as f64 + cam.yaw_deg).to_radians();
    let d = match range {
        BottleRange::Camera(d) => d,
        BottleRange::AxleY(y) => {
            let c = b.cos();
            if c < 0.05 {
                return None;
            }
            (y - cam.y_mm) / c
        }
    };
    if !(d.is_finite() && d > 0.0) {
        return None;
    }
    let x = cam.x_mm - d * b.sin();
    let y = cam.y_mm + d * b.cos();
    if y <= 0.0 {
        return None;
    }
    Some((-x).atan2(y).to_degrees() as f32)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sim_cam() -> CameraCfg {
        CameraCfg {
            x_mm: 80.0,
            y_mm: 102.0,
            yaw_deg: 0.0,
        }
    }

    #[test]
    fn sim_numbers_offset_camera() {
        // bottle at axle frame (44 right, 490 ahead); camera at (80, 102)
        let (bx, by) = (44.0f64, 490.0f64);
        let cam = sim_cam();
        let b_cam = (-(bx - cam.x_mm)).atan2(by - cam.y_mm).to_degrees() as f32;
        assert!((b_cam - 5.30).abs() < 0.01, "{b_cam}");
        let want = (-bx).atan2(by).to_degrees() as f32; // -5.13
        assert!((want + 5.13).abs() < 0.01, "{want}");
        // from the vision range (camera to bottle)
        let d = ((bx - cam.x_mm).powi(2) + (by - cam.y_mm).powi(2)).sqrt();
        let a = camera_to_axle_bearing(&cam, b_cam, BottleRange::Camera(d)).unwrap();
        assert!((a - want).abs() < 0.01, "{a}");
        // from a front reading in axle terms (bottle y = 490)
        let a = camera_to_axle_bearing(&cam, b_cam, BottleRange::AxleY(490.0)).unwrap();
        assert!((a - want).abs() < 0.01, "{a}");
        // from the default range (500 mm ahead of the axle): close, right sign
        let a = camera_to_axle_bearing(&cam, b_cam, BottleRange::AxleY(500.0)).unwrap();
        assert!((a - want).abs() < 0.3, "{a}");
        assert!(a < -4.5, "{a}");
    }

    #[test]
    fn centred_camera_is_identity_and_yaw_adds() {
        let cam = CameraCfg {
            x_mm: 0.0,
            y_mm: 0.0,
            yaw_deg: 0.0,
        };
        let a = camera_to_axle_bearing(&cam, 12.0, BottleRange::Camera(400.0)).unwrap();
        assert!((a - 12.0).abs() < 1e-4);
        let cam = CameraCfg {
            x_mm: 0.0,
            y_mm: 0.0,
            yaw_deg: 3.0,
        };
        let a = camera_to_axle_bearing(&cam, 12.0, BottleRange::AxleY(400.0)).unwrap();
        assert!((a - 15.0).abs() < 1e-4);
        assert!(camera_to_axle_bearing(&sim_cam(), 0.0, BottleRange::AxleY(50.0)).is_none());
    }
}
