//! X11 capture via MIT-SHM (XShmGetImage of the root window). No root needed.
//! On Wayland this only sees XWayland windows (KDE: black) — use kms or pipewire there.
//! Paced by a timer, or by DRM vblank (`sync vblank`, needs read access to the card node).

use crate::kms::VblankClock;
use crate::pacer::Pacer;
use crate::*;
use eyepiece_link::clock::mono_us;
use std::sync::{
    atomic::{AtomicU64, Ordering},
    Arc,
};
use x11rb::connection::Connection;
use x11rb::protocol::randr::ConnectionExt as RandrConnectionExt;
use x11rb::protocol::shm::ConnectionExt as _;
use x11rb::protocol::xproto::ImageFormat;

const X11_COORD_MAX: u32 = i16::MAX as u32;
const MAX_GAP_WIDTH: u32 = 512;

/// Cloneable latest-value control for an X11 capture viewport.
///
/// Origins are clamped to the viewport's valid range before being published.
/// A capture reads the most recently published origin immediately before each
/// XShm request; intermediate updates are intentionally not queued.
#[derive(Clone)]
pub struct X11Origin {
    packed: Arc<AtomicU64>,
    max_x: u32,
    max_y: u32,
}

impl X11Origin {
    /// Publishes an origin, clamped to the maximum valid root-window position.
    /// Returns the effective origin.
    pub fn set_origin(&self, x: u32, y: u32) -> (u32, u32) {
        let origin = (x.min(self.max_x), y.min(self.max_y));
        self.packed
            .store(pack_origin(origin.0, origin.1), Ordering::Release);
        origin
    }

    /// Returns the most recently published effective origin.
    pub fn get(&self) -> (u32, u32) {
        unpack_origin(self.packed.load(Ordering::Acquire))
    }

    /// Maximum reachable origin, after accounting for root bounds and X11's
    /// signed 16-bit request coordinates.
    pub fn max_origin(&self) -> (u32, u32) {
        (self.max_x, self.max_y)
    }
}

fn pack_origin(x: u32, y: u32) -> u64 {
    u64::from(x) | (u64::from(y) << 32)
}

fn unpack_origin(packed: u64) -> (u32, u32) {
    (packed as u32, (packed >> 32) as u32)
}

#[derive(Debug, Clone)]
pub struct X11Config {
    /// display name (None = $DISPLAY)
    pub display: Option<String>,
    /// capture region (w, h, x, y); None = whole root window
    pub region: Option<(u32, u32, i32, i32)>,
    pub fps: f64,
    pub sync: SyncMode,
    /// DRM device used for vblank pacing
    pub vblank_device: String,
    /// Optional solid-color overlay at adjacent RandR monitor seams.
    pub gap: Option<X11Gap>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct X11Gap {
    /// Width of the seam band in captured desktop pixels. Zero disables it.
    pub width: u32,
    /// RGB color.
    pub color: [u8; 3],
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct GapRect {
    x0: i32,
    y0: i32,
    x1: i32,
    y1: i32,
}

pub struct X11Capture {
    conn: x11rb::rust_connection::RustConnection,
    root: u32,
    seg: u32,
    shmid: i32,
    addr: *mut u8,
    w: u32,
    h: u32,
    x: i16,
    y: i16,
    dynamic_origin: Option<Arc<AtomicU64>>,
    gaps: Vec<GapRect>,
    gap_color: [u8; 3],
    pacer: Pacer,
    vblank: Option<VblankClock>,
}

// the shm pointer is only used from the capture thread
unsafe impl Send for X11Capture {}

impl X11Capture {
    pub fn open(cfg: &X11Config) -> Result<X11Capture, String> {
        Self::open_inner(cfg, false).map(|(capture, _)| capture)
    }

    /// Opens a fixed-size viewport with a cloneable handle for moving its
    /// origin. The viewport dimensions come from `cfg.region`; when omitted,
    /// the initial viewport covers the entire root window.
    pub fn open_controlled(cfg: &X11Config) -> Result<(X11Capture, X11Origin), String> {
        let (capture, origin) = Self::open_inner(cfg, true)?;
        let origin = origin
            .ok_or_else(|| "controlled X11 open did not create an origin handle".to_string())?;
        Ok((capture, origin))
    }

    fn open_inner(
        cfg: &X11Config,
        controlled: bool,
    ) -> Result<(X11Capture, Option<X11Origin>), String> {
        let (conn, screen) =
            x11rb::connect(cfg.display.as_deref()).map_err(|e| format!("X11 connect: {e}"))?;
        let scr = &conn.setup().roots[screen];
        let root = scr.root;
        let root_w = u32::from(scr.width_in_pixels);
        let root_h = u32::from(scr.height_in_pixels);
        let (w, h, requested_x, requested_y) = cfg.region.unwrap_or((root_w, root_h, 0, 0));
        if scr.root_depth != 24 && scr.root_depth != 32 {
            return Err(format!(
                "X11 root depth {} not supported (need 24/32)",
                scr.root_depth
            ));
        }
        let (max_x, max_y) = validate_viewport(root_w, root_h, w, h)?;
        let (gaps, gap_color) = match cfg.gap.filter(|gap| gap.width > 0) {
            Some(gap) => {
                if gap.width > MAX_GAP_WIDTH {
                    return Err(format!(
                        "X11 monitor seam gap width must be at most {MAX_GAP_WIDTH} pixels"
                    ));
                }
                let monitors = conn
                    .randr_get_monitors(root, true)
                    .map_err(|e| format!("query XRandR monitors: {e}"))?
                    .reply()
                    .map_err(|e| format!("query XRandR monitors: {e}"))?;
                let monitors = monitors
                    .monitors
                    .iter()
                    .map(|monitor| {
                        (
                            i32::from(monitor.x),
                            i32::from(monitor.y),
                            i32::from(monitor.width),
                            i32::from(monitor.height),
                        )
                    })
                    .collect::<Vec<_>>();
                (monitor_gap_rects(&monitors, gap.width), gap.color)
            }
            None => (Vec::new(), [0, 0, 0]),
        };
        if !controlled {
            validate_fixed_origin(requested_x, requested_y, max_x, max_y)?;
        }
        let initial_origin = (
            u32::try_from(requested_x).unwrap_or(0).min(max_x),
            u32::try_from(requested_y).unwrap_or(0).min(max_y),
        );
        let dynamic_origin = controlled.then(|| {
            Arc::new(AtomicU64::new(pack_origin(
                initial_origin.0,
                initial_origin.1,
            )))
        });
        let origin_handle = dynamic_origin.as_ref().map(|packed| X11Origin {
            packed: Arc::clone(packed),
            max_x,
            max_y,
        });
        let x = i16::try_from(initial_origin.0)
            .map_err(|_| "X11 x origin exceeds request coordinate range".to_string())?;
        let y = i16::try_from(initial_origin.1)
            .map_err(|_| "X11 y origin exceeds request coordinate range".to_string())?;
        conn.shm_query_version()
            .map_err(|e| e.to_string())?
            .reply()
            .map_err(|e| format!("MIT-SHM unavailable: {e}"))?;
        let size = usize::try_from(w)
            .ok()
            .and_then(|width| {
                usize::try_from(h)
                    .ok()
                    .and_then(|height| width.checked_mul(height))
            })
            .and_then(|pixels| pixels.checked_mul(4))
            .ok_or_else(|| "X11 capture buffer size overflows address space".to_string())?;
        let shmid = unsafe { libc::shmget(libc::IPC_PRIVATE, size, libc::IPC_CREAT | 0o600) };
        if shmid < 0 {
            return Err(format!("shmget: {}", std::io::Error::last_os_error()));
        }
        let addr = unsafe { libc::shmat(shmid, std::ptr::null(), 0) } as *mut u8;
        if addr == (-1isize) as *mut u8 {
            unsafe { libc::shmctl(shmid, libc::IPC_RMID, std::ptr::null_mut()) };
            return Err(format!("shmat: {}", std::io::Error::last_os_error()));
        }
        // mark for removal now: freed when both we and the server detach
        let seg = conn.generate_id().map_err(|e| e.to_string())?;
        let r = conn
            .shm_attach(seg, shmid as u32, false)
            .map_err(|e| e.to_string())?
            .check();
        unsafe { libc::shmctl(shmid, libc::IPC_RMID, std::ptr::null_mut()) };
        r.map_err(|e| format!("XShmAttach: {e} (remote X server?)"))?;
        let vblank = if cfg.sync == SyncMode::Vblank {
            match VblankClock::open(&cfg.vblank_device) {
                Ok(v) => Some(v),
                Err(e) => {
                    eprintln!("[eyepiece-pc] x11: no vblank clock ({e}), timer pacing");
                    None
                }
            }
        } else {
            None
        };
        let refresh = vblank.as_ref().map(|v| v.refresh_hz());
        Ok((
            X11Capture {
                conn,
                root,
                seg,
                shmid,
                addr,
                w,
                h,
                x,
                y,
                dynamic_origin,
                gaps,
                gap_color,
                pacer: Pacer::new(cfg.fps, refresh),
                vblank,
            },
            origin_handle,
        ))
    }
}

fn monitor_gap_rects(monitors: &[(i32, i32, i32, i32)], width: u32) -> Vec<GapRect> {
    if width == 0 {
        return Vec::new();
    }
    let half = (width / 2) as i32;
    let band = |coordinate: i32, from: i32, to: i32| GapRect {
        x0: coordinate - half,
        y0: from,
        x1: coordinate - half + width as i32,
        y1: to,
    };
    let mut result = Vec::new();
    for (i, &(ax, ay, aw, ah)) in monitors.iter().enumerate() {
        for &(bx, by, bw, bh) in &monitors[i + 1..] {
            let vertical_from = ay.max(by);
            let vertical_to = (ay + ah).min(by + bh);
            if vertical_from < vertical_to {
                if ax + aw == bx {
                    result.push(band(ax + aw, vertical_from, vertical_to));
                } else if bx + bw == ax {
                    result.push(band(bx + bw, vertical_from, vertical_to));
                }
            }
            let horizontal_from = ax.max(bx);
            let horizontal_to = (ax + aw).min(bx + bw);
            if horizontal_from < horizontal_to {
                if ay + ah == by {
                    result.push(GapRect {
                        x0: horizontal_from,
                        y0: ay + ah - half,
                        x1: horizontal_to,
                        y1: ay + ah - half + width as i32,
                    });
                } else if by + bh == ay {
                    result.push(GapRect {
                        x0: horizontal_from,
                        y0: by + bh - half,
                        x1: horizontal_to,
                        y1: by + bh - half + width as i32,
                    });
                }
            }
        }
    }
    result
}

fn paint_gaps(
    data: &mut [u8],
    width: u32,
    height: u32,
    origin: (u32, u32),
    gaps: &[GapRect],
    color: [u8; 3],
) {
    if gaps.is_empty() {
        return;
    }
    let stride = width as usize * 4;
    let view_x0 = origin.0 as i32;
    let view_y0 = origin.1 as i32;
    let view_x1 = view_x0 + width as i32;
    let view_y1 = view_y0 + height as i32;
    let pixel = [color[2], color[1], color[0], 0];
    for gap in gaps {
        let x0 = gap.x0.max(view_x0);
        let y0 = gap.y0.max(view_y0);
        let x1 = gap.x1.min(view_x1);
        let y1 = gap.y1.min(view_y1);
        if x0 >= x1 || y0 >= y1 {
            continue;
        }
        for y in y0..y1 {
            let row = (y - view_y0) as usize * stride;
            let start = row + (x0 - view_x0) as usize * 4;
            let end = row + (x1 - view_x0) as usize * 4;
            for px in data[start..end].chunks_exact_mut(4) {
                px.copy_from_slice(&pixel);
            }
        }
    }
}

fn validate_viewport(root_w: u32, root_h: u32, w: u32, h: u32) -> Result<(u32, u32), String> {
    if w == 0 || h == 0 {
        return Err("X11 viewport dimensions must be nonzero".to_string());
    }
    if w > u32::from(u16::MAX) || h > u32::from(u16::MAX) {
        return Err("X11 viewport dimensions exceed protocol limits".to_string());
    }
    if w > root_w || h > root_h {
        return Err(format!(
            "X11 viewport {w}x{h} exceeds root window {root_w}x{root_h}"
        ));
    }
    // XShmGetImage uses signed 16-bit coordinates. The intersection with root
    // bounds is the maximum position that can be represented and captured.
    Ok((
        (root_w - w).min(X11_COORD_MAX),
        (root_h - h).min(X11_COORD_MAX),
    ))
}

fn validate_fixed_origin(x: i32, y: i32, max_x: u32, max_y: u32) -> Result<(), String> {
    if x < 0 || y < 0 || x as u32 > max_x || y as u32 > max_y {
        return Err(format!(
            "X11 fixed origin ({x},{y}) is outside valid range 0..={max_x}, 0..={max_y}"
        ));
    }
    Ok(())
}

impl Drop for X11Capture {
    fn drop(&mut self) {
        let _ = self.conn.shm_detach(self.seg);
        let _ = self.conn.flush();
        unsafe { libc::shmdt(self.addr as *const _) };
        let _ = self.shmid;
    }
}

impl Capture for X11Capture {
    fn next_frame(&mut self, _force: bool) -> Result<Option<Frame>, String> {
        let t = loop {
            let t = match &self.vblank {
                Some(v) => v.wait().unwrap_or_else(mono_us),
                None => {
                    eyepiece_link::clock::sleep_until_us(self.pacer.next_due());
                    mono_us()
                }
            };
            if self.pacer.due(t) {
                self.pacer.taken(t);
                break t;
            }
        };
        let origin = self
            .dynamic_origin
            .as_ref()
            .map(|packed| unpack_origin(packed.load(Ordering::Acquire)))
            .unwrap_or((self.x as u32, self.y as u32));
        let (x, y) = (origin.0 as i16, origin.1 as i16);
        self.conn
            .shm_get_image(
                self.root,
                x,
                y,
                self.w as u16,
                self.h as u16,
                !0,
                ImageFormat::Z_PIXMAP.into(),
                self.seg,
                0,
            )
            .map_err(|e| e.to_string())?
            .reply()
            .map_err(|e| format!("XShmGetImage: {e}"))?;
        let n = self.w as usize * self.h as usize * 4;
        let mut data = unsafe { std::slice::from_raw_parts(self.addr, n) }.to_vec();
        paint_gaps(
            &mut data,
            self.w,
            self.h,
            origin,
            &self.gaps,
            self.gap_color,
        );
        Ok(Some(Frame {
            t_us: t,
            t_ready_us: mono_us(),
            data: FrameData::Cpu(CpuImage {
                width: self.w,
                height: self.h,
                stride: self.w as usize * 4,
                format: CpuFormat::Bgrx,
                data,
            }),
        }))
    }
    fn describe(&self) -> String {
        let (x, y) = self
            .dynamic_origin
            .as_ref()
            .map(|packed| unpack_origin(packed.load(Ordering::Acquire)))
            .unwrap_or((self.x as u32, self.y as u32));
        format!(
            "x11 {}x{}+{}+{} (XShm, {})",
            self.w,
            self.h,
            x,
            y,
            if self.vblank.is_some() {
                "vblank"
            } else {
                "timer"
            }
        )
    }
    fn refresh_hz(&self) -> Option<f64> {
        self.vblank.as_ref().map(|v| v.refresh_hz())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn origin_packing_round_trips_coordinate_extremes() {
        for origin in [
            (0, 0),
            (1, 2),
            (i16::MAX as u32, u16::MAX as u32),
            (u32::MAX, u32::MAX),
        ] {
            assert_eq!(unpack_origin(pack_origin(origin.0, origin.1)), origin);
        }
    }

    #[test]
    fn viewport_bounds_are_limited_by_root_and_request_coordinates() {
        assert_eq!(validate_viewport(1920, 1080, 1280, 720), Ok((640, 360)));
        assert_eq!(
            validate_viewport(65535, 65535, 100, 100),
            Ok((i16::MAX as u32, i16::MAX as u32))
        );
        assert_eq!(validate_viewport(640, 480, 640, 480), Ok((0, 0)));
    }

    #[test]
    fn invalid_viewport_sizes_are_rejected() {
        assert!(validate_viewport(640, 480, 0, 100).is_err());
        assert!(validate_viewport(640, 480, 100, 0).is_err());
        assert!(validate_viewport(640, 480, 641, 480).is_err());
        assert!(validate_viewport(65535, 480, 65536, 1).is_err());
    }

    #[test]
    fn dynamic_origin_clamps_to_maximum_valid_position() {
        let packed = Arc::new(AtomicU64::new(pack_origin(10, 20)));
        let origin = X11Origin {
            packed,
            max_x: 640,
            max_y: 360,
        };

        assert_eq!(origin.get(), (10, 20));
        assert_eq!(origin.set_origin(700, 200), (640, 200));
        assert_eq!(origin.get(), (640, 200));
        assert_eq!(origin.set_origin(u32::MAX, u32::MAX), (640, 360));
        assert_eq!(origin.max_origin(), (640, 360));
    }

    #[test]
    fn fixed_origin_validation_rejects_negative_and_out_of_bounds_requests() {
        assert!(validate_fixed_origin(-1, 0, 640, 360).is_err());
        assert!(validate_fixed_origin(0, -1, 640, 360).is_err());
        assert!(validate_fixed_origin(641, 0, 640, 360).is_err());
        assert!(validate_fixed_origin(0, 361, 640, 360).is_err());
        assert_eq!(validate_fixed_origin(640, 360, 640, 360), Ok(()));
    }

    #[test]
    fn adjacent_monitor_seams_create_centered_bands_only_over_overlap() {
        assert_eq!(
            monitor_gap_rects(&[(0, 0, 100, 100), (100, 20, 100, 60)], 5),
            vec![GapRect {
                x0: 98,
                y0: 20,
                x1: 103,
                y1: 80
            }]
        );
        assert!(monitor_gap_rects(&[(0, 0, 100, 100), (110, 0, 100, 100)], 5).is_empty());
        assert!(monitor_gap_rects(&[(0, 0, 100, 100), (100, 0, 100, 100)], 0).is_empty());
    }

    #[test]
    fn seam_overlay_clips_to_viewport_and_writes_rgb_as_bgrx() {
        let mut data = vec![255; 4 * 3 * 2];
        paint_gaps(
            &mut data,
            3,
            2,
            (2, 0),
            &[GapRect {
                x0: 3,
                y0: 0,
                x1: 5,
                y1: 2,
            }],
            [1, 2, 3],
        );
        assert_eq!(&data[0..4], &[255; 4]);
        assert_eq!(&data[4..8], &[3, 2, 1, 0]);
        assert_eq!(&data[8..12], &[3, 2, 1, 0]);
        assert_eq!(&data[12..16], &[255; 4]);
    }
}
