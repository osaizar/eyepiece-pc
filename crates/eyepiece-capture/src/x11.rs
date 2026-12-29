//! X11 capture via MIT-SHM (XShmGetImage of the root window). No root needed.
//! On Wayland this only sees XWayland windows (KDE: black) — use kms or pipewire there.
//! Paced by a timer, or by DRM vblank (`sync vblank`, needs read access to the card node).

use crate::cursor::{self, PointerShape, ShapeKind};
use crate::kms::VblankClock;
use crate::pacer::Pacer;
use crate::*;
use eyepiece_link::clock::mono_us;
use x11rb::connection::{Connection, RequestConnection};
use x11rb::protocol::shm::ConnectionExt as _;
use x11rb::protocol::xfixes;
use x11rb::protocol::xfixes::ConnectionExt as _;
use x11rb::protocol::xproto::ImageFormat;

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
    /// Include the XFixes cursor image in captured CPU frames.
    pub cursor: bool,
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
    cursor: Option<X11Cursor>,
    pacer: Pacer,
    vblank: Option<VblankClock>,
}

struct X11Cursor {
    serial: Option<u32>,
    shape: Option<PointerShape>,
}

impl X11Cursor {
    fn open(conn: &x11rb::rust_connection::RustConnection) -> Result<Self, String> {
        let advertised = conn
            .extension_information(xfixes::X11_EXTENSION_NAME)
            .map_err(|e| format!("query XFixes extension: {e}"))?;
        if advertised.is_none() {
            return Err(
                "X11 cursor capture was requested, but the X server does not advertise XFixes; \
                 enable/install XFixes or turn off --x11-cursor"
                    .into(),
            );
        }
        let version = conn
            .xfixes_query_version(2, 0)
            .map_err(|e| format!("XFixes cursor capture requires XFixes 2.0: {e}"))?
            .reply()
            .map_err(|e| format!("XFixes cursor capture requires XFixes 2.0: {e}"))?;
        if version.major_version < 2 {
            return Err(format!(
                "X11 cursor capture requires XFixes 2.0 or newer (server has {}.{})",
                version.major_version, version.minor_version
            ));
        }
        Ok(Self {
            serial: None,
            shape: None,
        })
    }

    fn composite(
        &mut self,
        conn: &x11rb::rust_connection::RustConnection,
        data: &mut [u8],
        width: u32,
        height: u32,
        stride: usize,
        origin: (u32, u32),
    ) -> Result<(), String> {
        let image = conn
            .xfixes_get_cursor_image()
            .map_err(|e| format!("XFixes GetCursorImage: {e}"))?
            .reply()
            .map_err(|e| format!("XFixes GetCursorImage: {e}"))?;
        if image.width == 0 || image.height == 0 {
            return Ok(());
        }
        if self.serial != Some(image.cursor_serial) {
            self.shape = Some(xfixes_shape(
                image.width,
                image.height,
                &image.cursor_image,
            )?);
            self.serial = Some(image.cursor_serial);
        }
        let Some(shape) = self.shape.as_ref() else {
            return Ok(());
        };
        let (left, top) = cursor_root_to_viewport(image.x, image.y, image.xhot, image.yhot, origin);
        let mut frame = cursor::Image {
            data,
            width,
            height,
            stride,
        };
        if !cursor::already_shown(&mut frame, shape, left, top) {
            cursor::draw(&mut frame, shape, left, top);
        }
        Ok(())
    }
}

/// Converts XFixes' premultiplied 0xAARRGGBB cursor pixels into straight-alpha BGRA for the shared
/// cursor compositor. XFixes x/y are the hotspot's root coordinates, not the shape's top-left.
fn xfixes_shape(width: u16, height: u16, pixels: &[u32]) -> Result<PointerShape, String> {
    let count = usize::from(width)
        .checked_mul(usize::from(height))
        .ok_or_else(|| "XFixes cursor dimensions overflow".to_string())?;
    if pixels.len() < count {
        return Err(format!(
            "XFixes cursor image is truncated ({} pixels, expected {count})",
            pixels.len()
        ));
    }
    let bytes = count
        .checked_mul(4)
        .ok_or_else(|| "XFixes cursor image size overflows address space".to_string())?;
    let mut data = Vec::with_capacity(bytes);
    for pixel in &pixels[..count] {
        let alpha = ((*pixel >> 24) & 0xff) as u8;
        let straight = |channel: u8| {
            if alpha == 0 {
                0
            } else {
                ((u16::from(channel) * 255 + u16::from(alpha) / 2) / u16::from(alpha)).min(255)
                    as u8
            }
        };
        data.extend_from_slice(&[
            straight((*pixel & 0xff) as u8),
            straight(((*pixel >> 8) & 0xff) as u8),
            straight(((*pixel >> 16) & 0xff) as u8),
            alpha,
        ]);
    }
    Ok(PointerShape {
        kind: ShapeKind::Color,
        width: u32::from(width),
        height: u32::from(height),
        pitch: u32::from(width) * 4,
        data,
    })
}

/// Convert XFixes' root-space hotspot position to the cursor bitmap's top-left in a viewport.
fn cursor_root_to_viewport(
    root_x: i16,
    root_y: i16,
    hot_x: u16,
    hot_y: u16,
    origin: (u32, u32),
) -> (i32, i32) {
    (
        i32::from(root_x) - i32::from(hot_x) - origin.0 as i32,
        i32::from(root_y) - i32::from(hot_y) - origin.1 as i32,
    )
}

// the shm pointer is only used from the capture thread
unsafe impl Send for X11Capture {}

impl X11Capture {
    pub fn open(cfg: &X11Config) -> Result<X11Capture, String> {
        let (conn, screen) = x11rb::connect(cfg.display.as_deref()).map_err(|e| format!("X11 connect: {e}"))?;
        let cursor = if cfg.cursor {
            Some(X11Cursor::open(&conn)?)
        } else {
            None
        };
        let scr = &conn.setup().roots[screen];
        let root = scr.root;
        let (w, h, x, y) = cfg.region.unwrap_or((scr.width_in_pixels as u32, scr.height_in_pixels as u32, 0, 0));
        if scr.root_depth != 24 && scr.root_depth != 32 {
            return Err(format!("X11 root depth {} not supported (need 24/32)", scr.root_depth));
        }
        conn.shm_query_version().map_err(|e| e.to_string())?.reply().map_err(|e| format!("MIT-SHM unavailable: {e}"))?;
        let size = (w * h * 4) as usize;
        let shmid = unsafe { libc::shmget(libc::IPC_PRIVATE, size, libc::IPC_CREAT | 0o600) };
        if shmid < 0 {
            return Err(format!("shmget: {}", std::io::Error::last_os_error()));
        }
        let addr = unsafe { libc::shmat(shmid, std::ptr::null(), 0) } as *mut u8;
        // mark for removal now: freed when both we and the server detach
        let seg = conn.generate_id().map_err(|e| e.to_string())?;
        let r = conn.shm_attach(seg, shmid as u32, false).map_err(|e| e.to_string())?.check();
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
        Ok(X11Capture {
            conn,
            root,
            seg,
            shmid,
            addr,
            w,
            h,
            x: x as i16,
            y: y as i16,
            cursor,
            pacer: Pacer::new(cfg.fps, refresh),
            vblank,
        })
    }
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
        self.conn
            .shm_get_image(self.root, self.x, self.y, self.w as u16, self.h as u16, !0, ImageFormat::Z_PIXMAP.into(), self.seg, 0)
            .map_err(|e| e.to_string())?
            .reply()
            .map_err(|e| format!("XShmGetImage: {e}"))?;
        let n = (self.w * self.h * 4) as usize;
        let mut data = unsafe { std::slice::from_raw_parts(self.addr, n) }.to_vec();
        if let Some(cursor) = &mut self.cursor {
            cursor.composite(
                &self.conn,
                &mut data,
                self.w,
                self.h,
                self.w as usize * 4,
                (self.x as u32, self.y as u32),
            )?;
        }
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
        format!("x11 {}x{}+{}+{} (XShm, {})", self.w, self.h, self.x, self.y, if self.vblank.is_some() { "vblank" } else { "timer" })
    }
    fn refresh_hz(&self) -> Option<f64> {
        self.vblank.as_ref().map(|v| v.refresh_hz())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn xfixes_hotspot_is_translated_from_root_to_viewport_space() {
        assert_eq!(cursor_root_to_viewport(120, 75, 4, 9, (100, 50)), (16, 16));
        assert_eq!(cursor_root_to_viewport(2, 3, 5, 6, (0, 0)), (-3, -3));
        assert_eq!(cursor_root_to_viewport(100, 50, 0, 0, (100, 50)), (0, 0));
    }

    #[test]
    fn xfixes_premultiplied_argb_converts_to_straight_bgra() {
        let shape = xfixes_shape(3, 1, &[0x8040_2010, 0xffab_cd01, 0x0001_0203]).unwrap();
        assert_eq!(shape.kind, ShapeKind::Color);
        assert_eq!(shape.pitch, 12);
        assert_eq!(
            shape.data,
            [
                0x20, 0x40, 0x80, 0x80,
                0x01, 0xcd, 0xab, 0xff,
                0x00, 0x00, 0x00, 0x00,
            ]
        );
        assert!(xfixes_shape(2, 1, &[0]).is_err());
    }

    #[test]
    fn xfixes_semitransparent_pixels_are_not_darkened_by_a_second_multiplication() {
        let shape = xfixes_shape(1, 1, &[0x8040_2010]).unwrap();
        let mut data = vec![100, 100, 100, 0];
        cursor::draw(
            &mut cursor::Image {
                data: &mut data,
                width: 1,
                height: 1,
                stride: 4,
            },
            &shape,
            0,
            0,
        );
        assert_eq!(&data[..3], &[66, 82, 114]);
    }

    #[test]
    fn xfixes_cursor_alpha_composites_and_auto_skips_already_visible_shape() {
        let shape = xfixes_shape(
            4,
            4,
            &(0..16)
                .map(|i| {
                    if (5..=10).contains(&i) {
                        0xffff_ffff
                    } else {
                        0xff00_0000
                    }
                })
                .collect::<Vec<_>>(),
        )
        .unwrap();
        let mut frame_data = vec![100u8; 8 * 8 * 4];
        {
            let mut frame = cursor::Image {
                data: &mut frame_data,
                width: 8,
                height: 8,
                stride: 32,
            };
            assert!(!cursor::already_shown(&mut frame, &shape, 2, 2));
            cursor::draw(&mut frame, &shape, 2, 2);
            assert!(cursor::already_shown(&mut frame, &shape, 2, 2));
            assert_eq!(&frame.data[(2 * 8 + 2) * 4..][..3], &[0, 0, 0]);
        }
        let once = frame_data.clone();
        {
            let mut frame = cursor::Image {
                data: &mut frame_data,
                width: 8,
                height: 8,
                stride: 32,
            };
            if !cursor::already_shown(&mut frame, &shape, 2, 2) {
                cursor::draw(&mut frame, &shape, 2, 2);
            }
        }
        assert_eq!(frame_data, once);
    }

    #[test]
    fn xfixes_shape_draw_clips_to_viewport() {
        let shape = xfixes_shape(2, 2, &[0xffff_0000; 4]).unwrap();
        let mut frame_data = vec![0u8; 2 * 2 * 4];
        cursor::draw(
            &mut cursor::Image {
                data: &mut frame_data,
                width: 2,
                height: 2,
                stride: 8,
            },
            &shape,
            -1,
            -1,
        );
        assert_eq!(&frame_data[..3], &[0, 0, 255]);
        assert_eq!(&frame_data[4..7], &[0, 0, 0]);
    }
}
