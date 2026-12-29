//! Local XShm diagnostic for moving a fixed-size X11 viewport.
//!
//! This only reads the current X11 desktop. It does not alter the desktop or
//! write image files. The default viewport is 1920x1080; top-left and maximum
//! reachable origins are always captured. Use `--size` and `--positions` to
//! adapt the diagnostic to another display or add intermediate samples.
//!
//!     cargo run -p eyepiece-capture --example x11-viewport -- [--display DISPLAY] [--size WIDTHxHEIGHT] [--positions X,Y;X,Y]
//!
//! Quote `--positions` so the shell does not interpret its semicolon:
//!
//!     cargo run -p eyepiece-capture --example x11-viewport -- --size 1280x720 --positions '320,180;640,360'
//!
//! The X server supplies its own root-window size; requested origins beyond
//! the available bounds are clamped by `X11Origin`. `--help` prints the usage.

#[cfg(all(target_os = "linux", feature = "x11"))]
mod diagnostic {
    use eyepiece_capture::x11::{X11Capture, X11Config};
    use eyepiece_capture::{Capture, CpuImage, FrameData, SyncMode};

    #[derive(Debug, PartialEq, Eq)]
    struct Options {
        display: Option<String>,
        width: u32,
        height: u32,
        positions: Vec<(u32, u32)>,
        help: bool,
    }

    impl Default for Options {
        fn default() -> Self {
            Self {
                display: None,
                width: 1920,
                height: 1080,
                positions: Vec::new(),
                help: false,
            }
        }
    }

    fn parse_size(value: &str) -> Result<(u32, u32), String> {
        let (width, height) = value
            .split_once('x')
            .ok_or_else(|| format!("invalid size {value:?}; expected WIDTHxHEIGHT"))?;
        if width.contains('x') || height.contains('x') {
            return Err(format!("invalid size {value:?}; expected WIDTHxHEIGHT"));
        }
        let width = width
            .parse::<u32>()
            .map_err(|_| format!("invalid width in size {value:?}"))?;
        let height = height
            .parse::<u32>()
            .map_err(|_| format!("invalid height in size {value:?}"))?;
        if width == 0 || height == 0 {
            return Err("viewport width and height must be nonzero".to_string());
        }
        Ok((width, height))
    }

    fn parse_positions(value: &str) -> Result<Vec<(u32, u32)>, String> {
        value
            .split(';')
            .map(|pair| {
                let (x, y) = pair
                    .split_once(',')
                    .ok_or_else(|| format!("invalid position {pair:?}; expected X,Y"))?;
                if y.contains(',') {
                    return Err(format!("invalid position {pair:?}; expected X,Y"));
                }
                let x = x
                    .parse::<u32>()
                    .map_err(|_| format!("invalid x coordinate in position {pair:?}"))?;
                let y = y
                    .parse::<u32>()
                    .map_err(|_| format!("invalid y coordinate in position {pair:?}"))?;
                Ok((x, y))
            })
            .collect()
    }

    fn parse_args<I, S>(args: I) -> Result<Options, String>
    where
        I: IntoIterator<Item = S>,
        S: Into<String>,
    {
        let mut options = Options::default();
        let mut args = args.into_iter().map(Into::into);
        while let Some(arg) = args.next() {
            match arg.as_str() {
                "--help" | "-h" => options.help = true,
                "--display" => {
                    let value = args
                        .next()
                        .ok_or_else(|| "--display requires a DISPLAY name".to_string())?;
                    if value.is_empty() {
                        return Err("--display must not be empty".to_string());
                    }
                    options.display = Some(value);
                }
                "--size" => {
                    let value = args
                        .next()
                        .ok_or_else(|| "--size requires WIDTHxHEIGHT".to_string())?;
                    (options.width, options.height) = parse_size(&value)?;
                }
                "--positions" => {
                    let value = args
                        .next()
                        .ok_or_else(|| "--positions requires one or more X,Y pairs".to_string())?;
                    let positions = parse_positions(&value)?;
                    if positions.is_empty() {
                        return Err("--positions requires at least one X,Y pair".to_string());
                    }
                    options.positions.extend(positions);
                }
                _ => return Err(format!("unknown argument {arg:?}")),
            }
        }
        Ok(options)
    }

    fn checksum(data: &[u8]) -> u64 {
        data.iter().fold(0xcbf2_9ce4_8422_2325, |hash, byte| {
            (hash ^ u64::from(*byte)).wrapping_mul(0x0000_0100_0000_01b3)
        })
    }

    fn validate_frame_metadata(
        width: u32,
        height: u32,
        stride: usize,
        data_len: usize,
        expected: (u32, u32),
    ) -> Result<usize, String> {
        if (width, height) != expected {
            return Err(format!(
                "captured X11 image dimensions are {}x{}, expected {}x{}",
                width, height, expected.0, expected.1
            ));
        }

        let min_stride = (width as usize)
            .checked_mul(4)
            .ok_or_else(|| "captured X11 image row size overflows".to_string())?;
        if stride < min_stride {
            return Err(format!(
                "captured X11 image stride {stride} is smaller than the {min_stride}-byte row"
            ));
        }

        let required_len = stride
            .checked_mul(height as usize)
            .ok_or_else(|| "captured X11 image buffer size overflows".to_string())?;
        if data_len < required_len {
            return Err(format!(
                "captured X11 image buffer is {data_len} bytes, expected at least {required_len}"
            ));
        }
        Ok(required_len)
    }

    fn usage() -> &'static str {
        "Usage: x11-viewport [--display DISPLAY] [--size WIDTHxHEIGHT] [--positions X,Y;X,Y]\n\
         Defaults: DISPLAY from the environment, viewport 1920x1080.\n\
         Top-left and maximum reachable origins are always sampled.\n\
         Quote --positions when invoking through a shell."
    }

    fn print_image(
        origin: (u32, u32),
        image: CpuImage,
        expected: (u32, u32),
    ) -> Result<(), String> {
        let data_len = validate_frame_metadata(
            image.width,
            image.height,
            image.stride,
            image.data.len(),
            expected,
        )?;
        println!(
            "actual_origin={},{} dimensions={}x{} checksum_fnv1a64={:016x}",
            origin.0,
            origin.1,
            image.width,
            image.height,
            checksum(&image.data[..data_len])
        );
        Ok(())
    }

    pub fn run() -> Result<(), String> {
        let options = match parse_args(std::env::args().skip(1)) {
            Ok(options) => options,
            Err(error) => {
                eprintln!("{error}\n{}", usage());
                std::process::exit(2);
            }
        };
        if options.help {
            println!("{}", usage());
            return Ok(());
        }

        let config = X11Config {
            display: options.display,
            region: Some((options.width, options.height, 0, 0)),
            fps: 60.0,
            sync: SyncMode::Timer,
            vblank_device: String::new(),
            gap: None,
        };
        let (mut capture, origin) = X11Capture::open_controlled(&config)?;
        let (max_x, max_y) = origin.max_origin();
        println!("{}; maximum_origin={},{}", capture.describe(), max_x, max_y);

        let mut positions = vec![(0, 0)];
        positions.extend(options.positions);
        positions.extend([(0, max_y), (max_x, 0), (max_x, max_y)]);
        for requested in positions {
            let actual = origin.set_origin(requested.0, requested.1);
            println!("requested_origin={},{}", requested.0, requested.1);
            let frame = capture
                .next_frame(true)?
                .ok_or_else(|| "X11 capture returned no frame".to_string())?;
            match frame.data {
                FrameData::Cpu(image) => {
                    print_image(actual, image, (options.width, options.height))?
                }
                _ => return Err("X11 capture returned a non-CPU frame".to_string()),
            }
        }
        Ok(())
    }

    #[cfg(test)]
    mod tests {
        use super::*;

        #[test]
        fn defaults_to_full_hd_and_environment_display() {
            assert_eq!(
                parse_args(Vec::<String>::new()).unwrap(),
                Options::default()
            );
        }

        #[test]
        fn parses_custom_view_size_and_origin_list() {
            let options = parse_args([
                "--display",
                ":7",
                "--size",
                "1280x720",
                "--positions",
                "0,12;640,360;999,500",
            ])
            .unwrap();
            assert_eq!(
                options,
                Options {
                    display: Some(":7".to_string()),
                    width: 1280,
                    height: 720,
                    positions: vec![(0, 12), (640, 360), (999, 500)],
                    help: false,
                }
            );
        }

        #[test]
        fn rejects_malformed_and_empty_arguments() {
            for args in [
                vec!["--size", "1920"],
                vec!["--size", "0x1080"],
                vec!["--size", "nope x1080"],
                vec!["--positions", "10"],
                vec!["--positions", "1,2;"],
                vec!["--display"],
                vec!["--unknown"],
            ] {
                assert!(parse_args(args.clone()).is_err(), "accepted {args:?}");
            }
        }

        #[test]
        fn checksum_is_fnv1a_64() {
            assert_eq!(checksum(b""), 0xcbf2_9ce4_8422_2325);
            assert_eq!(checksum(b"hello"), 0xa430_d846_80aa_bd0b);
        }

        #[test]
        fn validates_frame_metadata_and_required_buffer_length() {
            assert_eq!(validate_frame_metadata(2, 3, 12, 36, (2, 3)), Ok(36));
            assert_eq!(validate_frame_metadata(2, 3, 16, 48, (2, 3)), Ok(48));
        }

        #[test]
        fn rejects_malformed_frame_metadata() {
            assert!(validate_frame_metadata(3, 3, 12, 36, (2, 3))
                .unwrap_err()
                .contains("expected 2x3"));
            assert!(validate_frame_metadata(2, 3, 7, 21, (2, 3))
                .unwrap_err()
                .contains("stride"));
            assert!(
                validate_frame_metadata(1, 2, usize::MAX, usize::MAX, (1, 2))
                    .unwrap_err()
                    .contains("overflows")
            );
            assert!(validate_frame_metadata(2, 3, 8, 23, (2, 3))
                .unwrap_err()
                .contains("expected at least 24"));
        }
    }
}

#[cfg(all(target_os = "linux", feature = "x11"))]
fn main() {
    if let Err(error) = diagnostic::run() {
        eprintln!("x11-viewport: {error}");
        std::process::exit(1);
    }
}

#[cfg(not(all(target_os = "linux", feature = "x11")))]
fn main() {
    eprintln!("x11-viewport requires Linux and the eyepiece-capture x11 feature");
}
