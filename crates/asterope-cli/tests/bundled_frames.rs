//! The two real frames that ship with the workbench, solved blind by the
//! command-line tool, against the values on record. A change to the
//! solver or to the lens fit has to pass here: the frames stay solved, the
//! camera found stays the same and the residual does not grow.
//!
//! The frames are `web/public/samples/orion-winter-triangle.jpg` (a
//! photograph, 52 degrees) and `meteor-camera-usl00b.png` (a Global Meteor
//! Network camera, 88 degree lens). A missing frame fails the test.

use std::path::PathBuf;
use std::process::Command;

const REFERENCE: &str = include_str!("reference/bundled_frames.csv");

/// Most the field of view may move, degrees.
const FOV_TOLERANCE: f64 = 0.05;
const K1_TOLERANCE: f64 = 0.005;
/// Most the pointing may move, degrees: a fraction of a pixel.
const POINTING_TOLERANCE: f64 = 0.02;
/// The residual may grow by this factor and no more.
const RMS_GROWTH: f64 = 1.05;
const MATCHES_LOST: f64 = 2.0;

/// The value of `"key": ...` in a flat JSON object.
fn field<'a>(json: &'a str, key: &str) -> &'a str {
    let tagged = format!("\"{key}\":");
    let start = json
        .find(&tagged)
        .unwrap_or_else(|| panic!("no {key} in {json}"))
        + tagged.len();
    let rest = json[start..].trim_start();
    let end = rest.find([',', '}']).unwrap_or(rest.len());
    rest[..end].trim()
}

fn number(json: &str, key: &str) -> f64 {
    field(json, key)
        .parse()
        .unwrap_or_else(|_| panic!("{key} is not a number in {json}"))
}

/// Smallest difference between two angles in degrees.
fn apart(a: f64, b: f64) -> f64 {
    let d = (a - b).rem_euclid(360.0);
    d.min(360.0 - d)
}

#[test]
fn bundled_frames_solve_as_on_record() {
    let samples = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../web/public/samples");
    let mut rows = 0;
    for line in REFERENCE.lines().skip(1) {
        let columns: Vec<&str> = line.split(',').collect();
        let [file, equidistant, fov, k1, ra, dec, roll, rms, matches] = columns[..] else {
            panic!("bad reference line: {line}");
        };
        let value = |text: &str| text.parse::<f64>().unwrap();
        let path = samples.join(file);
        assert!(path.is_file(), "{} is missing", path.display());

        let output = Command::new(env!("CARGO_BIN_EXE_asterope"))
            .arg("solve")
            .arg(&path)
            .arg("--json")
            .output()
            .unwrap();
        let json = String::from_utf8(output.stdout).unwrap();
        // The list of stars follows the summary; the summary is flat.
        let summary = json.split("\"stars\"").next().unwrap();
        assert_eq!(field(summary, "solved"), "true", "{file}: {json}");
        assert_eq!(field(summary, "equidistant"), equidistant, "{file}: lens");

        let found_fov = number(summary, "fov_x_deg");
        let found_rms = number(summary, "rms_arcsec");
        let found_matches = number(summary, "matches");
        println!(
            "{file}: field {found_fov} deg, k1 {}, {found_matches} stars, {found_rms} arcsec RMS",
            number(summary, "k1")
        );
        assert!(
            (found_fov - value(fov)).abs() <= FOV_TOLERANCE,
            "{file}: field {found_fov}"
        );
        assert!(
            (number(summary, "k1") - value(k1)).abs() <= K1_TOLERANCE,
            "{file}: k1"
        );
        let cos_dec = value(dec).to_radians().cos();
        assert!(
            apart(number(summary, "ra_deg"), value(ra)) * cos_dec <= POINTING_TOLERANCE,
            "{file}: right ascension"
        );
        assert!(
            (number(summary, "dec_deg") - value(dec)).abs() <= POINTING_TOLERANCE,
            "{file}: declination"
        );
        assert!(
            apart(number(summary, "roll_deg"), value(roll)) <= 5.0 * POINTING_TOLERANCE,
            "{file}: roll"
        );
        assert!(
            found_rms <= value(rms) * RMS_GROWTH,
            "{file}: residual {found_rms}"
        );
        assert!(
            found_matches >= value(matches) - MATCHES_LOST,
            "{file}: {found_matches} stars matched"
        );
        rows += 1;
    }
    assert_eq!(rows, 2);
}
