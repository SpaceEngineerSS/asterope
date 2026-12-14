//! Frames of real cameras, solved blind by the command-line tool, against
//! the values on record.
//!
//! The frames are not kept in the repository:
//! `node scripts/fetch-real-frames.mjs` puts them under `data/raw/real`
//! (85 MB) and checks them against the recorded SHA-256. Without them the
//! test reports so and passes. With them,
//! `cargo test --release -p asterope-cli --test real_frames -- --nocapture`
//! solves each (about half a minute a frame) and fails when a frame is no
//! longer solved, its camera has changed, or its residual or its distance
//! from an independent calibration has grown.
//!
//! `REAL_FRAMES_RECORD=1` prints the lines of `reference/real_frames.csv`
//! instead of comparing with them.

use std::path::PathBuf;
use std::process::Command;

const REFERENCE: &str = include_str!("reference/real_frames.csv");
const HEADER: &str = "file,measurements,equidistant,fov_x_deg,k1,ra_deg,dec_deg,roll_deg,rms_arcsec,matches,off_axis_deg,edge_median_deg,edge_worst_deg";

const FOV_TOLERANCE: f64 = 0.05;
const K1_TOLERANCE: f64 = 0.005;
const POINTING_TOLERANCE: f64 = 0.02;
const RMS_GROWTH: f64 = 1.05;
const MATCHES_LOST: f64 = 2.0;
/// The distance from the network's calibration may grow by this factor
/// and by this much, degrees, and no more.
const EDGE_GROWTH: f64 = 1.05;
const EDGE_SLACK: f64 = 0.005;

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

fn apart(a: f64, b: f64) -> f64 {
    let d = (a - b).rem_euclid(360.0);
    d.min(360.0 - d)
}

/// The number before `unit` that follows `label` in a line of text.
fn after(text: &str, label: &str) -> Option<f64> {
    let rest = text[text.find(label)? + label.len()..].trim_start();
    rest.split_whitespace().next()?.parse().ok()
}

struct Solved {
    equidistant: String,
    fov: f64,
    k1: f64,
    ra: f64,
    dec: f64,
    roll: f64,
    rms: f64,
    matches: f64,
    /// Mean angle of the measured pixels from the axis, and the median and
    /// worst distance between the two calibrations there, degrees.
    edge: Option<(f64, f64, f64)>,
}

fn solve(frame: &PathBuf, measurements: Option<&PathBuf>) -> Option<Solved> {
    let output = Command::new(env!("CARGO_BIN_EXE_asterope"))
        .arg("solve")
        .arg(frame)
        .arg("--json")
        .output()
        .unwrap();
    let json = String::from_utf8(output.stdout).unwrap();
    let summary = json.split("\"stars\"").next().unwrap();
    if !summary.contains("\"solved\":true") {
        return None;
    }
    let edge = measurements.and_then(|file| {
        let output = Command::new(env!("CARGO_BIN_EXE_asterope"))
            .arg("compare-ecsv")
            .arg(frame)
            .arg(file)
            .output()
            .unwrap();
        let text = String::from_utf8(output.stdout).unwrap();
        Some((
            after(&text, "points at")?,
            after(&text, "median")?,
            after(&text, "worst")?,
        ))
    });
    Some(Solved {
        equidistant: field(summary, "equidistant").to_string(),
        fov: number(summary, "fov_x_deg"),
        k1: number(summary, "k1"),
        ra: number(summary, "ra_deg"),
        dec: number(summary, "dec_deg"),
        roll: number(summary, "roll_deg"),
        rms: number(summary, "rms_arcsec"),
        matches: number(summary, "matches"),
        edge,
    })
}

#[test]
fn real_frames_solve_as_on_record() {
    let folder = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../data/raw/real");
    let rows: Vec<Vec<&str>> = REFERENCE
        .lines()
        .skip(1)
        .map(|line| line.split(',').collect())
        .collect();
    assert_eq!(REFERENCE.lines().next(), Some(HEADER));
    if !rows.iter().all(|row| folder.join(row[0]).is_file()) {
        println!(
            "data/raw/real is not complete: the real frames were not solved \
             (node scripts/fetch-real-frames.mjs)"
        );
        return;
    }
    let recording = std::env::var("REAL_FRAMES_RECORD").is_ok();
    if recording {
        println!("{HEADER}");
    }
    let mut failures = Vec::new();
    for row in &rows {
        let file = row[0];
        let measurements = (!row[1].is_empty()).then(|| folder.join(row[1]));
        let solved = solve(&folder.join(file), measurements.as_ref());
        if recording {
            match solved {
                Some(s) => {
                    let edge = s.edge.map_or(",,".to_string(), |(off, median, worst)| {
                        format!("{off},{median},{worst}")
                    });
                    println!(
                        "{file},{},{},{},{},{},{},{},{},{},{edge}",
                        row[1], s.equidistant, s.fov, s.k1, s.ra, s.dec, s.roll, s.rms, s.matches
                    );
                }
                None => println!("{file},{},unsolved,,,,,,,,,,", row[1]),
            }
            continue;
        }
        let value = |index: usize| row[index].parse::<f64>().unwrap();
        if row[2] == "unsolved" {
            println!(
                "{file}: not solved on record, {}",
                if solved.is_some() {
                    "solved now"
                } else {
                    "nor now"
                }
            );
            continue;
        }
        let Some(s) = solved else {
            failures.push(format!("{file}: no longer solved"));
            continue;
        };
        let mut wrong = Vec::new();
        if s.equidistant != row[2] {
            wrong.push("lens".to_string());
        }
        if (s.fov - value(3)).abs() > FOV_TOLERANCE {
            wrong.push(format!("field {}", s.fov));
        }
        if (s.k1 - value(4)).abs() > K1_TOLERANCE {
            wrong.push(format!("k1 {}", s.k1));
        }
        let cos_dec = value(6).to_radians().cos();
        if apart(s.ra, value(5)) * cos_dec > POINTING_TOLERANCE
            || (s.dec - value(6)).abs() > POINTING_TOLERANCE
            || apart(s.roll, value(7)) > 5.0 * POINTING_TOLERANCE
        {
            wrong.push(format!("pointing {} {} {}", s.ra, s.dec, s.roll));
        }
        if s.rms > value(8) * RMS_GROWTH {
            wrong.push(format!("residual {}", s.rms));
        }
        if s.matches < value(9) - MATCHES_LOST {
            wrong.push(format!("{} stars", s.matches));
        }
        let mut line = format!(
            "{file}: field {}, k1 {}, {} stars, {} arcsec RMS",
            s.fov, s.k1, s.matches, s.rms
        );
        if !row[11].is_empty() {
            match s.edge {
                Some((_, median, worst)) => {
                    line += &format!(", {median} deg median and {worst} worst from the network's calibration (on record {} and {})", row[11], row[12]);
                    if median > value(11) * EDGE_GROWTH + EDGE_SLACK {
                        wrong.push(format!("edge median {median}"));
                    }
                }
                None => wrong.push("no comparison".to_string()),
            }
        }
        println!("{line}");
        if !wrong.is_empty() {
            failures.push(format!("{file}: {}", wrong.join(", ")));
        }
    }
    assert!(failures.is_empty(), "{failures:#?}");
}
