//! A solved camera as FITS world coordinates, with its lens.
//!
//! The World Coordinate System keywords say where on the sky each pixel
//! of an image looks (Greisen & Calabretta 2002; Calabretta & Greisen
//! 2002). A pinhole camera is the gnomonic projection `TAN`; a lens that
//! maps the angle from the axis to the distance from the center is the
//! zenithal equidistant projection `ARC`, exactly. What is left, the
//! Brown-Conrady distortion, goes into the polynomials of the Simple
//! Imaging Polynomial convention (Shupe et al. 2005).
//!
//! SIP corrects pixel offsets before the linear step: with `(u, v)` the
//! offsets from `CRPIX`, the undistorted offsets are
//! `(u + A(u, v), v + B(u, v))`. The camera model runs the other way, from
//! undistorted to distorted, and is a polynomial in that direction, so
//! the reverse polynomials `AP` and `BP` are the model itself, term for
//! term. `A` and `B` are its inverse, which is no polynomial; they are
//! fitted by least squares over the detector, to the lowest order (up to
//! 9) that leaves under a hundredth of a pixel.

use alloc::format;
use alloc::string::String;
use alloc::vec;
use alloc::vec::Vec;

use asterope_core::camera::{Camera, Projection};
use asterope_core::math::{atan, atan2, cos, hypot, sin, tan, Mat3, Vec3, DEG};

/// Highest order a SIP polynomial may have.
pub const MAX_ORDER: usize = 9;
const SIDE: usize = MAX_ORDER + 1;

/// Coefficients of `u^p v^q`, indexed `[p][q]`.
pub type Polynomial = [[f64; SIDE]; SIDE];

const ZERO: Polynomial = [[0.0; SIDE]; SIDE];

/// Declination of a direction, radians.
fn declination(direction: Vec3) -> f64 {
    atan2(direction.z, hypot(direction.x, direction.y))
}

fn power(base: f64, exponent: usize) -> f64 {
    let mut out = 1.0;
    for _ in 0..exponent {
        out *= base;
    }
    out
}

#[derive(Clone, Debug, PartialEq)]
pub struct Sip {
    pub a_order: usize,
    pub a: Polynomial,
    pub b: Polynomial,
    pub ap_order: usize,
    pub ap: Polynomial,
    pub bp: Polynomial,
    /// Largest distance, pixels, between a pixel and where `A`, `B` and
    /// then `AP`, `BP` take it back to, over the detector.
    pub round_trip_px: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Wcs {
    /// `TAN` for a pinhole, `ARC` for an equidistant lens.
    pub projection: Projection,
    /// Right ascension and declination of the reference point, degrees.
    pub crval: [f64; 2],
    /// The reference pixel, counted from one.
    pub crpix: [f64; 2],
    /// Degrees per pixel: rows are (east, north), columns the two pixel axes.
    pub cd: [[f64; 2]; 2],
    pub sip: Option<Sip>,
}

fn monomial(p: usize, q: usize) -> Polynomial {
    let mut out = ZERO;
    if let Some(cell) = out.get_mut(p).and_then(|row| row.get_mut(q)) {
        *cell = 1.0;
    }
    out
}

fn scaled(a: &Polynomial, factor: f64) -> Polynomial {
    let mut out = *a;
    for cell in out.iter_mut().flatten() {
        *cell *= factor;
    }
    out
}

fn sum(a: &Polynomial, b: &Polynomial) -> Polynomial {
    let mut out = *a;
    for (cell, other) in out.iter_mut().flatten().zip(b.iter().flatten()) {
        *cell += other;
    }
    out
}

/// Product, with terms above the highest order dropped.
fn product(a: &Polynomial, b: &Polynomial) -> Polynomial {
    let mut out = ZERO;
    for (p, row) in a.iter().enumerate() {
        for (q, left) in row.iter().enumerate() {
            if *left == 0.0 {
                continue;
            }
            for (r, other) in b.iter().enumerate() {
                for (s, right) in other.iter().enumerate() {
                    if p + q + r + s <= MAX_ORDER {
                        if let Some(cell) = out.get_mut(p + r).and_then(|row| row.get_mut(q + s)) {
                            *cell += left * right;
                        }
                    }
                }
            }
        }
    }
    out
}

fn value(a: &Polynomial, u: f64, v: f64) -> f64 {
    // Horner in both variables.
    let mut total = 0.0;
    for row in a.iter().rev() {
        let mut inner = 0.0;
        for cell in row.iter().rev() {
            inner = inner * v + cell;
        }
        total = total * u + inner;
    }
    total
}

fn order(a: &Polynomial, b: &Polynomial) -> usize {
    let mut highest = 0;
    for polynomial in [a, b] {
        for (p, row) in polynomial.iter().enumerate() {
            for (q, cell) in row.iter().enumerate() {
                if *cell != 0.0 {
                    highest = highest.max(p + q);
                }
            }
        }
    }
    highest
}

/// Solves a dense system by elimination with partial pivoting.
fn solve(mut a: Vec<Vec<f64>>, mut b: Vec<f64>) -> Option<Vec<f64>> {
    let n = b.len();
    for pivot in 0..n {
        let best = (pivot..n).max_by(|i, j| {
            let size = |row: &usize| {
                a.get(*row)
                    .and_then(|r| r.get(pivot))
                    .map_or(0.0, |v| v.abs())
            };
            size(i).total_cmp(&size(j))
        })?;
        a.swap(pivot, best);
        b.swap(pivot, best);
        let lead = a.get(pivot)?.clone();
        let diagonal = *lead.get(pivot)?;
        if !(diagonal.abs() > 1.0e-300) {
            return None;
        }
        let lead_b = *b.get(pivot)?;
        for row in (pivot + 1)..n {
            let factor = a.get(row)?.get(pivot)? / diagonal;
            if factor != 0.0 {
                for (cell, from) in a.get_mut(row)?.iter_mut().zip(lead.iter()) {
                    *cell -= factor * from;
                }
                *b.get_mut(row)? -= factor * lead_b;
            }
        }
    }
    let mut x = vec![0.0; n];
    for row in (0..n).rev() {
        let mut total = *b.get(row)?;
        for column in (row + 1)..n {
            total -= a.get(row)?.get(column)? * x.get(column)?;
        }
        *x.get_mut(row)? = total / a.get(row)?.get(row)?;
    }
    x.iter().all(|v| v.is_finite()).then_some(x)
}

/// The reverse polynomials: distorted offsets less undistorted ones, as a
/// polynomial in the undistorted offsets.
fn reverse(camera: &Camera) -> (Polynomial, Polynomial) {
    let d = camera.distortion;
    let x = scaled(&monomial(1, 0), 1.0 / camera.fx);
    let y = scaled(&monomial(0, 1), 1.0 / camera.fy);
    let r2 = sum(&product(&x, &x), &product(&y, &y));
    let r4 = product(&r2, &r2);
    let r6 = product(&r4, &r2);
    let radial = sum(
        &monomial(0, 0),
        &sum(
            &sum(&scaled(&r2, d.k1), &scaled(&r4, d.k2)),
            &scaled(&r6, d.k3),
        ),
    );
    let xy = product(&x, &y);
    let xd = sum(
        &product(&x, &radial),
        &sum(
            &scaled(&xy, 2.0 * d.p1),
            &scaled(&sum(&r2, &scaled(&product(&x, &x), 2.0)), d.p2),
        ),
    );
    let yd = sum(
        &product(&y, &radial),
        &sum(
            &scaled(&sum(&r2, &scaled(&product(&y, &y), 2.0)), d.p1),
            &scaled(&xy, 2.0 * d.p2),
        ),
    );
    (scaled(&xd, camera.fx), scaled(&yd, camera.fy))
}

/// The forward polynomials of one order, fitted over the detector.
fn forward(camera: &Camera, order: usize) -> Option<(Polynomial, Polynomial)> {
    const GRID: usize = 24;
    let terms: Vec<(usize, usize)> = (2..=order)
        .flat_map(|degree| (0..=degree).map(move |p| (p, degree - p)))
        .collect();
    // Offsets are scaled to about one so that high powers stay comparable.
    let span = f64::from(camera.width.max(camera.height));
    let n = terms.len();
    let mut normal = vec![vec![0.0; n]; n];
    let (mut right_a, mut right_b) = (vec![0.0; n], vec![0.0; n]);
    let mut basis = vec![0.0; n];
    // Chebyshev points, closer together toward the edges: a least-squares
    // fit on them keeps the largest error down, which on evenly spaced
    // points grows in the corners.
    let node =
        |index: usize| 0.5 * (1.0 - cos(core::f64::consts::PI * index as f64 / (GRID - 1) as f64));
    for row in 0..GRID {
        for column in 0..GRID {
            let u = f64::from(camera.width - 1) * node(column) - camera.cx;
            let v = f64::from(camera.height - 1) * node(row) - camera.cy;
            let (x, y) = camera.distortion.undistort(u / camera.fx, v / camera.fy);
            let (du, dv) = (camera.fx * x - u, camera.fy * y - v);
            for (value, (p, q)) in basis.iter_mut().zip(&terms) {
                *value = power(u / span, *p) * power(v / span, *q);
            }
            for (i, left) in basis.iter().enumerate() {
                *right_a.get_mut(i)? += left * du;
                *right_b.get_mut(i)? += left * dv;
                for (cell, other) in normal.get_mut(i)?.iter_mut().zip(&basis) {
                    *cell += left * other;
                }
            }
        }
    }
    let unpack = |solution: Vec<f64>| {
        let mut out = ZERO;
        for (coefficient, (p, q)) in solution.iter().zip(&terms) {
            if let Some(cell) = out.get_mut(*p).and_then(|row| row.get_mut(*q)) {
                *cell = coefficient / power(span, *p + *q);
            }
        }
        out
    };
    Some((
        unpack(solve(normal.clone(), right_a)?),
        unpack(solve(normal, right_b)?),
    ))
}

/// Largest error of the forward polynomials against the camera's own
/// inverse, pixels, over a grid finer than the one they were fitted on.
fn forward_error(camera: &Camera, a: &Polynomial, b: &Polynomial) -> f64 {
    const GRID: usize = 37;
    let mut worst: f64 = 0.0;
    for row in 0..GRID {
        for column in 0..GRID {
            let u = f64::from(camera.width - 1) * column as f64 / (GRID - 1) as f64 - camera.cx;
            let v = f64::from(camera.height - 1) * row as f64 / (GRID - 1) as f64 - camera.cy;
            let (x, y) = camera.distortion.undistort(u / camera.fx, v / camera.fy);
            worst = worst.max(hypot(
                camera.fx * x - u - value(a, u, v),
                camera.fy * y - v - value(b, u, v),
            ));
        }
    }
    worst
}

fn sip_of(camera: &Camera) -> Option<Sip> {
    if camera.distortion.is_identity() {
        return None;
    }
    let (ap, bp) = reverse(camera);
    let ap = sum(&ap, &scaled(&monomial(1, 0), -1.0));
    let bp = sum(&bp, &scaled(&monomial(0, 1), -1.0));
    let ap_order = order(&ap, &bp).max(2);
    let mut best: Option<(usize, Polynomial, Polynomial, f64)> = None;
    for candidate in 2..=MAX_ORDER {
        let Some((a, b)) = forward(camera, candidate) else {
            continue;
        };
        let error = forward_error(camera, &a, &b);
        if best.as_ref().is_none_or(|(.., least)| error < *least) {
            best = Some((candidate, a, b, error));
        }
        if error < 0.01 {
            break;
        }
    }
    let (a_order, a, b, _) = best?;
    // There and back: through the fitted polynomials and the exact ones.
    let mut round_trip: f64 = 0.0;
    for row in 0..25 {
        for column in 0..25 {
            let u = f64::from(camera.width - 1) * f64::from(column) / 24.0 - camera.cx;
            let v = f64::from(camera.height - 1) * f64::from(row) / 24.0 - camera.cy;
            let (iu, iv) = (u + value(&a, u, v), v + value(&b, u, v));
            round_trip = round_trip.max(hypot(
                iu + value(&ap, iu, iv) - u,
                iv + value(&bp, iu, iv) - v,
            ));
        }
    }
    Some(Sip {
        a_order,
        a,
        b,
        ap_order,
        ap,
        bp,
        round_trip_px: round_trip,
    })
}

/// East and north at a point of the sky, and the point itself.
fn local_axes(ra: f64, dec: f64) -> (Vec3, Vec3, Vec3) {
    (
        Vec3::new(-sin(ra), cos(ra), 0.0),
        Vec3::new(-sin(dec) * cos(ra), -sin(dec) * sin(ra), cos(dec)),
        Vec3::new(cos(dec) * cos(ra), cos(dec) * sin(ra), sin(dec)),
    )
}

impl Wcs {
    /// The keywords of a camera with attitude `attitude` (ICRS to sensor),
    /// for an image whose rows are counted from the top. `None` when the
    /// camera has no focal length or its lens cannot be put into SIP.
    pub fn new(camera: &Camera, attitude: &Mat3) -> Option<Wcs> {
        if !(camera.fx > 0.0) || !(camera.fy > 0.0) {
            return None;
        }
        let boresight = attitude.r2;
        let ra = atan2(boresight.y, boresight.x);
        let dec = declination(boresight);
        let (east, north, _) = local_axes(ra, dec);
        // A step along a sensor axis, in degrees east and north.
        let cd = [
            [
                attitude.r0.dot(east) / camera.fx / DEG,
                attitude.r1.dot(east) / camera.fy / DEG,
            ],
            [
                attitude.r0.dot(north) / camera.fx / DEG,
                attitude.r1.dot(north) / camera.fy / DEG,
            ],
        ];
        let sip = if camera.distortion.is_identity() {
            None
        } else {
            Some(sip_of(camera)?)
        };
        Some(Wcs {
            projection: camera.projection,
            crval: [
                if ra < 0.0 { ra / DEG + 360.0 } else { ra / DEG },
                dec / DEG,
            ],
            crpix: [camera.cx + 1.0, camera.cy + 1.0],
            cd,
            sip,
        })
    }

    /// The same sky for the image stored with its bottom row first, as in
    /// a FITS file, `height` rows tall.
    pub fn bottom_first(&self, height: u32) -> Wcs {
        // The second pixel axis is reversed: v becomes -v.
        let mirror = |polynomial: &Polynomial, negate: bool| {
            let mut out = *polynomial;
            for row in out.iter_mut() {
                for (q, cell) in row.iter_mut().enumerate() {
                    if (q % 2 == 1) != negate {
                        *cell = -*cell;
                    }
                }
            }
            out
        };
        let [[e1, e2], [n1, n2]] = self.cd;
        Wcs {
            projection: self.projection,
            crval: self.crval,
            crpix: [self.crpix[0], f64::from(height) + 1.0 - self.crpix[1]],
            cd: [[e1, -e2], [n1, -n2]],
            sip: self.sip.as_ref().map(|sip| Sip {
                a: mirror(&sip.a, false),
                b: mirror(&sip.b, true),
                ap: mirror(&sip.ap, false),
                bp: mirror(&sip.bp, true),
                ..sip.clone()
            }),
        }
    }

    fn inverse_cd(&self) -> Option<[[f64; 2]; 2]> {
        let [[a, b], [c, d]] = self.cd;
        let determinant = a * d - b * c;
        (determinant != 0.0 && determinant.is_finite()).then_some([
            [d / determinant, -b / determinant],
            [-c / determinant, a / determinant],
        ])
    }

    /// Right ascension and declination, degrees, of a pixel counted from
    /// zero, by the keywords alone.
    pub fn pixel_to_sky(&self, x: f64, y: f64) -> (f64, f64) {
        let (mut u, mut v) = (x + 1.0 - self.crpix[0], y + 1.0 - self.crpix[1]);
        if let Some(sip) = &self.sip {
            (u, v) = (u + value(&sip.a, u, v), v + value(&sip.b, u, v));
        }
        let [[e1, e2], [n1, n2]] = self.cd;
        let (xi, eta) = ((e1 * u + e2 * v) * DEG, (n1 * u + n2 * v) * DEG);
        let radius = hypot(xi, eta);
        let off_axis = match self.projection {
            Projection::Gnomonic => atan(radius),
            Projection::Equidistant => radius,
        };
        let (east, north, center) = local_axes(self.crval[0] * DEG, self.crval[1] * DEG);
        let direction = if radius > 0.0 {
            (east.scale(xi / radius) + north.scale(eta / radius)).scale(sin(off_axis))
                + center.scale(cos(off_axis))
        } else {
            center
        };
        let ra = atan2(direction.y, direction.x) / DEG;
        (
            if ra < 0.0 { ra + 360.0 } else { ra },
            declination(direction) / DEG,
        )
    }

    /// The pixel, counted from zero, of a place on the sky in degrees, by
    /// the keywords alone; `None` behind the camera.
    pub fn sky_to_pixel(&self, ra_deg: f64, dec_deg: f64) -> Option<(f64, f64)> {
        let (_, _, direction) = local_axes(ra_deg * DEG, dec_deg * DEG);
        let (east, north, center) = local_axes(self.crval[0] * DEG, self.crval[1] * DEG);
        let (along, e, n) = (
            direction.dot(center),
            direction.dot(east),
            direction.dot(north),
        );
        let across = hypot(e, n);
        let radius = match self.projection {
            Projection::Gnomonic if along > 0.0 => tan(atan2(across, along)),
            Projection::Gnomonic => return None,
            Projection::Equidistant => atan2(across, along),
        };
        let (xi, eta) = if across > 0.0 {
            (radius * e / across / DEG, radius * n / across / DEG)
        } else {
            (0.0, 0.0)
        };
        let [[a, b], [c, d]] = self.inverse_cd()?;
        let (mut u, mut v) = (a * xi + b * eta, c * xi + d * eta);
        if let Some(sip) = &self.sip {
            (u, v) = (u + value(&sip.ap, u, v), v + value(&sip.bp, u, v));
        }
        Some((u + self.crpix[0] - 1.0, v + self.crpix[1] - 1.0))
    }

    /// The header cards, 80 columns each, without `END`.
    pub fn cards(&self) -> Vec<String> {
        let card = |keyword: &str, value: String, comment: &str| {
            // A string opens in column 11; a number ends in column 30.
            let value = if value.starts_with('\'') {
                format!("{value:<20}")
            } else {
                format!("{value:>20}")
            };
            let text = if comment.is_empty() {
                format!("{keyword:<8}= {value}")
            } else {
                format!("{keyword:<8}= {value} / {comment}")
            };
            format!("{text:<80.80}")
        };
        let number = |value: f64| format!("{value:.13E}");
        let code = match self.projection {
            Projection::Gnomonic => "TAN",
            Projection::Equidistant => "ARC",
        };
        let suffix = if self.sip.is_some() { "-SIP" } else { "" };
        let mut out = vec![
            card("WCSAXES", "2".into(), ""),
            card(
                "CTYPE1",
                format!("'RA---{code}{suffix}'"),
                "right ascension",
            ),
            card("CTYPE2", format!("'DEC--{code}{suffix}'"), "declination"),
            card("RADESYS", "'ICRS    '".into(), ""),
            card("CUNIT1", "'deg     '".into(), ""),
            card("CUNIT2", "'deg     '".into(), ""),
            card(
                "CRVAL1",
                number(self.crval[0]),
                "deg, at the reference pixel",
            ),
            card("CRVAL2", number(self.crval[1]), ""),
            card(
                "CRPIX1",
                number(self.crpix[0]),
                "reference pixel, counted from 1",
            ),
            card("CRPIX2", number(self.crpix[1]), ""),
            card("LONPOLE", number(180.0), ""),
            card("CD1_1", number(self.cd[0][0]), "deg per pixel"),
            card("CD1_2", number(self.cd[0][1]), ""),
            card("CD2_1", number(self.cd[1][0]), ""),
            card("CD2_2", number(self.cd[1][1]), ""),
        ];
        if let Some(sip) = &self.sip {
            for (name, polynomial, highest) in [
                ("A", &sip.a, sip.a_order),
                ("B", &sip.b, sip.a_order),
                ("AP", &sip.ap, sip.ap_order),
                ("BP", &sip.bp, sip.ap_order),
            ] {
                out.push(card(&format!("{name}_ORDER"), format!("{highest}"), ""));
                for (p, row) in polynomial.iter().enumerate() {
                    for (q, coefficient) in row.iter().enumerate() {
                        if *coefficient != 0.0 && p + q <= highest {
                            out.push(card(&format!("{name}_{p}_{q}"), number(*coefficient), ""));
                        }
                    }
                }
            }
        }
        out
    }

    /// The cards as lines of text, ended by `END`.
    pub fn text(&self) -> String {
        let mut out = String::new();
        for card in self.cards() {
            out += card.trim_end();
            out.push('\n');
        }
        out += "END\n";
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use asterope_core::attitude::{attitude_from_radec_roll, RaDecRoll};
    use asterope_core::camera::Distortion;

    fn attitude() -> Mat3 {
        attitude_from_radec_roll(RaDecRoll {
            ra: 208.4 * DEG,
            dec: -31.5 * DEG,
            roll: 214.5 * DEG,
        })
    }

    /// Sky position of a pixel by the camera model itself.
    fn model(camera: &Camera, attitude: &Mat3, x: f64, y: f64) -> Vec3 {
        attitude.transpose().mul_vec(camera.unproject(x, y))
    }

    fn direction(ra_deg: f64, dec_deg: f64) -> Vec3 {
        local_axes(ra_deg * DEG, dec_deg * DEG).2
    }

    /// Largest disagreement, pixels, between the keywords and the camera
    /// model, both ways, over the detector.
    fn worst(camera: &Camera, wcs: &Wcs, flipped: Option<u32>) -> (f64, f64) {
        let attitude = attitude();
        let (mut sky, mut back) = (0.0f64, 0.0f64);
        for row in 0..21 {
            for column in 0..21 {
                let x = f64::from(camera.width - 1) * f64::from(column) / 20.0;
                let y = f64::from(camera.height - 1) * f64::from(row) / 20.0;
                // The same pixel as the stored image counts it.
                let stored = flipped.map_or(y, |height| f64::from(height) - 1.0 - y);
                let (ra, dec) = wcs.pixel_to_sky(x, stored);
                let truth = model(camera, &attitude, x, y);
                sky = sky.max(direction(ra, dec).angle_to(truth) / camera.pixel_scale());
                let (truth_ra, truth_dec) =
                    (atan2(truth.y, truth.x) / DEG, declination(truth) / DEG);
                let (px, py) = wcs.sky_to_pixel(truth_ra, truth_dec).unwrap();
                back = back.max(hypot(px - x, py - stored));
            }
        }
        (sky, back)
    }

    fn cameras() -> Vec<(&'static str, Camera)> {
        let narrow = Camera::from_fov(2048, 1536, 11.0 * DEG).unwrap();
        let wide = Camera::from_fov_equidistant(1280, 720, 82.0 * DEG).unwrap();
        vec![
            ("pinhole", narrow),
            (
                "pinhole, k1",
                narrow.with_distortion(Distortion {
                    k1: 0.117,
                    ..Distortion::NONE
                }),
            ),
            (
                "pinhole, k1 and k2",
                narrow.with_distortion(Distortion {
                    k1: -0.21,
                    k2: 0.4,
                    ..Distortion::NONE
                }),
            ),
            (
                "pinhole, k1 and tangential",
                Camera {
                    cx: 1000.3,
                    cy: 790.1,
                    ..narrow
                }
                .with_distortion(Distortion {
                    k1: 0.09,
                    p1: 4.0e-4,
                    p2: -7.0e-4,
                    ..Distortion::NONE
                }),
            ),
            ("equidistant", wide),
            (
                "equidistant, k1",
                wide.with_distortion(Distortion {
                    k1: -0.13,
                    ..Distortion::NONE
                }),
            ),
            (
                "equidistant, k1 and k2",
                wide.with_distortion(Distortion {
                    k1: -0.11,
                    k2: -0.02,
                    ..Distortion::NONE
                }),
            ),
        ]
    }

    #[test]
    fn the_keywords_say_what_the_camera_model_says() {
        println!("| Camera | SIP order, forward and reverse | Pixel to sky | Sky to pixel | There and back |");
        println!("|---|---|---|---|---|");
        for (name, camera) in cameras() {
            let wcs = Wcs::new(&camera, &attitude()).unwrap();
            let (sky, back) = worst(&camera, &wcs, None);
            let (orders, round) = wcs.sip.as_ref().map_or(("none".to_string(), 0.0), |sip| {
                (
                    format!("{} and {}", sip.a_order, sip.ap_order),
                    sip.round_trip_px,
                )
            });
            println!("| {name} | {orders} | {sky:.1e} px | {back:.1e} px | {round:.1e} px |");
            assert!(sky < 0.05 && back < 0.05 && round < 0.05, "{name}");
            // The same image stored bottom row first.
            let stored = wcs.bottom_first(camera.height);
            let (sky, back) = worst(&camera, &stored, Some(camera.height));
            assert!(sky < 0.05 && back < 0.05, "{name}, bottom first");
        }
    }

    #[test]
    fn the_reverse_polynomials_are_the_lens_itself() {
        let camera = Camera::from_fov(1024, 1024, 14.0 * DEG)
            .unwrap()
            .with_distortion(Distortion {
                k1: -0.2,
                k2: 0.07,
                k3: -0.01,
                p1: 3.0e-4,
                p2: -2.0e-4,
            });
        let (ap, bp) = reverse(&camera);
        for (x, y) in [(0.0, 0.0), (0.1, -0.05), (-0.12, 0.11), (0.03, 0.12)] {
            let (xd, yd) = camera.distortion.distort(x, y);
            let (u, v) = (camera.fx * x, camera.fy * y);
            assert!((value(&ap, u, v) - camera.fx * xd).abs() < 1.0e-9);
            assert!((value(&bp, u, v) - camera.fy * yd).abs() < 1.0e-9);
        }
        assert_eq!(order(&ap, &bp), 7);
    }

    #[test]
    fn cards_are_eighty_columns_and_name_the_projection() {
        let camera = cameras().remove(5).1;
        let wcs = Wcs::new(&camera, &attitude()).unwrap();
        let cards = wcs.cards();
        assert!(cards.iter().all(|card| card.len() == 80 && card.is_ascii()));
        assert!(cards
            .iter()
            .any(|c| c.starts_with("CTYPE1  = ") && c.contains("'RA---ARC-SIP'")));
        assert!(cards.iter().any(|c| c.starts_with("A_ORDER")));
        assert!(cards.iter().any(|c| c.starts_with("BP_ORDER")));
        assert!(wcs.text().ends_with("END\n"));
        let plain = Wcs::new(&cameras().remove(0).1, &attitude()).unwrap();
        assert!(plain.cards().iter().any(|c| c.contains("'RA---TAN'")));
        assert!(!plain.cards().iter().any(|c| c.starts_with("A_ORDER")));
    }

    #[test]
    fn the_reference_pixel_is_the_boresight_and_north_is_up_at_roll_zero() {
        let camera = Camera::from_fov(1024, 768, 20.0 * DEG).unwrap();
        let upright = attitude_from_radec_roll(RaDecRoll {
            ra: 83.8 * DEG,
            dec: -5.4 * DEG,
            roll: 0.0,
        });
        let wcs = Wcs::new(&camera, &upright).unwrap();
        let (ra, dec) = wcs.pixel_to_sky(camera.cx, camera.cy);
        assert!((ra - 83.8).abs() < 1.0e-9 && (dec + 5.4).abs() < 1.0e-9);
        // Up the image is north, and left is east.
        let (_, above) = wcs.pixel_to_sky(camera.cx, camera.cy - 10.0);
        let (left, _) = wcs.pixel_to_sky(camera.cx - 10.0, camera.cy);
        assert!(above > dec && left > ra);
    }
}
