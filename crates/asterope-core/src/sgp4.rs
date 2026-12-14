//! The SGP4 orbit model for objects near the Earth.
//!
//! Two-line element sets are mean elements of this model and of no other:
//! a position comes out of them only through it. The equations are those
//! of Hoots & Roehrich, *Spacetrack Report No. 3* (1980), in the form of
//! Vallado, Crawford, Hujsak & Kelso, "Revisiting Spacetrack Report #3"
//! (AIAA 2006-6753), with the WGS-72 constants the element sets are fitted
//! with. `tests/sgp4_verification.rs` compares the result with the
//! positions that paper publishes.
//!
//! Only the near-Earth half is here. An object whose period is 225 minutes
//! or more needs the lunar and solar terms of the deep-space half (SDP4)
//! and is refused with `DeepSpaceUnsupported`.
//!
//! The model answers in the frame of the element sets: the true equator of
//! date with the x axis at the mean equinox (TEME). [`teme_to_j2000`]
//! turns that into the axes the star catalog uses.

use crate::error::AsteropeError;
use crate::math::{abs, atan2, cos, fmod, pow, sin, sqrt, Mat3, Vec3, ARCSEC, DEG, TAU};
use crate::tle::Tle;

const MU_KM3_S2: f64 = 398_600.8;
const EARTH_RADIUS_KM: f64 = 6378.135;
const J2: f64 = 0.001_082_616;
const J3: f64 = -0.000_002_538_81;
const J4: f64 = -0.000_001_655_97;
const J3_OVER_J2: f64 = J3 / J2;
const TWO_THIRDS: f64 = 2.0 / 3.0;
/// Periods from which the deep-space terms are needed, minutes.
const DEEP_SPACE_MINUTES: f64 = 225.0;

/// An element set made ready for propagation.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sgp4 {
    /// Square root of the gravitational parameter in Earth radii and minutes.
    xke: f64,
    bstar: f64,
    ecco: f64,
    argpo: f64,
    inclo: f64,
    mo: f64,
    no: f64,
    nodeo: f64,
    /// Drag is carried to fewer terms when the perigee is under 220 km.
    simple: bool,
    con41: f64,
    cc1: f64,
    cc4: f64,
    cc5: f64,
    d2: f64,
    d3: f64,
    d4: f64,
    delmo: f64,
    eta: f64,
    argpdot: f64,
    omgcof: f64,
    sinmao: f64,
    t2cof: f64,
    t3cof: f64,
    t4cof: f64,
    t5cof: f64,
    x1mth2: f64,
    x7thm1: f64,
    mdot: f64,
    nodedot: f64,
    xlcof: f64,
    xmcof: f64,
    nodecf: f64,
    aycof: f64,
    cosio: f64,
    sinio: f64,
}

/// Position (km) and velocity (km/s) from the Earth's center.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct State {
    pub position: Vec3,
    pub velocity: Vec3,
}

impl Sgp4 {
    /// Fails with `DeepSpaceUnsupported` for a period of 225 minutes or
    /// more and with `InvalidParameter` for elements that describe no
    /// orbit.
    pub fn new(tle: &Tle) -> Result<Sgp4, AsteropeError> {
        let xke = 60.0 / sqrt(EARTH_RADIUS_KM * EARTH_RADIUS_KM * EARTH_RADIUS_KM / MU_KM3_S2);
        let (ecco, inclo, no_kozai) = (tle.eccentricity, tle.inclination, tle.mean_motion);
        let usable = (0.0..1.0).contains(&ecco) && no_kozai > 0.0 && no_kozai.is_finite();
        if !usable {
            return Err(AsteropeError::InvalidParameter);
        }

        let eccsq = ecco * ecco;
        let omeosq = 1.0 - eccsq;
        let rteosq = sqrt(omeosq);
        let cosio = cos(inclo);
        let cosio2 = cosio * cosio;

        // The set gives Kozai's mean motion; the model works in Brouwer's.
        let ak = pow(xke / no_kozai, TWO_THIRDS);
        let d1 = 0.75 * J2 * (3.0 * cosio2 - 1.0) / (rteosq * omeosq);
        let mut del = d1 / (ak * ak);
        let adel = ak * (1.0 - del * del - del * (1.0 / 3.0 + 134.0 * del * del / 81.0));
        del = d1 / (adel * adel);
        let no = no_kozai / (1.0 + del);
        if TAU / no >= DEEP_SPACE_MINUTES {
            return Err(AsteropeError::DeepSpaceUnsupported);
        }

        let ao = pow(xke / no, TWO_THIRDS);
        let sinio = sin(inclo);
        let po = ao * omeosq;
        let con42 = 1.0 - 5.0 * cosio2;
        let con41 = -con42 - cosio2 - cosio2;
        let posq = po * po;
        let rp = ao * (1.0 - ecco);

        let simple = rp < 220.0 / EARTH_RADIUS_KM + 1.0;
        let mut sfour = 78.0 / EARTH_RADIUS_KM + 1.0;
        let base = (120.0 - 78.0) / EARTH_RADIUS_KM;
        let mut qzms24 = base * base * base * base;
        let perigee_km = (rp - 1.0) * EARTH_RADIUS_KM;
        // The density law is refitted for perigees under 156 km.
        if perigee_km < 156.0 {
            let mut s = perigee_km - 78.0;
            if perigee_km < 98.0 {
                s = 20.0;
            }
            let low = (120.0 - s) / EARTH_RADIUS_KM;
            qzms24 = low * low * low * low;
            sfour = s / EARTH_RADIUS_KM + 1.0;
        }
        let pinvsq = 1.0 / posq;
        let tsi = 1.0 / (ao - sfour);
        let eta = ao * ecco * tsi;
        let etasq = eta * eta;
        let eeta = ecco * eta;
        let psisq = abs(1.0 - etasq);
        let coef = qzms24 * pow(tsi, 4.0);
        let coef1 = coef / pow(psisq, 3.5);
        let cc2 = coef1
            * no
            * (ao * (1.0 + 1.5 * etasq + eeta * (4.0 + etasq))
                + 0.375 * J2 * tsi / psisq * con41 * (8.0 + 3.0 * etasq * (8.0 + etasq)));
        let cc1 = tle.bstar * cc2;
        let cc3 = if ecco > 1.0e-4 {
            -2.0 * coef * tsi * J3_OVER_J2 * no * sinio / ecco
        } else {
            0.0
        };
        let x1mth2 = 1.0 - cosio2;
        let cc4 = 2.0
            * no
            * coef1
            * ao
            * omeosq
            * (eta * (2.0 + 0.5 * etasq) + ecco * (0.5 + 2.0 * etasq)
                - J2 * tsi / (ao * psisq)
                    * (-3.0 * con41 * (1.0 - 2.0 * eeta + etasq * (1.5 - 0.5 * eeta))
                        + 0.75
                            * x1mth2
                            * (2.0 * etasq - eeta * (1.0 + etasq))
                            * cos(2.0 * tle.perigee)));
        let cc5 = 2.0 * coef1 * ao * omeosq * (1.0 + 2.75 * (etasq + eeta) + eeta * etasq);
        let cosio4 = cosio2 * cosio2;
        let temp1 = 1.5 * J2 * pinvsq * no;
        let temp2 = 0.5 * temp1 * J2 * pinvsq;
        let temp3 = -0.46875 * J4 * pinvsq * pinvsq * no;
        let mdot = no
            + 0.5 * temp1 * rteosq * con41
            + 0.0625 * temp2 * rteosq * (13.0 - 78.0 * cosio2 + 137.0 * cosio4);
        let argpdot = -0.5 * temp1 * con42
            + 0.0625 * temp2 * (7.0 - 114.0 * cosio2 + 395.0 * cosio4)
            + temp3 * (3.0 - 36.0 * cosio2 + 49.0 * cosio4);
        let xhdot1 = -temp1 * cosio;
        let nodedot = xhdot1
            + (0.5 * temp2 * (4.0 - 19.0 * cosio2) + 2.0 * temp3 * (3.0 - 7.0 * cosio2)) * cosio;
        let omgcof = tle.bstar * cc3 * cos(tle.perigee);
        let xmcof = if ecco > 1.0e-4 {
            -TWO_THIRDS * coef * tle.bstar / eeta
        } else {
            0.0
        };
        let nodecf = 3.5 * omeosq * xhdot1 * cc1;
        let t2cof = 1.5 * cc1;
        // An inclination of 180 degrees would divide by zero here.
        let divisor = if abs(cosio + 1.0) > 1.5e-12 {
            1.0 + cosio
        } else {
            1.5e-12
        };
        let xlcof = -0.25 * J3_OVER_J2 * sinio * (3.0 + 5.0 * cosio) / divisor;
        let aycof = -0.5 * J3_OVER_J2 * sinio;
        let delmo_root = 1.0 + eta * cos(tle.mean_anomaly);
        let delmo = delmo_root * delmo_root * delmo_root;

        let (mut d2, mut d3, mut d4) = (0.0, 0.0, 0.0);
        let (mut t3cof, mut t4cof, mut t5cof) = (0.0, 0.0, 0.0);
        if !simple {
            let cc1sq = cc1 * cc1;
            d2 = 4.0 * ao * tsi * cc1sq;
            let temp = d2 * tsi * cc1 / 3.0;
            d3 = (17.0 * ao + sfour) * temp;
            d4 = 0.5 * temp * ao * tsi * (221.0 * ao + 31.0 * sfour) * cc1;
            t3cof = d2 + 2.0 * cc1sq;
            t4cof = 0.25 * (3.0 * d3 + cc1 * (12.0 * d2 + 10.0 * cc1sq));
            t5cof = 0.2
                * (3.0 * d4 + 12.0 * cc1 * d3 + 6.0 * d2 * d2 + 15.0 * cc1sq * (2.0 * d2 + cc1sq));
        }

        Ok(Sgp4 {
            xke,
            bstar: tle.bstar,
            ecco,
            argpo: tle.perigee,
            inclo,
            mo: tle.mean_anomaly,
            no,
            nodeo: tle.node,
            simple,
            con41,
            cc1,
            cc4,
            cc5,
            d2,
            d3,
            d4,
            delmo,
            eta,
            argpdot,
            omgcof,
            sinmao: sin(tle.mean_anomaly),
            t2cof,
            t3cof,
            t4cof,
            t5cof,
            x1mth2,
            x7thm1: 7.0 * cosio2 - 1.0,
            mdot,
            nodedot,
            xlcof,
            xmcof,
            nodecf,
            aycof,
            cosio,
            sinio,
        })
    }

    /// State `minutes` after the epoch of the element set, in the TEME
    /// axes. Fails with `OrbitDecayed` when drag has brought the object
    /// down or the elements have stopped describing an ellipse.
    pub fn propagate(&self, minutes: f64) -> Result<State, AsteropeError> {
        let t = minutes;
        if !t.is_finite() {
            return Err(AsteropeError::InvalidParameter);
        }

        // Secular effects of gravity and drag.
        let xmdf = self.mo + self.mdot * t;
        let argpdf = self.argpo + self.argpdot * t;
        let nodedf = self.nodeo + self.nodedot * t;
        let mut argpm = argpdf;
        let mut mm = xmdf;
        let t2 = t * t;
        let mut nodem = nodedf + self.nodecf * t2;
        let mut tempa = 1.0 - self.cc1 * t;
        let mut tempe = self.bstar * self.cc4 * t;
        let mut templ = self.t2cof * t2;
        if !self.simple {
            let delomg = self.omgcof * t;
            let root = 1.0 + self.eta * cos(xmdf);
            let delm = self.xmcof * (root * root * root - self.delmo);
            let shift = delomg + delm;
            mm = xmdf + shift;
            argpm = argpdf - shift;
            let t3 = t2 * t;
            let t4 = t3 * t;
            tempa = tempa - self.d2 * t2 - self.d3 * t3 - self.d4 * t4;
            tempe += self.bstar * self.cc5 * (sin(mm) - self.sinmao);
            templ = templ + self.t3cof * t3 + t4 * (self.t4cof + t * self.t5cof);
        }

        let am = pow(self.xke / self.no, TWO_THIRDS) * tempa * tempa;
        let nm = self.xke / pow(am, 1.5);
        let mut em = self.ecco - tempe;
        if !(em < 1.0) || em < -0.001 || !nm.is_finite() {
            return Err(AsteropeError::OrbitDecayed);
        }
        if em < 1.0e-6 {
            em = 1.0e-6;
        }
        mm += self.no * templ;
        let xlm = fmod(mm + argpm + nodem, TAU);
        nodem = fmod(nodem, TAU);
        argpm = fmod(argpm, TAU);
        mm = fmod(xlm - argpm - nodem, TAU);

        // Long-period terms.
        let axnl = em * cos(argpm);
        let scale = 1.0 / (am * (1.0 - em * em));
        let aynl = em * sin(argpm) + scale * self.aycof;
        let xl = mm + argpm + nodem + scale * self.xlcof * axnl;

        // Kepler's equation.
        let u = fmod(xl - nodem, TAU);
        let mut eo1 = u;
        let (mut sineo1, mut coseo1) = (sin(eo1), cos(eo1));
        for _ in 0..10 {
            sineo1 = sin(eo1);
            coseo1 = cos(eo1);
            let slope = 1.0 - coseo1 * axnl - sineo1 * aynl;
            let mut step = (u - aynl * coseo1 + axnl * sineo1 - eo1) / slope;
            if abs(step) >= 0.95 {
                step = if step > 0.0 { 0.95 } else { -0.95 };
            }
            eo1 += step;
            if abs(step) < 1.0e-12 {
                break;
            }
        }

        // Short-period terms.
        let ecose = axnl * coseo1 + aynl * sineo1;
        let esine = axnl * sineo1 - aynl * coseo1;
        let el2 = axnl * axnl + aynl * aynl;
        let pl = am * (1.0 - el2);
        if !(pl >= 0.0) {
            return Err(AsteropeError::OrbitDecayed);
        }
        let rl = am * (1.0 - ecose);
        let rdotl = sqrt(am) * esine / rl;
        let rvdotl = sqrt(pl) / rl;
        let betal = sqrt(1.0 - el2);
        let fraction = esine / (1.0 + betal);
        let sinu = am / rl * (sineo1 - aynl - axnl * fraction);
        let cosu = am / rl * (coseo1 - axnl + aynl * fraction);
        let mut su = atan2(sinu, cosu);
        let sin2u = (cosu + cosu) * sinu;
        let cos2u = 1.0 - 2.0 * sinu * sinu;
        let inverse = 1.0 / pl;
        let half = 0.5 * J2 * inverse;
        let quarter = half * inverse;

        let mrt =
            rl * (1.0 - 1.5 * quarter * betal * self.con41) + 0.5 * half * self.x1mth2 * cos2u;
        su -= 0.25 * quarter * self.x7thm1 * sin2u;
        let xnode = nodem + 1.5 * quarter * self.cosio * sin2u;
        let xinc = self.inclo + 1.5 * quarter * self.cosio * self.sinio * cos2u;
        let mvt = rdotl - nm * half * self.x1mth2 * sin2u / self.xke;
        let rvdot = rvdotl + nm * half * (self.x1mth2 * cos2u + 1.5 * self.con41) / self.xke;

        let (sinsu, cossu) = (sin(su), cos(su));
        let (snod, cnod) = (sin(xnode), cos(xnode));
        let (sini, cosi) = (sin(xinc), cos(xinc));
        let xmx = -snod * cosi;
        let xmy = cnod * cosi;
        let along = Vec3::new(
            xmx * sinsu + cnod * cossu,
            xmy * sinsu + snod * cossu,
            sini * sinsu,
        );
        let across = Vec3::new(
            xmx * cossu - cnod * sinsu,
            xmy * cossu - snod * sinsu,
            sini * cossu,
        );
        if !(mrt >= 1.0) {
            return Err(AsteropeError::OrbitDecayed);
        }
        let km_per_s = EARTH_RADIUS_KM * self.xke / 60.0;
        Ok(State {
            position: along.scale(mrt * EARTH_RADIUS_KM),
            velocity: (along.scale(mvt) + across.scale(rvdot)).scale(km_per_s),
        })
    }
}

const J2000_JD: f64 = 2_451_545.0;

/// Coefficients of twenty of the largest terms of the IAU 1980 theory of
/// nutation:
/// multiples of the five arguments (l, l', F, D, node), then longitude and
/// obliquity in units of 0.0001 arcseconds with their rates per century.
const NUTATION: [([f64; 5], [f64; 4]); 20] = [
    (
        [0.0, 0.0, 0.0, 0.0, 1.0],
        [-171_996.0, -174.2, 92_025.0, 8.9],
    ),
    ([0.0, 0.0, 2.0, -2.0, 2.0], [-13_187.0, -1.6, 5_736.0, -3.1]),
    ([0.0, 0.0, 2.0, 0.0, 2.0], [-2_274.0, -0.2, 977.0, -0.5]),
    ([0.0, 0.0, 0.0, 0.0, 2.0], [2_062.0, 0.2, -895.0, 0.5]),
    ([0.0, 1.0, 0.0, 0.0, 0.0], [1_426.0, -3.4, 54.0, -0.1]),
    ([1.0, 0.0, 0.0, 0.0, 0.0], [712.0, 0.1, -7.0, 0.0]),
    ([0.0, 1.0, 2.0, -2.0, 2.0], [-517.0, 1.2, 224.0, -0.6]),
    ([0.0, 0.0, 2.0, 0.0, 1.0], [-386.0, -0.4, 200.0, 0.0]),
    ([1.0, 0.0, 2.0, 0.0, 2.0], [-301.0, 0.0, 129.0, -0.1]),
    ([0.0, -1.0, 2.0, -2.0, 2.0], [217.0, -0.5, -95.0, 0.3]),
    ([1.0, 0.0, 0.0, -2.0, 0.0], [-158.0, 0.0, -1.0, 0.0]),
    ([0.0, 0.0, 2.0, -2.0, 1.0], [129.0, 0.1, -70.0, 0.0]),
    ([-1.0, 0.0, 2.0, 0.0, 2.0], [123.0, 0.0, -53.0, 0.0]),
    ([1.0, 0.0, 0.0, 0.0, 1.0], [63.0, 0.1, -33.0, 0.0]),
    ([0.0, 0.0, 0.0, 2.0, 0.0], [63.0, 0.0, -2.0, 0.0]),
    ([-1.0, 0.0, 2.0, 2.0, 2.0], [-59.0, 0.0, 26.0, 0.0]),
    ([-1.0, 0.0, 0.0, 0.0, 1.0], [-58.0, -0.1, 32.0, 0.0]),
    ([1.0, 0.0, 2.0, 0.0, 1.0], [-51.0, 0.0, 27.0, 0.0]),
    ([2.0, 0.0, 0.0, -2.0, 0.0], [48.0, 0.0, 1.0, 0.0]),
    ([-2.0, 0.0, 2.0, 0.0, 1.0], [46.0, 0.0, -24.0, 0.0]),
];

/// Rotation of axes by `angle` about x, y or z (0, 1, 2): the matrix that
/// gives a vector's components in the turned axes.
fn rotation(axis: usize, angle: f64) -> Mat3 {
    let (s, c) = (sin(angle), cos(angle));
    match axis {
        0 => Mat3::from_rows(Vec3::X, Vec3::new(0.0, c, s), Vec3::new(0.0, -s, c)),
        1 => Mat3::from_rows(Vec3::new(c, 0.0, -s), Vec3::Y, Vec3::new(s, 0.0, c)),
        _ => Mat3::from_rows(Vec3::new(c, s, 0.0), Vec3::new(-s, c, 0.0), Vec3::Z),
    }
}

/// Nutation in longitude and in obliquity, and the mean obliquity, radians.
fn nutation(centuries: f64) -> (f64, f64, f64) {
    let t = centuries;
    let series = |degrees: f64, rate: f64, square: f64, cube: f64| {
        degrees * DEG + ((rate + (square + cube * t) * t) * t) * ARCSEC
    };
    let arguments = [
        series(134.962_981_39, 1_717_915_922.633_0, 31.310, 0.064),
        series(357.527_723_33, 129_596_581.224_0, -0.577, -0.012),
        series(93.271_910_28, 1_739_527_263.137_0, -13.257, 0.011),
        series(297.850_363_06, 1_602_961_601.328_0, -6.891, 0.019),
        series(125.044_522_22, -6_962_890.539_0, 7.455, 0.008),
    ];
    let (mut longitude, mut obliquity) = (0.0, 0.0);
    for (multiples, [psi, psi_rate, eps, eps_rate]) in NUTATION.iter().rev() {
        let angle: f64 = multiples
            .iter()
            .zip(arguments.iter())
            .map(|(m, a)| m * fmod(*a, TAU))
            .sum();
        longitude += (psi + psi_rate * t) * sin(angle);
        obliquity += (eps + eps_rate * t) * cos(angle);
    }
    let unit = 1.0e-4 * ARCSEC;
    let mean = (84_381.448 + (-46.815_0 + (-0.000_59 + 0.001_813 * t) * t) * t) * ARCSEC;
    (longitude * unit, obliquity * unit, mean)
}

/// The rotation that takes a vector from the frame of the element sets
/// (TEME of date) to the mean equator and equinox of J2000, at a Julian
/// date in terrestrial time; a date in UTC, a minute off, changes nothing
/// that matters.
///
/// TEME is the true equator of date with the x axis at the mean equinox,
/// so the equation of the equinoxes turns it to the true equinox, and
/// nutation (IAU 1980, the twenty terms above of its 106) and precession
/// (IAU 1976) carry that to J2000. The J2000 axes differ from those of
/// the ICRS by a fixed 0.02 arcseconds, which is not applied.
pub fn teme_to_j2000(jd_tt: f64) -> Mat3 {
    let t = (jd_tt - J2000_JD) / 36_525.0;
    let (dpsi, deps, mean) = nutation(t);
    let zeta = (2_306.218_1 + (0.301_88 + 0.017_998 * t) * t) * t * ARCSEC;
    let theta = (2_004.310_9 + (-0.426_65 - 0.041_833 * t) * t) * t * ARCSEC;
    let z = (2_306.218_1 + (1.094_68 + 0.018_203 * t) * t) * t * ARCSEC;
    let precession = rotation(2, zeta)
        .mul(&rotation(1, -theta))
        .mul(&rotation(2, z));
    let nutation = rotation(0, -mean)
        .mul(&rotation(2, dpsi))
        .mul(&rotation(0, mean + deps));
    let equinox = rotation(2, -dpsi * cos(mean));
    precession.mul(&nutation).mul(&equinox)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_frame_rotation_is_a_rotation() {
        for jd in [2_440_000.5, J2000_JD, 2_453_101.827_4, 2_470_000.5] {
            let m = teme_to_j2000(jd);
            let product = m.mul(&m.transpose());
            for (row, unit) in
                [product.r0, product.r1, product.r2]
                    .iter()
                    .zip([Vec3::X, Vec3::Y, Vec3::Z])
            {
                assert!((*row - unit).norm() < 1e-14);
            }
            assert!((m.det() - 1.0).abs() < 1e-14);
        }
    }

    #[test]
    fn drag_brings_an_object_down_and_the_model_says_so() {
        // A perigee of 180 km and a large drag term.
        let low = Tle {
            catalog_number: 2,
            epoch_jd: J2000_JD,
            bstar: 0.05,
            inclination: 51.6 * DEG,
            node: 1.0,
            eccentricity: 0.001,
            perigee: 2.0,
            mean_anomaly: 3.0,
            mean_motion: 16.3 * TAU / 1440.0,
        };
        let model = Sgp4::new(&low).unwrap();
        assert!(model.propagate(0.0).is_ok());
        let mut decayed = false;
        for minute in (0..200_000).step_by(50) {
            match model.propagate(f64::from(minute)) {
                Ok(state) => {
                    assert!(!decayed, "an orbit came back after decaying");
                    assert!(state.position.norm() > 6378.0);
                    assert!(state.velocity.norm().is_finite());
                }
                Err(error) => {
                    assert_eq!(error, AsteropeError::OrbitDecayed);
                    decayed = true;
                }
            }
        }
        assert!(decayed);
        assert_eq!(
            model.propagate(f64::NAN),
            Err(AsteropeError::InvalidParameter)
        );
    }

    #[test]
    fn a_deep_space_period_is_refused() {
        let geostationary = Tle {
            catalog_number: 1,
            epoch_jd: J2000_JD,
            bstar: 0.0,
            inclination: 0.1 * DEG,
            node: 0.0,
            eccentricity: 0.0002,
            perigee: 0.0,
            mean_anomaly: 0.0,
            mean_motion: 1.0027 * TAU / 1440.0,
        };
        assert_eq!(
            Sgp4::new(&geostationary),
            Err(AsteropeError::DeepSpaceUnsupported)
        );
    }
}
