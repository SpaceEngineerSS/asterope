"""The Python interface against the simulator and the command line."""
import json
import pathlib
import subprocess

import numpy as np
import pytest

import asterope

ROOT = pathlib.Path(__file__).resolve().parents[3]
ORION = dict(ra_deg=83.8, dec_deg=-5.4, roll_deg=12.0)


def angle_between(a, b):
    """Rotation angle between two attitude quaternions, arcseconds."""
    dot = abs(sum(x * y for x, y in zip(a, b)))
    return np.degrees(2 * np.arccos(min(1.0, dot))) * 3600


@pytest.fixture(scope="module")
def tracker():
    return asterope.StarTracker(1024, 1024, 14.0)


def test_a_simulated_frame_is_solved_where_it_was_pointed(tracker):
    frame = asterope.simulate(1024, 1024, 14.0, **ORION, seed=3)
    assert frame.dtype == np.uint16 and frame.shape == (1024, 1024)
    fix = tracker.solve(frame)
    assert fix.locked and fix.event == "acquired"
    assert abs(fix.ra_deg - 83.8) < 0.01 and abs(fix.dec_deg + 5.4) < 0.01
    assert abs(fix.roll_deg - 12.0) < 0.02
    assert len(fix.matches) >= 20 and fix.chance_probability < 1e-6
    names = {match.star for match in fix.matches}
    assert {"HIP 26727", "HIP 26311", "HIP 25930"} <= names, "Orion's belt"
    assert all(match.residual_arcsec < 30 for match in fix.matches)
    x, y, z, w = fix.quaternion
    assert abs(x * x + y * y + z * z + w * w - 1) < 1e-12 and w >= 0


def test_frames_in_a_row_are_tracked(tracker):
    tracker.reset()
    events = []
    for step in range(4):
        frame = asterope.simulate(1024, 1024, 14.0, 83.8 + 0.05 * step, -5.4, 12.0, seed=10 + step)
        events.append(tracker.update(frame, 0.2).event)
    assert events == ["acquired", "tracked", "tracked", "tracked"]


def test_a_frame_without_stars_gives_no_attitude(tracker):
    fix = tracker.solve(np.full((1024, 1024), 64, dtype=np.uint16))
    assert not fix.locked and fix.quaternion is None and fix.matches == []


def test_wrong_shapes_and_types_are_refused(tracker):
    with pytest.raises(ValueError):
        tracker.solve(np.zeros((512, 512), dtype=np.uint16))
    with pytest.raises(TypeError):
        tracker.solve(np.zeros((1024, 1024), dtype=np.float32))
    with pytest.raises(ValueError):
        asterope.StarTracker(1024, 1024, 0.0)
    with pytest.raises(ValueError):
        asterope.StarTracker(1024, 1024, 14.0, catalog=b"not a catalog")


def test_the_onboard_files_give_the_same_attitude_as_the_command_line(tmp_path):
    cli = ROOT / "target/release/asterope.exe"
    if not cli.exists():
        cli = ROOT / "target/release/asterope"
    if not cli.exists():
        pytest.skip("the asterope command is not built")
    catalog = (ROOT / "data/flight-14deg.astc").read_bytes()
    index = (ROOT / "data/flight-14deg.asti").read_bytes()
    onboard = asterope.StarTracker.from_bytes(1024, 1024, 14.0, catalog, index)
    frame = asterope.simulate(1024, 1024, 14.0, **ORION, seed=3)
    path = tmp_path / "frame.raw"
    frame.astype("<u2").tofile(path)
    out = subprocess.run(
        [cli, "solve", path, "--width", "1024", "--height", "1024", "--fov", "14",
         "--index", ROOT / "data/flight-14deg.asti", "--catalog", ROOT / "data/flight-14deg.astc", "--json"],
        capture_output=True, text=True, check=True,
    )
    theirs = json.loads(out.stdout)
    ours = onboard.solve(frame)
    assert theirs["solved"] and ours.locked
    assert abs(theirs["ra_deg"] - ours.ra_deg) < 1e-6 and abs(theirs["dec_deg"] - ours.dec_deg) < 1e-6


def test_a_photograph_is_solved_without_its_field_of_view():
    frame = asterope.simulate(1024, 1024, 22.0, 201.3, -11.2, 40.0, seed=5)
    found = asterope.solve_image(frame, hint_fov_deg=30.0)
    assert found.fix.locked
    assert abs(found.fov_deg - 22.0) < 0.2 and not found.equidistant
    assert abs(found.fix.ra_deg - 201.3) < 0.05 and abs(found.fix.dec_deg + 11.2) < 0.05


def test_a_gyro_carries_the_attitude_through_a_blank_frame():
    tracker = asterope.StarTracker(1024, 1024, 14.0)
    tracker.enable_gyro(0.003, 3e-5)
    rate = (0.0, 0.25, 0.0)
    first = asterope.simulate(1024, 1024, 14.0, **ORION, seed=1)
    fix, attitude, sigma, bias = tracker.update_aided(first)
    assert fix.locked and attitude is not None
    start = attitude
    for _ in range(10):
        tracker.gyro(rate, 0.02)
    blank = np.full((1024, 1024), 64, dtype=np.uint16)
    fix, attitude, sigma, bias = tracker.update_aided(blank)
    assert not fix.locked and attitude is not None
    # 0.25 deg/s for 0.2 s is 0.05 degrees, or 180 arcseconds.
    assert abs(angle_between(start, attitude) - 180) < 5
    assert max(sigma) > 0


def with_streak(frame, first, last, peak=600.0, sigma=1.2):
    """The frame with a blurred segment added from `first` to `last` (x, y)."""
    out = frame.astype(np.float64)
    (x0, y0), (x1, y1) = first, last
    steps = int(np.hypot(x1 - x0, y1 - y0) * 10)
    lo_x, hi_x = int(min(x0, x1)) - 8, int(max(x0, x1)) + 9
    lo_y, hi_y = int(min(y0, y1)) - 8, int(max(y0, y1)) + 9
    ys, xs = np.mgrid[lo_y:hi_y, lo_x:hi_x]
    patch = np.zeros(xs.shape)
    for t in np.linspace(0.0, 1.0, steps):
        cx, cy = x0 + t * (x1 - x0), y0 + t * (y1 - y0)
        patch += np.exp(-((xs - cx) ** 2 + (ys - cy) ** 2) / (2 * sigma**2))
    out[lo_y:hi_y, lo_x:hi_x] += peak * patch / patch.max()
    return np.clip(out, 0, 4095).astype(np.uint16)


def test_a_streak_is_reported_with_its_ends_on_the_sky(tracker):
    first, last = (300.3, 400.6), (380.7, 450.2)
    frame = with_streak(asterope.simulate(1024, 1024, 14.0, **ORION, seed=3), first, last)
    assert tracker.solve(frame).rso == [], "nothing is measured without an exposure"
    fix = tracker.solve(frame, exposure=0.1)
    assert fix.locked and len(fix.rso) == 1
    rso = fix.rso[0]
    assert not rso.direction_known
    ends = sorted(rso.ends_px)
    for found, true in zip(ends, sorted([first, last])):
        assert np.hypot(found[0] - true[0], found[1] - true[1]) < 0.5
    length_arcsec = np.hypot(80.4, 49.6) * 14.0 * 3600 / 1024
    assert abs(rso.rate_arcsec_s - length_arcsec / 0.1) < 0.02 * length_arcsec / 0.1
    assert rso.magnitude is not None and rso.snr > 20
    for (ra, dec), (x, y) in zip(rso.ends_deg, rso.ends_px):
        px = asterope.project(1024, 1024, 14.0, fix.quaternion, ra, dec)
        assert np.hypot(px[0] - x, px[1] - y) < 1e-6
    with pytest.raises(ValueError):
        tracker.solve(frame, exposure=0.0)


def test_a_tracking_data_message_reads_back_as_written():
    tracks = [
        ("OBJECT 1", [("2026-03-04T05:06:07.250000", 123.456789012, -45.678901234, 7.25)]),
        ("OBJECT 2", [("2026-03-04T05:06:07.250000", 0.000000001, 89.999999999, None),
                      ("2026-03-04T05:06:08.250000", 359.999999999, -0.000000001, None)]),
    ]
    text = asterope.write_tdm(tracks, created="2026-03-04T06:00:00", sensor="CAMERA 1")
    assert "CCSDS_TDM_VERS = 2.0" in text and "ANGLE_TYPE = RADEC" in text
    back = asterope.read_tdm(text)
    assert [name for name, _ in back] == ["OBJECT 1", "OBJECT 2"]
    for (_, written), (_, read) in zip(tracks, back):
        assert len(written) == len(read)
        for a, b in zip(written, read):
            assert a[0] == b[0] and a[3] == b[3]
            assert abs(a[1] - b[1]) * 3600 < 0.001 and abs(a[2] - b[2]) * 3600 < 0.001
    with pytest.raises(ValueError):
        asterope.write_tdm(tracks, created="yesterday")


LENSES = {
    "k1": dict(fov_deg=14.0, k1=-0.08),
    "k1+k2": dict(fov_deg=40.0, k1=-0.12, k2=0.10),
    "tangential": dict(fov_deg=20.0, k1=0.05, p1=0.002, p2=-0.0015),
    "equidistant": dict(fov_deg=88.0, k1=-0.13, equidistant=True, height=720),
    "no lens error": dict(fov_deg=14.0),
    # Past what polynomials of the ninth order follow to 0.05 px: the corners
    # of a 4:3 detector behind the same lens.
    "equidistant, 4:3": dict(fov_deg=88.0, k1=-0.13, equidistant=True, limit=0.2),
}


@pytest.mark.parametrize("name", LENSES)
@pytest.mark.parametrize("bottom_first", [False, True])
def test_the_world_coordinates_agree_with_astropy(name, bottom_first):
    """The keywords read by an independent implementation against the
    camera model they were written from."""
    wcs_module = pytest.importorskip("astropy.wcs")
    fits = pytest.importorskip("astropy.io.fits")
    import warnings

    lens = dict(LENSES[name])
    width, height, limit = 1280, lens.pop("height", 960), lens.pop("limit", 0.05)
    q = (0.21, -0.43, 0.38, 0.79)
    norm = np.sqrt(sum(c * c for c in q))
    q = tuple(c / norm for c in q)
    text = asterope.wcs_header(width, height, quaternion=q, bottom_first=bottom_first, **lens)
    header = fits.Header.fromstring(text, sep="\n")
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        wcs = wcs_module.WCS(header)
    xs, ys = np.meshgrid(np.linspace(0, width - 1, 17), np.linspace(0, height - 1, 13))
    xs, ys = xs.ravel(), ys.ravel()
    stored = (height - 1 - ys) if bottom_first else ys
    ra, dec = wcs.all_pix2world(xs, stored, 0)
    model = np.array([
        asterope.project(width, height, quaternion=q, ra_deg=float(a), dec_deg=float(d), **lens)
        for a, d in zip(ra, dec)
    ])
    worst = np.hypot(model[:, 0] - xs, model[:, 1] - ys).max()
    print(f"{name}, bottom first {bottom_first}: pixel to sky {worst:.4f} px")
    assert worst < limit

    # The other way goes through the reverse polynomials, which follow the
    # lens model term for term.
    linear = np.column_stack(wcs.wcs_world2pix(ra, dec, 0))
    if wcs.sip is None:
        back = linear
    else:
        # astropy takes the offset from CRPIX as the header counts it.
        back = wcs.sip_foc2pix(linear - wcs.wcs.crpix, 0)
    if bottom_first:
        back[:, 1] = height - 1 - back[:, 1]
    there = np.hypot(back[:, 0] - model[:, 0], back[:, 1] - model[:, 1]).max()
    print(f"{name}, bottom first {bottom_first}: sky to pixel {there:.2e} px")
    assert there < 1e-6
