"""Video of the grip-aware envelope: real CARLA footage with a live HUD, envelope modes side by side.

Two stages, so the HUD can be changed without running CARLA again:

    # 1. record (CARLA running): camera frames + per-frame data -> media/video/<scenario>/<mode>/
    python record_friction_video.py record -s wet_corner_long ice_corner_long -m none probe

    Default look is "real": winter/rain weather matched to the patch, no debug drawings, 1080p,
    cinematic chase camera. For the best image start CARLA with -quality-level=Epic.
    --look debug restores the blue patch box and hatching; --view chase|drone|hood.

    # 2. render (no CARLA): HUD, side by side, title/end cards -> media/video/<scenario>.mp4 and .gif
    python record_friction_video.py render -s wet_corner_long ice_corner_long -m none probe

Recording does not touch results/ (no CSV or summary is written).
Needs ffmpeg on PATH, or:  pip install imageio-ffmpeg
"""
import argparse
import json
import math
import os
import queue
import shutil
import subprocess

import numpy as np
from PIL import Image, ImageDraw, ImageFont

OUT = os.path.join("media", "video")
W, H, FPS = 1920, 1080, 20                # camera size; 20 fps = one frame per 0.05 s control step
MODES = {"none": ("No envelope", (0, 184, 148)),
         "react": ("Reactive envelope", (244, 114, 48)),
         "probe": ("Probing envelope", (37, 125, 224))}
RED, GREEN, PATCH_BLUE = (236, 70, 71), (10, 172, 35), (132, 185, 243)
INK, SUB, PANEL = (239, 239, 239), (170, 170, 170), (17, 21, 28)
MU_DRY = 2.24

# Weather per patch type (visual only; grip comes from the friction trigger). CARLA has no snow or
# frost shader, so ice is shown the way black ice looks in real life: a cold, overcast, low-sun
# day with a damp, glossy road and no visible warning. Wet is light rain with standing water.
LOOKS = {   # (CARLA preset for a natural sky, overrides)
    "ice": ("CloudyNoon", dict(cloudiness=80.0, precipitation=0.0, precipitation_deposits=0.0,
                               sun_altitude_angle=20.0, fog_density=6.0, fog_distance=50.0, wetness=40.0)),
    "wet": ("MidRainyNoon", dict(precipitation=40.0, precipitation_deposits=50.0, wetness=80.0,
                                 fog_density=6.0, fog_distance=50.0)),
}
# Cameras. "follow" views act like a second car driving the route behind: they stay on the lane
# (only partly following the car sideways) and keep looking at the car, so a slide shows as the
# car rotating and leaving the lane, as in real dashcam footage. hood = rigid bonnet camera.
#          kind      back[m] up[m] lateral-follow  fov
VIEWS = {"chase": ("follow", 8.0, 2.3, 0.15, 75),
         "drone": ("follow", 15.0, 8.0, 0.25, 75),
         "hood": ("rigid", -1.2, 1.45, 0.0, 85)}


class FollowCam:
    """Camera pose from a virtual follower on the reference path, smoothed like a real driver."""

    def __init__(self, carla, path, back, up, k_lat):
        self.carla, self.path, self.back, self.up, self.k = carla, path, back, up, k_lat
        self.p = None

    def pose(self, row, car_z):
        P = self.path
        i_car = min(int(np.searchsorted(P.s, row["s"])), P.n - 1)
        i_cam = min(int(np.searchsorted(P.s, max(row["s"] - self.back, 0.0))), P.n - 1)
        off = np.array([row["x"] - P.x[i_car], row["y"] - P.y[i_car]])          # car's offset from the lane
        tgt = np.array([P.x[i_cam], P.y[i_cam]]) + self.k * off
        short = self.back - row["s"]                                             # route start: extend backwards
        if short > 0:
            tgt -= short * np.array([math.cos(P.psi[0]), math.sin(P.psi[0])])
        self.p = tgt if self.p is None else self.p + 0.25 * (tgt - self.p)       # follower lag
        dx, dy = row["x"] - self.p[0], row["y"] - self.p[1]
        dist = max(math.hypot(dx, dy), 1.0)
        # look half down the road, half at the car: a car leaving its lane drifts across the frame
        road = P.psi[i_cam]
        yaw = road + 0.5 * math.atan2(math.sin(math.atan2(dy, dx) - road), math.cos(math.atan2(dy, dx) - road))
        self.yaw = yaw if getattr(self, "yaw", None) is None else self.yaw + 0.3 * math.atan2(
            math.sin(yaw - self.yaw), math.cos(yaw - self.yaw))
        z = car_z + self.up
        c = self.carla                                                           # CARLA is left-handed: y -> -y
        return c.Transform(c.Location(x=float(self.p[0]), y=float(-self.p[1]), z=float(z)),
                           c.Rotation(yaw=float(-math.degrees(self.yaw)),
                                      pitch=float(-math.degrees(math.atan2(self.up - 1.0, dist)))))


def set_look(world, carla, kind):
    base, over = LOOKS[kind]
    p = getattr(carla.WeatherParameters, base)
    w = carla.WeatherParameters()
    for k in dir(p):                         # copy the preset, then override
        if not k.startswith("_") and isinstance(getattr(p, k), (int, float)):
            try:
                setattr(w, k, getattr(p, k))
            except Exception:
                pass
    for k, v in over.items():
        if hasattr(w, k):                    # older builds lack some fields
            setattr(w, k, v)
    world.set_weather(w)


# ----------------------------------------------------------------------------- recording (CARLA)
def record(args):
    global W, H
    W, H = (int(v) for v in args.res.lower().split("x"))
    import carla
    import config as C
    import run_experiments as R
    from scenarios import SCENARIOS
    from sim_utils import connect, enable_sync, load_town, draw_path

    client = connect(C.HOST, C.PORT)
    world = load_town(client, C.TOWN)
    if args.look == "real":
        world = client.reload_world()         # clears debug drawings left by earlier runs
        orig_spawn = R.spawn_friction_patch    # keep the friction trigger, drop its blue box
        R.spawn_friction_patch = lambda w, b, tf, draw=True, life=900.0: orig_spawn(w, b, tf, draw=False)
    original = enable_sync(world, C.DT)
    try:
        world.tick()
        path = R.get_reference(world, argparse.Namespace(new_route=False, seed=C.ROUTE_SEED, start=None, goal=None))
        if args.look == "debug":
            draw_path(world, path)
        kind_v, back, up, k_lat, fov = VIEWS[args.view]
        for sc_name in args.scenarios:
            sc = SCENARIOS[sc_name]
            boxes = R.patch_boxes(path, sc)
            kind = "ice" if boxes and boxes[0]["mu"] < 0.3 else "wet"
            if args.look == "debug":
                for b in boxes:                   # ground hatch so the patch reads on camera
                    draw_patch_ground(world, carla, b)
            for mode in args.modes:
                d = os.path.join(OUT, sc_name, mode)
                shutil.rmtree(d, ignore_errors=True)
                os.makedirs(d)
                print(f"\n=== recording {sc_name} | stanley + {mode} ===")
                cam = {"actor": None, "q": queue.Queue(), "n": 0,
                       "follow": FollowCam(carla, path, back, up, k_lat) if kind_v == "follow" else None}
                rows = []

                def hook(veh, st, row, info, cam=cam, rows=rows, d=d):
                    if cam["actor"] is None:      # weather + camera on the first step
                        if args.look == "real":
                            set_look(world, carla, kind)
                        bp = world.get_blueprint_library().find("sensor.camera.rgb")
                        for k, v in (("image_size_x", W), ("image_size_y", H), ("fov", fov),
                                     ("motion_blur_intensity", 0.35), ("motion_blur_max_distortion", 0.2),
                                     ("bloom_intensity", 0.5), ("lens_flare_intensity", 0.15),
                                     ("chromatic_aberration_intensity", 0.15)):
                            if bp.has_attribute(k):
                                bp.set_attribute(k, str(v))
                        if cam["follow"] is not None:
                            tf = cam["follow"].pose(row, veh.get_location().z)
                            cam["actor"] = world.spawn_actor(bp, tf)
                        else:
                            tf = carla.Transform(carla.Location(x=-back, z=up), carla.Rotation(pitch=-4.0))
                            cam["actor"] = world.spawn_actor(bp, tf, attach_to=veh)
                        cam["actor"].listen(cam["q"].put)
                        return False
                    if cam["follow"] is not None:   # pose for the next frame
                        cam["actor"].set_transform(cam["follow"].pose(row, veh.get_location().z))
                    frame = world.get_snapshot().frame
                    img = None
                    try:
                        while img is None or img.frame < frame:
                            img = cam["q"].get(timeout=2.0)
                    except queue.Empty:
                        if img is None:
                            return False
                    a = np.frombuffer(img.raw_data, dtype=np.uint8).reshape(img.height, img.width, 4)
                    Image.fromarray(a[:, :, 2::-1]).save(os.path.join(d, f"{cam['n']:05d}.jpg"), quality=97,
                                                         subsampling=0)
                    rows.append({k: clean(v) for k, v in row.items()})
                    cam["n"] += 1
                    return False

                rng = np.random.default_rng(0)
                try:
                    rows_all, status = R.run_one(world, path, "stanley", sc, rng, False, {}, hook=hook,
                                                 envelope=mode)
                finally:
                    if cam["actor"] is not None:
                        cam["actor"].stop(); cam["actor"].destroy()
                meta = dict(scenario=sc_name, mode=mode, status=status, frames=cam["n"],
                            patch_mu=[b["mu"] for b in boxes], rows=rows)
                with open(os.path.join(d, "meta.json"), "w") as f:
                    json.dump(meta, f)
                print(f"  {status}: {cam['n']} frames -> {d}")
    finally:
        world.apply_settings(original)
        print("\n[sim] restored original world settings")


def clean(v):
    """JSON-safe scalar: numpy types -> Python, NaN/inf -> None."""
    if isinstance(v, (np.bool_, bool)):
        return float(v)
    if isinstance(v, (np.integer, np.floating, int, float)):
        v = float(v)
        return v if math.isfinite(v) else None
    return v


def draw_patch_ground(world, carla, b, life=900.0):
    """Diagonal hatch on the road inside the friction box (debug lines are visible to cameras)."""
    c, s = math.cos(b["yaw"]), math.sin(b["yaw"])
    col, z = carla.Color(90, 170, 255), b["cz"] + 0.15
    to_w = lambda u, w: carla.Location(x=b["cx"] + u * c - w * s, y=-(b["cy"] + u * s + w * c), z=z)
    ex, ey = b["ex"], b["ey"]
    for k in np.arange(-ex - ey, ex + ey, 3.0):   # lines u - w = k, clipped to the box
        w0, w1 = max(-ey, -ex - k), min(ey, ex - k)
        if w1 > w0:
            world.debug.draw_line(to_w(k + w0, w0), to_w(k + w1, w1), 0.08, col, life)


# ----------------------------------------------------------------------------- rendering (no CARLA)
def font(size, bold=False):
    from matplotlib import font_manager
    f = font_manager.findfont(font_manager.FontProperties(family="DejaVu Sans", weight="bold" if bold else "normal"))
    return ImageFont.truetype(f, size)


def box(dr, xy, alpha=170):
    dr.rounded_rectangle(xy, radius=8, fill=PANEL + (alpha,))


def hud(img, r, mode, k, end_status=None, detect_at=None):
    """Overlay the live HUD on one frame (RGB PIL image, any size; laid out for 960 x 540)."""
    s = img.width / 960.0 * (0.7 if img.width >= 1600 else 1.0)   # slimmer HUD on full-screen video
    ov = Image.new("RGBA", img.size, (0, 0, 0, 0))
    dr = ImageDraw.Draw(ov)

    def P(*v):
        """Layout coords (960 x 540 design) -> pixels; right/bottom elements stay anchored to the edge."""
        out = []
        for i, c in enumerate(v):
            if i % 2 == 0:
                out.append(c * s if c < 268 else img.width - (960 - c) * s)   # grip panel + clock: right
            else:
                out.append(c * s if c < 270 else img.height - (540 - c) * s)
        return tuple(int(round(c)) for c in out)
    name, col = MODES[mode]
    f_s, f_m, f_l, f_xl = font(int(15 * s)), font(int(18 * s), True), font(int(34 * s), True), font(int(46 * s), True)

    # mode chip + time
    box(dr, P(14, 14, 250, 52)); dr.rectangle(P(14, 14, 22, 52), fill=col + (255,))
    dr.text(P(32, 22), name, font=f_m, fill=INK)
    box(dr, P(856, 14, 946, 52)); dr.text(P(868, 22), f"{r['t']:5.1f} s", font=f_m, fill=INK)
    if abs(r.get("probe_deg") or 0.0) > 0.2:
        box(dr, P(14, 58, 180, 90)); dr.text(P(26, 64), "~ probing grip", font=f_s, fill=col)

    # status banner
    detected, inside = (r.get("fe_ident") or 0) > 0, (r.get("in_patch") or 0) > 0
    if detected:
        txt, c = "GRIP LOSS DETECTED", RED
    elif inside:
        txt, c = "on low-grip patch · not detected yet", PATCH_BLUE
    else:
        txt, c = None, None
    if txt:
        tw = dr.textlength(txt, font=f_m)
        x0 = (img.width - tw) / 2
        dr.rounded_rectangle((x0 - 16 * s, 14 * s, x0 + tw + 16 * s, 52 * s), radius=int(8 * s),
                             fill=PANEL + (200,), outline=c + (255,), width=max(1, int(2 * s)))
        dr.text((x0, 22 * s), txt, font=f_m, fill=c)

    # speed box
    box(dr, P(14, 410, 260, 526))
    dr.text(P(28, 418), "speed", font=f_s, fill=SUB)
    dr.text(P(28, 438), f"{r['v'] * 3.6:4.0f}", font=f_l, fill=INK)
    dr.text(P(118, 456), "km/h", font=f_s, fill=SUB)
    cap = r.get("v_cap")
    if cap is not None and cap * 3.6 < 120:
        dr.text(P(170, 438), "limit", font=f_s, fill=SUB)
        dr.text(P(170, 456), f"{cap * 3.6:.0f}", font=f_m, fill=col)
    dr.text(P(28, 496), f"lane offset {abs(r['e_y']):.1f} m", font=f_s,
            fill=RED if abs(r["e_y"]) > 3 else INK)

    # grip gauge: estimate (mode colour) vs true grip on the patch (white tick)
    box(dr, P(276, 410, 946, 526))
    mu_hat, mu_true = r.get("mu_hat") or MU_DRY, r.get("mu_true") or MU_DRY
    dr.text(P(292, 418), "grip estimate", font=f_s, fill=SUB)
    dr.text(P(292, 438), f"{mu_hat:.2f} g", font=f_l, fill=col)
    gx0, gx1, gy0, gy1 = P(470, 450, 926, 470)[0], P(926)[0], P(0, 450)[1], P(0, 470)[1]
    gx = lambda m: gx0 + (gx1 - gx0) * min(max(m, 0.0), 2.4) / 2.4
    dr.rounded_rectangle((gx0, gy0, gx1, gy1), radius=int(4 * s), fill=(60, 66, 76, 255))
    dr.rounded_rectangle((gx0, gy0, max(gx(mu_hat), gx0 + 6 * s), gy1), radius=int(4 * s), fill=col + (255,))
    for m, lab in ((0.45, "wet"), (2.24, "dry")):
        dr.text((gx(m) - 10 * s, gy1 + 4 * s), lab, font=f_s, fill=SUB)
    if inside:
        x = gx(mu_true)
        dr.rectangle((x - 2 * s, gy0 - 8 * s, x + 2 * s, gy1 + 8 * s), fill=INK + (255,))
        dr.text((x + 6 * s, gy0 - 26 * s), f"true {mu_true:.2f} g", font=f_s, fill=INK)
    if detect_at is not None:
        dr.text(P(292, 496), f"detected {detect_at:.0f} m into the patch", font=f_s, fill=INK)

    if end_status:
        txt, c = {"stopped_safe": ("STOPPED SAFELY", GREEN), "off_track": ("LEFT THE ROAD", RED),
                  "completed": ("COMPLETED", GREEN)}.get(end_status, (end_status.upper(), INK))
        tw = dr.textlength(txt, font=f_xl)
        x0, y0 = (img.width - tw) / 2, img.height * 0.36
        dr.rounded_rectangle((x0 - 24 * s, y0 - 14 * s, x0 + tw + 24 * s, y0 + 64 * s), radius=int(10 * s),
                             fill=PANEL + (220,), outline=c + (255,), width=max(2, int(3 * s)))
        dr.text((x0, y0), txt, font=f_xl, fill=c)
    return Image.alpha_composite(img.convert("RGBA"), ov).convert("RGB")


def card(size, title, lines):
    img = Image.new("RGB", size, PANEL)
    dr = ImageDraw.Draw(img)
    s = size[0] / 1920
    y = size[1] * 0.36
    ft, fl = font(int(52 * s), True), font(int(28 * s))
    dr.text((size[0] / 2, y), title, font=ft, fill=INK, anchor="mm")
    for i, (t, c) in enumerate(lines):
        dr.text((size[0] / 2, y + (80 + 48 * i) * s), t, font=fl, fill=c, anchor="mm")
    return img


def ffmpeg_exe():
    exe = shutil.which("ffmpeg")
    if exe:
        return exe
    try:
        import imageio_ffmpeg
        return imageio_ffmpeg.get_ffmpeg_exe()
    except ImportError:
        raise SystemExit("ffmpeg not found: install it or run  pip install imageio-ffmpeg")


def detect_distance(rows):
    """Metres into the patch at the first grip-loss flag (None if never)."""
    s_in = next((r["s"] for r in rows if (r.get("in_patch") or 0) > 0), None)
    s_det = next((r["s"] for r in rows if (r.get("fe_ident") or 0) > 0), None)
    return None if s_in is None or s_det is None else max(0.0, s_det - s_in)


RESULT = {"stopped_safe": ("stopped safely", GREEN), "off_track": ("left the road", RED),
          "completed": ("completed", GREEN)}


def encoder(exe, size, out, hq=False, fps60=False):
    """hq: near-transparent H.264 (CRF 16, slow preset, high profile) for upload to YouTube etc.
    fps60: motion-interpolate 20 -> 60 fps for smoother playback."""
    q = ["-preset", "slow", "-crf", "16", "-profile:v", "high", "-tune", "film"] if hq else \
        ["-preset", "veryfast", "-crf", "20"]
    vf = ["-vf", "minterpolate=fps=60:mi_mode=mci:mc_mode=aobmc:vsbmc=1"] if fps60 else []
    cmd = [exe, "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{size[0]}x{size[1]}",
           "-r", str(FPS), "-i", "-", *vf, "-c:v", "libx264", *q,
           "-pix_fmt", "yuv420p", "-movflags", "+faststart", out]
    p = subprocess.Popen(cmd, stdin=subprocess.PIPE)
    return p, (lambda im: p.stdin.write(np.asarray(im, dtype=np.uint8).tobytes()))


def run_frames(sc, r, det, size, k0=0, k1=None):
    """HUD frames of one run, scaled to size, then a held end frame (2.5 s)."""
    n = r["frames"]
    k1 = n if k1 is None else k1
    for k in range(k0, k1):
        row = r["rows"][k]
        im = Image.open(os.path.join(OUT, sc, r["mode"], f"{k:05d}.jpg")).convert("RGB").resize(size)
        yield hud(im, row, r["mode"], k, r["status"] if k == n - 1 else None,
                  det if (row.get("fe_ident") or 0) > 0 else None)


def side_frames(sc, runs, detect, pw, ph, k0=0):
    """Runs side by side, time-aligned; a finished run holds its end frame."""
    nframes, hold = max(r["frames"] for r in runs), int(2.5 * FPS)
    gens = [run_frames(sc, r, d, (pw, ph), min(k0, r["frames"] - 1)) for r, d in zip(runs, detect)]
    last = [None] * len(runs)
    for _ in range(max(k0, 0), nframes + hold):
        canvas = Image.new("RGB", (pw * len(runs), ph), PANEL)
        for j, g in enumerate(gens):
            last[j] = next(g, last[j])
            canvas.paste(last[j], (j * pw, 0))
        yield canvas


def render(args):
    exe = ffmpeg_exe()
    for sc in args.scenarios:
        runs = []
        for m in args.modes:
            f = os.path.join(OUT, sc, m, "meta.json")
            if os.path.exists(f):
                runs.append(json.load(open(f)))
            else:
                print(f"  skip {sc}/{m}: not recorded")
        if not runs:
            continue
        n = len(runs)
        mu = runs[0]["patch_mu"][0] if runs[0]["patch_mu"] else None
        kind = "ice" if mu is not None and mu < 0.3 else "wet"
        detect = [detect_distance(r["rows"]) for r in runs]
        seq = args.layout == "seq" or n == 1
        native = Image.open(os.path.join(OUT, sc, runs[0]["mode"], "00000.jpg")).size
        size = native if seq else (1920, (1920 // n) * 9 // 16)

        out = os.path.join(OUT, f"{sc}{'_hq' if args.hq else ''}.mp4")
        p, put = encoder(exe, size, out, args.hq, args.fps60)
        sub = (f"CARLA Town03 · Tesla Model 3 · Stanley steering · true grip on patch ≈ {mu:.2f} g"
               if mu else "CARLA Town03 · Tesla Model 3 · Stanley steering")
        what = "black ice" if kind == "ice" else "wet"
        title = card(size, f"Hidden {what} patch on a corner",
                     [(" vs ".join(MODES[r["mode"]][0] for r in runs), INK), (sub, SUB)])
        for _ in range(int(2.5 * FPS)):
            put(title)
        if seq:
            for i, (r, d) in enumerate(zip(runs, detect)):
                name, col = MODES[r["mode"]]
                c = card(size, f"Run {i + 1} of {n}: {name}", [("same corner, same patch, same start", SUB)])
                for _ in range(int(1.5 * FPS)):
                    put(c)
                im = None
                for im in run_frames(sc, r, d, size):
                    put(im)
                for _ in range(int(2.5 * FPS)):
                    put(im)
        else:
            pw = 1920 // n
            for im in side_frames(sc, runs, detect, pw, pw * 9 // 16):
                put(im)

        lines = []
        for r, dd in zip(runs, detect):
            res = RESULT.get(r["status"], (r["status"], INK))[0]
            det = f"grip loss found {dd:.0f} m into the patch" if dd is not None else "grip loss not detected"
            lines.append((f"{MODES[r['mode']][0]}: {det}, {res}", MODES[r["mode"]][1]))
        lines.append(("Probing measures grip on the straight before the corner, where it is still cheap.", SUB))
        end = card(size, "Result", lines)
        for _ in range(int(4 * FPS)):
            put(end)
        p.stdin.close(); p.wait()
        print(f"-> {out}")

        if not args.no_gif and n > 1:           # README GIF: side by side, from 3 s before the patch
            k_in = min(next((i for i, row in enumerate(r["rows"]) if (row.get("in_patch") or 0) > 0), 0)
                       for r in runs)
            pw = 480
            tmp = os.path.join(OUT, f"{sc}_gif.mp4")
            gp, gput = encoder(exe, (pw * n, pw * 9 // 16), tmp)
            for im in side_frames(sc, runs, detect, pw, pw * 9 // 16, max(0, k_in - 3 * FPS)):
                gput(im)
            gp.stdin.close(); gp.wait()
            gif = os.path.join(OUT, f"{sc}.gif")
            vf = ("fps=10,split[a][b];[a]palettegen=max_colors=96[p];"
                  "[b][p]paletteuse=dither=bayer:bayer_scale=3")
            subprocess.run([exe, "-y", "-loglevel", "error", "-i", tmp, "-vf", vf, gif], check=True)
            os.remove(tmp)
            print(f"-> {gif}  ({os.path.getsize(gif) / 1e6:.1f} MB)")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("stage", choices=["record", "render", "both"])
    ap.add_argument("-s", "--scenarios", nargs="+", default=["wet_corner_long"])
    ap.add_argument("-m", "--modes", nargs="+", default=["none", "probe"], choices=list(MODES))
    ap.add_argument("--look", choices=["real", "debug"], default="real",
                    help="real: matched weather, no debug drawings; debug: blue patch box and hatching")
    ap.add_argument("--view", choices=list(VIEWS), default="chase")
    ap.add_argument("--layout", choices=["seq", "side"], default="seq",
                    help="seq: each run full screen one after another; side: side by side")
    ap.add_argument("--no-gif", action="store_true")
    ap.add_argument("--res", default="1920x1080", help="record: camera resolution, e.g. 2560x1440 or 3840x2160")
    ap.add_argument("--hq", action="store_true",
                    help="render: high-quality master <scenario>_hq.mp4 (not for git: upload it, e.g. YouTube)")
    ap.add_argument("--fps60", action="store_true", help="render: interpolate to 60 fps (slow)")
    args = ap.parse_args()
    if args.stage in ("record", "both"):
        record(args)
    if args.stage in ("render", "both"):
        render(args)


if __name__ == "__main__":
    main()
