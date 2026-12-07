"""Video of the grip-aware envelope: real CARLA footage with a live HUD, envelope modes side by side.

Two stages, so the HUD can be changed without running CARLA again:

    # 1. record (CARLA running): chase-camera frames + per-frame data -> media/video/<scenario>/<mode>/
    python record_friction_video.py record -s wet_corner_long ice_corner_long -m none probe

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
W, H, FPS = 960, 540, 20                  # camera size; 20 fps = one frame per 0.05 s control step
MODES = {"none": ("No envelope", (0, 184, 148)),
         "react": ("Reactive envelope", (244, 114, 48)),
         "probe": ("Probing envelope", (37, 125, 224))}
RED, GREEN, PATCH_BLUE = (236, 70, 71), (10, 172, 35), (132, 185, 243)
INK, SUB, PANEL = (239, 239, 239), (170, 170, 170), (17, 21, 28)
MU_DRY = 2.24


# ----------------------------------------------------------------------------- recording (CARLA)
def record(args):
    import carla
    import config as C
    import run_experiments as R
    from scenarios import SCENARIOS
    from sim_utils import connect, enable_sync, load_town, draw_path

    client = connect(C.HOST, C.PORT)
    world = load_town(client, C.TOWN)
    original = enable_sync(world, C.DT)
    try:
        world.tick()
        path = R.get_reference(world, argparse.Namespace(new_route=False, seed=C.ROUTE_SEED, start=None, goal=None))
        draw_path(world, path)
        for sc_name in args.scenarios:
            sc = SCENARIOS[sc_name]
            boxes = R.patch_boxes(path, sc)
            for b in boxes:                       # ground hatch so the patch reads on camera
                draw_patch_ground(world, carla, b)
            for mode in args.modes:
                d = os.path.join(OUT, sc_name, mode)
                shutil.rmtree(d, ignore_errors=True)
                os.makedirs(d)
                print(f"\n=== recording {sc_name} | stanley + {mode} ===")
                cam = {"actor": None, "q": queue.Queue(), "n": 0}
                rows = []

                def hook(veh, st, row, info, cam=cam, rows=rows, d=d):
                    if cam["actor"] is None:      # attach the chase camera on the first step
                        bp = world.get_blueprint_library().find("sensor.camera.rgb")
                        bp.set_attribute("image_size_x", str(W)); bp.set_attribute("image_size_y", str(H))
                        bp.set_attribute("fov", "90")
                        tf = carla.Transform(carla.Location(x=-args.back, z=args.up), carla.Rotation(pitch=-args.pitch))
                        cam["actor"] = world.spawn_actor(bp, tf, attach_to=veh)
                        cam["actor"].listen(cam["q"].put)
                        return False
                    frame = world.get_snapshot().frame
                    img = None
                    try:
                        while img is None or img.frame < frame:
                            img = cam["q"].get(timeout=2.0)
                    except queue.Empty:
                        if img is None:
                            return False
                    a = np.frombuffer(img.raw_data, dtype=np.uint8).reshape(img.height, img.width, 4)
                    Image.fromarray(a[:, :, 2::-1]).save(os.path.join(d, f"{cam['n']:05d}.jpg"), quality=92)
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
    s = img.width / 960.0
    ov = Image.new("RGBA", img.size, (0, 0, 0, 0))
    dr = ImageDraw.Draw(ov)
    P = lambda *v: tuple(int(round(x * s)) for x in v)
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
        pw = 1920 // n if n > 1 else 1280
        ph = pw * 9 // 16
        size = (pw * n, ph)
        mu = runs[0]["patch_mu"][0] if runs[0]["patch_mu"] else None
        kind = "ice" if mu is not None and mu < 0.3 else "wet"
        detect = [detect_distance(r["rows"]) for r in runs]
        nframes = max(r["frames"] for r in runs)
        hold = int(2.5 * FPS)

        out = os.path.join(OUT, f"{sc}.mp4")
        cmd = [exe, "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{size[0]}x{size[1]}",
               "-r", str(FPS), "-i", "-", "-c:v", "libx264", "-preset", "veryfast", "-crf", "20",
               "-pix_fmt", "yuv420p", "-movflags", "+faststart", out]
        p = subprocess.Popen(cmd, stdin=subprocess.PIPE)
        put = lambda im: p.stdin.write(np.asarray(im, dtype=np.uint8).tobytes())

        title = card(size, f"Low-grip {kind} patch on a corner",
                     [(" vs ".join(MODES[r['mode']][0] for r in runs), INK),
                      (f"CARLA Town03 · Tesla Model 3 · Stanley steering · true grip on patch ≈ {mu:.2f} g"
                       if mu else "CARLA Town03 · Tesla Model 3 · Stanley steering", SUB)])
        for _ in range(int(2.5 * FPS)):
            put(title)

        last = [None] * n
        for k in range(nframes + hold):
            canvas = Image.new("RGB", size, PANEL)
            for j, r in enumerate(runs):
                i = min(k, r["frames"] - 1)
                ended = k >= r["frames"] - 1
                row = r["rows"][i]
                det = detect[j] if (row.get("fe_ident") or 0) > 0 else None
                if last[j] is None or not (ended and last[j][0] == i):
                    im = Image.open(os.path.join(OUT, sc, r["mode"], f"{i:05d}.jpg")).convert("RGB").resize((pw, ph))
                    last[j] = (i, hud(im, row, r["mode"], i, r["status"] if ended else None, det))
                canvas.paste(last[j][1], (j * pw, 0))
            put(canvas)

        lines = []
        for r, dd in zip(runs, detect):
            res = {"stopped_safe": "stopped safely", "off_track": "left the road", "completed": "completed"}.get(
                r["status"], r["status"])
            det = f"grip loss found {dd:.0f} m into the patch" if dd is not None else "grip loss not detected"
            lines.append((f"{MODES[r['mode']][0]}: {det}, {res}", MODES[r["mode"]][1]))
        lines.append(("Probing measures grip on the straight before the corner, where it is still cheap.", SUB))
        end = card(size, "Result", lines)
        for _ in range(int(4 * FPS)):
            put(end)
        p.stdin.close(); p.wait()
        print(f"-> {out}")

        if not args.no_gif:                     # short README GIF: from 3 s before the patch to the end
            k_in = min(next((i for i, row in enumerate(r["rows"]) if (row.get("in_patch") or 0) > 0), 0)
                       for r in runs)
            t0 = 2.5 + max(0, k_in - 3 * FPS) / FPS
            dur = (nframes + hold) / FPS - (t0 - 2.5)
            gif = os.path.join(OUT, f"{sc}.gif")
            gw = 960 if n > 1 else 640
            vf = f"fps=12,scale={gw}:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=128[p];[b][p]paletteuse=dither=bayer"
            subprocess.run([exe, "-y", "-loglevel", "error", "-ss", f"{t0:.2f}", "-t", f"{dur:.2f}", "-i", out,
                            "-vf", vf, gif], check=True)
            print(f"-> {gif}  ({os.path.getsize(gif) / 1e6:.1f} MB)")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("stage", choices=["record", "render", "both"])
    ap.add_argument("-s", "--scenarios", nargs="+", default=["wet_corner_long"])
    ap.add_argument("-m", "--modes", nargs="+", default=["none", "probe"], choices=list(MODES))
    ap.add_argument("--back", type=float, default=10.0, help="chase camera distance behind the car [m]")
    ap.add_argument("--up", type=float, default=5.0, help="chase camera height [m]")
    ap.add_argument("--pitch", type=float, default=17.0, help="chase camera downward pitch [deg]")
    ap.add_argument("--no-gif", action="store_true")
    args = ap.parse_args()
    if args.stage in ("record", "both"):
        record(args)
    if args.stage in ("render", "both"):
        render(args)


if __name__ == "__main__":
    main()
