"""CARLA demo videos of the controller study: real footage with a live HUD, controllers side by side.

Same look and pipeline as record_friction_video.py: no debug drawings, the scenario's own weather,
a road-following camera, and two stages so the HUD can change without re-running CARLA.

    # 1. record (CARLA running; start it with -quality-level=Epic for the best image)
    python record_demo.py record -s combined -c stanley adaptive_mrac_rob_prev
    python record_demo.py record -s dry_real_push -c stanley adaptive_mrac_rob_prev --view top --t-end 25
    python record_demo.py record -s combined -c stanley adaptive_mrac_rob_prev --res 2560x1440

    # 2. render (no CARLA)
    python record_demo.py render -s combined -c stanley adaptive_mrac_rob_prev          # repo files
    python record_demo.py render -s combined -c stanley adaptive_mrac_rob_prev --hq --fps60   # YouTube master

Outputs keep the README's names:
    media/videos/<scenario>_<view>_<controller>.mp4      one run (1280 x 720)
    media/videos/<scenario>_<view>_side_by_side.mp4      runs side by side (1280 wide)
    media/gifs/<scenario>_<view>_side_by_side.gif        README GIF (720 wide, first --gif-seconds)
    media/videos/<scenario>_<view>_side_by_side_hq.mp4   --hq: 16:9 master at the recorded resolution
Frames are kept in media/videos/_frames/ (git-ignored). Runs here are NOT added to results/.
"""
import argparse
import json
import math
import os
import queue
import shutil
import subprocess

import numpy as np
from PIL import Image, ImageDraw

import record_friction_video as RV
from record_friction_video import FollowCam, card, clean, encoder, ffmpeg_exe, font, GREEN, INK, PANEL, RED, SUB

VDIR, GDIR = os.path.join("media", "videos"), os.path.join("media", "gifs")
FRAMES = os.path.join(VDIR, "_frames")
FPS = RV.FPS
NAME = {"pure_pursuit": "Pure Pursuit", "stanley": "Stanley", "adaptive_mrac": "MRAC (nominal)",
        "adaptive_mrac_cal": "High-gain MRAC", "adaptive_mrac_cal_fixed": "High-gain MRAC, fixed",
        "adaptive_mrac_rob": "MRAC-R", "adaptive_mrac_rob_fixed": "MRAC-R, fixed gain",
        "adaptive_mrac_rob_prev": "MRAC-RP", "adaptive_mrac_rob_prev_fixed": "MRAC-RP, fixed gain",
        "mpc_cal": "MPC", "ampc_ratio": "Adaptive MPC", "ampc_cal": "Adaptive MPC (abs.)"}
COLOR = {"pure_pursuit": (76, 155, 232), "stanley": (255, 159, 28), "adaptive_mrac_cal": (255, 94, 120),
         "adaptive_mrac_rob": (46, 196, 182), "adaptive_mrac_rob_prev": (123, 211, 137),
         "mpc_cal": (179, 146, 240), "ampc_ratio": (247, 120, 186)}
DESC = {"combined": "low grip + extra load + steering-map error + noise + 100 ms delay",
        "steer_map_error": "unknown, speed-dependent steering gain",
        "noisy_delayed": "150 ms steering delay + sensor noise",
        "dry_real_push": "realistic dry grip (μ ≈ 0.9), pushed to the friction limit",
        "nominal": "baseline, 40 km/h"}


class TopCam:
    """Straight-down camera above the car, turned with the road (not the car) so drift is visible."""

    def __init__(self, carla, path, up=32.0):
        self.carla, self.path, self.up, self.yaw = carla, path, up, None

    def pose(self, row, car_z):
        P = self.path
        i = min(int(np.searchsorted(P.s, row["s"])), P.n - 1)
        y = P.psi[i]
        self.yaw = y if self.yaw is None else self.yaw + 0.2 * math.atan2(math.sin(y - self.yaw), math.cos(y - self.yaw))
        c = self.carla
        return c.Transform(c.Location(x=float(row["x"]), y=float(-row["y"]), z=float(car_z + self.up)),
                           c.Rotation(yaw=float(-math.degrees(self.yaw)), pitch=-90.0))


# ----------------------------------------------------------------------------- recording (CARLA)
def record(args):
    import carla
    import config as C
    import run_experiments as R
    from scenarios import SCENARIOS
    from sim_utils import connect, enable_sync, load_town

    W, H = (int(v) for v in args.res.lower().split("x"))
    sc = SCENARIOS[args.scenario]
    tag = f"{args.scenario}_{args.view}"
    client = connect(C.HOST, C.PORT)
    load_town(client, C.TOWN)
    world = client.reload_world()             # clears debug drawings left by earlier runs
    orig_spawn = R.spawn_friction_patch
    R.spawn_friction_patch = lambda w, b, tf, draw=True, life=900.0: orig_spawn(w, b, tf, draw=False)
    original = enable_sync(world, C.DT)
    try:
        world.tick()
        path = R.get_reference(world, argparse.Namespace(new_route=False, seed=C.ROUTE_SEED, start=None, goal=None))
        for ctrl in args.controllers:
            d = os.path.join(FRAMES, tag, ctrl)
            shutil.rmtree(d, ignore_errors=True)
            os.makedirs(d)
            print(f"\n=== recording {args.scenario} | {ctrl} ({args.view}, {W}x{H}) ===")
            camctl = TopCam(carla, path) if args.view == "top" else FollowCam(carla, path, 8.0, 2.3, 0.15)
            cam = {"actor": None, "q": queue.Queue(), "n": 0}
            rows = []

            def hook(veh, st, row, info, cam=cam, rows=rows, d=d, camctl=camctl):
                if cam["actor"] is None:
                    bp = world.get_blueprint_library().find("sensor.camera.rgb")
                    for k, v in (("image_size_x", W), ("image_size_y", H), ("fov", 75 if args.view == "chase" else 60),
                                 ("motion_blur_intensity", 0.35), ("motion_blur_max_distortion", 0.2),
                                 ("bloom_intensity", 0.5), ("lens_flare_intensity", 0.15),
                                 ("chromatic_aberration_intensity", 0.15)):
                        if bp.has_attribute(k):
                            bp.set_attribute(k, str(v))
                    cam["actor"] = world.spawn_actor(bp, camctl.pose(row, veh.get_location().z))
                    cam["actor"].listen(cam["q"].put)
                    return False
                cam["actor"].set_transform(camctl.pose(row, veh.get_location().z))
                if args.t_end and row["t"] > args.t_end:
                    return True
                frame = world.get_snapshot().frame
                img = None
                try:
                    while img is None or img.frame < frame:
                        img = cam["q"].get(timeout=2.0)
                except queue.Empty:
                    if img is None:
                        return False
                if row["t"] < args.t_start:
                    return False
                a = np.frombuffer(img.raw_data, dtype=np.uint8).reshape(img.height, img.width, 4)
                Image.fromarray(a[:, :, 2::-1]).save(os.path.join(d, f"{cam['n']:05d}.jpg"), quality=97, subsampling=0)
                rows.append({k: clean(v) for k, v in row.items()})
                cam["n"] += 1
                return False

            try:
                _, status = R.run_one(world, path, ctrl, sc, np.random.default_rng(0), False, {}, hook=hook)
            finally:
                if cam["actor"] is not None:
                    cam["actor"].stop(); cam["actor"].destroy()
            with open(os.path.join(d, "meta.json"), "w") as f:
                json.dump(dict(scenario=args.scenario, ctrl=ctrl, view=args.view, status=status,
                               frames=cam["n"], rows=rows), f)
            print(f"  {status}: {cam['n']} frames -> {d}")
    finally:
        world.apply_settings(original)
        print("\n[sim] restored original world settings")


# ----------------------------------------------------------------------------- rendering (no CARLA)
def err_color(e):
    """green (0 m) -> yellow (0.3 m) -> red (>= 0.8 m)"""
    a = min(abs(e) / 0.8, 1.0)
    return (int(80 + 175 * min(1.0, 2 * a)), int(220 - 170 * max(0.0, 2 * a - 1)), 90)


def hud(img, r, ctrl, scenario, end_status=None):
    s = img.width / 960.0 * (0.7 if img.width >= 1600 else 1.0)
    ov = Image.new("RGBA", img.size, (0, 0, 0, 0))
    dr = ImageDraw.Draw(ov)
    Wi, Hi = img.size

    def P(*v):                                   # 960 x 540 layout; right/bottom anchored to the edges
        out = []
        for i, c in enumerate(v):
            out.append((c * s if c < 268 else Wi - (960 - c) * s) if i % 2 == 0 else
                       (c * s if c < 270 else Hi - (540 - c) * s))
        return tuple(int(round(c)) for c in out)

    box = lambda xy: dr.rounded_rectangle(xy, radius=int(8 * s), fill=PANEL + (175,))
    col = COLOR.get(ctrl, INK)
    f_s, f_m, f_l, f_xl = font(int(15 * s)), font(int(18 * s), True), font(int(30 * s), True), font(int(46 * s), True)

    box(P(14, 14, 250, 52)); dr.rectangle(P(14, 14, 22, 52), fill=col + (255,))
    dr.text(P(32, 22), NAME.get(ctrl, ctrl), font=f_m, fill=INK)
    box(P(856, 14, 946, 52)); dr.text(P(868, 22), f"{r['t']:5.1f} s", font=f_m, fill=INK)

    # speed + steering
    box(P(14, 420, 250, 526))
    dr.text(P(28, 428), "speed", font=f_s, fill=SUB)
    dr.text(P(28, 446), f"{r['v'] * 3.6:4.0f}", font=f_l, fill=INK)
    dr.text(P(108, 462), "km/h", font=f_s, fill=SUB)
    dr.text(P(28, 498), f"steering {r.get('delta_deg') or 0.0:+5.1f}°", font=f_s, fill=INK)
    th = r.get("theta")
    if th is not None:
        dr.text(P(160, 428), "learned θ̂", font=f_s, fill=SUB)
        dr.text(P(160, 446), f"{th:.2f}", font=f_m, fill=col)

    # cross-track error bar, ±1 m
    e = r["e_y"]
    box(P(276, 420, 946, 526))
    dr.text(P(292, 428), "cross-track error", font=f_s, fill=SUB)
    dr.text(P(292, 450), f"{e:+.2f} m", font=f_l, fill=err_color(e))
    x0, x1 = P(470, 0)[0], P(926, 0)[0]
    y = P(0, 470)[1]
    cx, half = (x0 + x1) / 2, (x1 - x0) / 2
    dr.rounded_rectangle((x0, y - 4 * s, x1, y + 4 * s), radius=int(4 * s), fill=(60, 66, 76, 255))
    dr.rectangle((cx - 1.5 * s, y - 12 * s, cx + 1.5 * s, y + 12 * s), fill=INK + (255,))
    xe = cx - max(-1.0, min(1.0, e)) * half           # e_y > 0 = left of path -> left on screen
    dr.ellipse((xe - 10 * s, y - 10 * s, xe + 10 * s, y + 10 * s), fill=err_color(e) + (255,),
               outline=(255, 255, 255, 255), width=max(1, int(2 * s)))
    dr.text((x0, y + 16 * s), "left 1 m", font=f_s, fill=SUB)
    dr.text((x1 - dr.textlength("right 1 m", font=f_s), y + 16 * s), "right 1 m", font=f_s, fill=SUB)

    if end_status in ("off_track", "completed", "stopped_safe"):
        txt, c = {"off_track": ("LEFT THE ROAD", RED), "completed": ("COMPLETED", GREEN),
                  "stopped_safe": ("STOPPED SAFELY", GREEN)}[end_status]
        tw = dr.textlength(txt, font=f_xl)
        xx, yy = (Wi - tw) / 2, Hi * 0.36
        dr.rounded_rectangle((xx - 24 * s, yy - 14 * s, xx + tw + 24 * s, yy + 64 * s), radius=int(10 * s),
                             fill=PANEL + (220,), outline=c + (255,), width=max(2, int(3 * s)))
        dr.text((xx, yy), txt, font=f_xl, fill=c)
    return Image.alpha_composite(img.convert("RGBA"), ov).convert("RGB")


def frames_of(tag, r, size, scenario):
    n = r["frames"]
    for k in range(n):
        im = Image.open(os.path.join(FRAMES, tag, r["ctrl"], f"{k:05d}.jpg")).convert("RGB").resize(size, Image.LANCZOS)
        yield hud(im, r["rows"][k], r["ctrl"], scenario, r["status"] if k == n - 1 else None)


def side(tag, runs, pw, ph, scenario, hold=2.5):
    gens = [frames_of(tag, r, (pw, ph), scenario) for r in runs]
    last = [None] * len(runs)
    for _ in range(max(r["frames"] for r in runs) + int(hold * FPS)):
        canvas = Image.new("RGB", (pw * len(runs), ph), PANEL)
        for j, g in enumerate(gens):
            last[j] = next(g, last[j])
            canvas.paste(last[j], (j * pw, 0))
        yield canvas


def render(args):
    exe = ffmpeg_exe()
    tag = f"{args.scenario}_{args.view}"
    runs = []
    for c in args.controllers:
        f = os.path.join(FRAMES, tag, c, "meta.json")
        if os.path.exists(f):
            runs.append(json.load(open(f)))
        else:
            print(f"  skip {c}: not recorded ({f})")
    if not runs:
        raise SystemExit("nothing recorded for this scenario/view")
    os.makedirs(GDIR, exist_ok=True)
    n = len(runs)
    names = " vs ".join(NAME.get(r["ctrl"], r["ctrl"]) for r in runs)
    sub = f"CARLA Town03 · Tesla Model 3 · {DESC.get(args.scenario, args.scenario)}"

    if args.hq:                                   # 16:9 master at the recorded resolution
        native = Image.open(os.path.join(FRAMES, tag, runs[0]["ctrl"], "00000.jpg")).size
        size = native
        out = os.path.join(VDIR, f"{tag}_side_by_side_hq.mp4" if n > 1 else f"{tag}_{runs[0]['ctrl']}_hq.mp4")
        p, put = encoder(exe, size, out, True, args.fps60)
        for _ in range(int(2.5 * FPS)):
            put(card(size, args.scenario, [(names, INK), (sub, SUB)]))
        pw = (size[0] // n) // 2 * 2
        ph = (pw * 9 // 16) // 2 * 2      # even sizes for H.264
        top = (size[1] - ph) // 2
        for im in side(tag, runs, pw, ph, args.scenario):
            canvas = Image.new("RGB", size, PANEL)
            canvas.paste(im, (0, top))
            if n > 1:                             # caption bands above and below the panels
                dr = ImageDraw.Draw(canvas)
                fs = font(int(size[0] / 60), True)
                dr.text((size[0] / 2, top / 2), f"{args.scenario}: {names}", font=fs, fill=INK, anchor="mm")
                dr.text((size[0] / 2, top + ph + (size[1] - top - ph) / 2), sub, font=font(int(size[0] / 80)),
                        fill=SUB, anchor="mm")
            put(canvas)
        p.stdin.close(); p.wait()
        print(f"-> {out}  ({os.path.getsize(out) / 1e6:.0f} MB)")
        return

    for r in runs:                                # per-controller videos, 1280 x 720
        out = os.path.join(VDIR, f"{tag}_{r['ctrl']}.mp4")
        p, put = encoder(exe, (1280, 720), out)
        for im in frames_of(tag, r, (1280, 720), args.scenario):
            put(im)
        p.stdin.close(); p.wait()
        print(f"-> {out}  ({os.path.getsize(out) / 1e6:.1f} MB)")
    if n < 2:
        return
    pw = (1280 // n) // 2 * 2
    ph = (pw * 9 // 16) // 2 * 2      # even sizes for H.264
    out = os.path.join(VDIR, f"{tag}_side_by_side.mp4")
    p, put = encoder(exe, (pw * n, ph), out)
    for im in side(tag, runs, pw, ph, args.scenario):
        put(im)
    p.stdin.close(); p.wait()
    print(f"-> {out}  ({os.path.getsize(out) / 1e6:.1f} MB)")

    gif = os.path.join(GDIR, f"{tag}_side_by_side.gif")
    vf = (f"fps=10,scale={args.gif_width}:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=128[p];"
          "[b][p]paletteuse=dither=bayer:bayer_scale=3")
    subprocess.run([exe, "-y", "-loglevel", "error", "-ss", f"{args.gif_start:.1f}", "-t", f"{args.gif_seconds:.1f}",
                    "-i", out, "-vf", vf, gif],
                   check=True)
    print(f"-> {gif}  ({os.path.getsize(gif) / 1e6:.1f} MB)")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("stage", choices=["record", "render", "both"])
    ap.add_argument("-s", "--scenario", default="combined")
    ap.add_argument("-c", "--controllers", nargs="+", default=["stanley", "adaptive_mrac_rob_prev"])
    ap.add_argument("--view", default="chase", choices=["chase", "top"])
    ap.add_argument("--t-start", type=float, default=0.0, help="record from this run time [s]")
    ap.add_argument("--t-end", type=float, default=40.0, help="stop the run at this time [s] (0 = full lap)")
    ap.add_argument("--res", default="1920x1080", help="record: camera resolution, e.g. 2560x1440")
    ap.add_argument("--gif-start", type=float, default=0.0, help="GIF starts this many seconds into the video")
    ap.add_argument("--gif-seconds", type=float, default=10.0)
    ap.add_argument("--gif-width", type=int, default=720)
    ap.add_argument("--hq", action="store_true", help="render: high-quality 16:9 master *_hq.mp4 (not for git)")
    ap.add_argument("--fps60", action="store_true", help="render: interpolate to 60 fps (with --hq; slow)")
    args = ap.parse_args()
    if args.stage in ("record", "both"):
        record(args)
    if args.stage in ("render", "both"):
        render(args)


if __name__ == "__main__":
    main()
