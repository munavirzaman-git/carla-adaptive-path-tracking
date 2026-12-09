#!/usr/bin/env bash
# Re-record every README demo with the realistic pipeline (CARLA must be running, ideally
# started with -quality-level=Epic), then re-render the plot animations.
#
#   ./make_media.sh                      repo videos + GIFs at 1080p
#   RES=2560x1440 HQ=1 ./make_media.sh   also 1440p/60 fps masters (*_hq.mp4) for YouTube (slow)
set -e
RES=${RES:-1920x1080}

demo() {          # demo <args for record_demo.py>
  python record_demo.py record "$@" --res "$RES"
  python record_demo.py render "$@"
  if [ -n "$HQ" ]; then python record_demo.py render "$@" --hq --fps60; fi
}

demo -s combined        -c stanley adaptive_mrac_rob_prev           --view chase
demo -s steer_map_error -c stanley ampc_ratio adaptive_mrac_rob     --view chase
demo -s noisy_delayed   -c adaptive_mrac_cal adaptive_mrac_rob      --view chase
demo -s dry_real_push   -c stanley adaptive_mrac_rob_prev           --view top --t-end 32 --gif-start 19 --gif-seconds 11
demo -s nominal         -c adaptive_mrac_rob_prev                   --view top

if [ -n "$HQ" ]; then python make_animations.py --hq; else python make_animations.py; fi
ls -lh media/gifs media/videos | grep -v _frames
