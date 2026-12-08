"""Interactive / CLI helper for v3.9.0-foc-f401 on COM23:
  --align       Run CAL_ZERO + FOC_ALIGN + FOC_SAVE (verifies enc_dir=+1 CCW)
  --set-home    Save current physical purple-pointer angle as permanent 0-deg Home in Flash!
  --demo-dial   Step pointer 0 -> 90 -> 180 -> 270 -> 0 deg CCW to verify purple dial alignment
  --chime N     Play 3-voice motor melody (0=Startup, 1=Mario, 2=Nokia, 3=Imperial)
  --bootsong N  Set 12V plug-in boot song (-1=mute, 0..3) and save to Flash Sector 5
"""
from __future__ import annotations

import argparse
import sys
import time

from run_v380_anticog_bench import BenchLinkV380


def main() -> int:
    ap = argparse.ArgumentParser(description="v3.9.0-foc-f401 CCW Dial, Persistent Home & Boot Chime Helper")
    ap.add_argument("--port", default="COM23")
    ap.add_argument("--align", action="store_true", help="Run FOC_ALIGN and save to Flash")
    ap.add_argument("--set-home", action="store_true", help="Save current pointer angle as permanent 0-deg Home")
    ap.add_argument("--demo-dial", action="store_true", help="Move pointer 0 -> 90 -> 180 -> 270 -> 0 deg (CCW)")
    ap.add_argument("--chime", type=int, default=None, help="Play song 0=Startup, 1=Mario, 2=Nokia, 3=Imperial")
    ap.add_argument("--bootsong", type=int, default=None, help="Set 12V boot song (-1=mute, 0..3) & FOC_SAVE")
    args = ap.parse_args()

    link = BenchLinkV380(port=args.port)
    try:
        link.cmd("STOP", "OK,STOP", check_fault=False)
        link.cmd("CLEAR", "OK,CLEAR", check_fault=False)
        link.fault_seen = 0
        link.poll(0.12)

        print("FW  :", link.cmd("INFO", "OK,INFO,"))
        enc = link.cmd("ENC_INFO", "OK,ENC_INFO,")
        print("ENC :", enc)
        print("HOME:", link.cmd("FOC_HOME_INFO", "OK,HOME_INFO,"))
        print("POS :", link.cmd("FOC_POS_INFO", "OK,POS_INFO,"))

        if args.align:
            print("Running FOC_ALIGN...")
            link.cmd("FOC_ALIGN", "OK,FOC_ALIGN")
            t0 = time.monotonic()
            while time.monotonic() - t0 < 3.5:
                link.poll(0.10)
                e2 = link.cmd("ENC_INFO", "OK,ENC_INFO,")
                if int(e2.split(",")[5]) == 1 and link.latest_foc.get("state", 0) == 0:
                    print("ALIGN DONE:", e2)
                    break
            print("SAVE:", link.cmd("FOC_SAVE", "OK,FOC_SAVE", timeout=3.5))

        if args.set_home:
            print("HOME_SET:", link.cmd("FOC_HOME_SET", "OK,FOC_HOME_SET"))
            print("SAVE    :", link.cmd("FOC_SAVE", "OK,FOC_SAVE", timeout=3.5))
            print("HOME    :", link.cmd("FOC_HOME_INFO", "OK,HOME_INFO,"))

        if args.bootsong is not None:
            print("BOOTSONG:", link.cmd(f"FOC_BOOTSONG,{args.bootsong}", "OK,FOC_BOOTSONG"))
            print("SAVE    :", link.cmd("FOC_SAVE", "OK,FOC_SAVE", timeout=3.5))

        if args.chime is not None:
            print(f"Playing song {args.chime}...")
            print("CHIME:", link.cmd(f"FOC_CHIME,{args.chime}", "OK,FOC_CHIME"))
            t0 = time.monotonic()
            while time.monotonic() - t0 < 4.5:
                link.poll(0.10)
                if link.latest_foc.get("state", 14) == 0 and time.monotonic() - t0 > 0.4:
                    break
            print("Chime finished.")

        if args.demo_dial:
            for deg in (0, 90, 180, 270, 0):
                link.cmd(f"FOC_POS,{deg * 1000}", "OK,FOC_POS")
                link.poll(1.0)
                pi = link.cmd("FOC_POS_INFO", "OK,POS_INFO,")
                p = pi.split(",")
                print(f"  Target={deg:3d} deg -> Actual={int(p[2])/1000.0:7.2f} deg (err={int(p[4])/1000.0:+.2f} deg)")
            link.cmd("STOP", "OK,STOP")

        return 0
    finally:
        link.close()


if __name__ == "__main__":
    sys.exit(main())
