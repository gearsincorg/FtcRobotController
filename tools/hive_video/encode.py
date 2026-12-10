"""Encodes the JPEG frames render.mjs wrote into an H.264 MP4, <out>_720.mp4 (1280 x 720, scaled down from the
frames).  With --1080 it also writes <out>_1080.mp4 (1920 x 1080).

    python tools/hive_video/encode.py FRAME_DIR OUT_PREFIX [FPS] [--1080]

Uses opencv-python (pip install opencv-python numpy).  On Windows it writes H.264 through Media Foundation (the
encoder built into Windows), so no ffmpeg is needed; elsewhere it tries H.264, then falls back to MPEG-4 (mp4v).
"""
import os
import sys

import cv2


def writer(path, size, fps):
    attempts = []
    if hasattr(cv2, 'CAP_MSMF'):
        attempts.append((cv2.CAP_MSMF, 'avc1'))
    attempts += [(cv2.CAP_FFMPEG, 'avc1'), (cv2.CAP_FFMPEG, 'mp4v')]
    for api, cc in attempts:
        w = cv2.VideoWriter(path, api, cv2.VideoWriter_fourcc(*cc), fps, size)
        if w.isOpened():
            print(f'  {os.path.basename(path)}: {cc} via {"Media Foundation" if api == getattr(cv2, "CAP_MSMF", -1) else "ffmpeg"}')
            return w
    sys.exit(f'could not open a video writer for {path}')


def main():
    full = '--1080' in sys.argv
    argv = [a for a in sys.argv if a != '--1080']
    frame_dir, out, fps = argv[1], argv[2], float(argv[3]) if len(argv) > 3 else 30.0
    files = sorted(f for f in os.listdir(frame_dir) if f.endswith('.jpg'))
    if not files:
        sys.exit('no frames')
    os.makedirs(os.path.dirname(out) or '.', exist_ok=True)
    big = writer(out + '_1080.mp4', (1920, 1080), fps) if full else None
    small = writer(out + '_720.mp4', (1280, 720), fps)
    for f in files:
        img = cv2.imread(os.path.join(frame_dir, f))
        if img.shape[1] != 1920 or img.shape[0] != 1080:
            img = cv2.resize(img, (1920, 1080), interpolation=cv2.INTER_AREA)
        if big:
            big.write(img)
        small.write(cv2.resize(img, (1280, 720), interpolation=cv2.INTER_AREA))
    if big:
        big.release()
    small.release()
    made = f'{out}_720.mp4' + (f', {out}_1080.mp4' if full else '')
    print(f'{len(files)} frames, {len(files) / fps:.1f} s: {made}')


if __name__ == '__main__':
    main()
