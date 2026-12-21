#!/usr/bin/env python3
"""An original background track for the duck-sim film, synthesised here so the film carries no one
else's music: a gentle 96 BPM loop in C (two bars a chord: Am7 Fmaj7 G6 Cmaj7), soft pads, a
marimba-like arpeggio, a round bass, and a light kick and shaker under the middle of the film. It
follows the film's scenes: pads alone under the title, the arpeggio and bass from the diagram (5 s),
the beat from the walk (22 s) until the end card (the last 12 s), and it ends on C.

    uv run python scripts/film-music.py run/film-music.wav [seconds, default 120]

Mix it under the film's own sound (the duck's voice ducks it), e.g.:

    ffmpeg -i film.mp4 -i run/film-music.wav -filter_complex \
      "[0:a]aformat=sample_rates=48000:channel_layouts=stereo,asplit[d][s];[1:a]volume=-6dB[m];\
       [m][s]sidechaincompress=threshold=0.02:ratio=8:attack=10:release=400[md];\
       [d][md]amix=inputs=2:normalize=0:duration=first,alimiter=limit=0.97[a]" \
      -map 0:v -map "[a]" -c:v copy -c:a aac -b:a 192k -movflags +faststart film-music.mp4
"""
import sys
import wave

import numpy as np

SR = 48_000
BPM = 96
BEAT = 60 / BPM      # 0.625 s
BAR = 4 * BEAT       # 2.5 s
CHORD = 2 * BAR      # 5 s

# (bass note, pad voicing), voice-led around middle C; MIDI numbers
CHORDS = [
    (36, [60, 64, 67, 71]),  # Cmaj7
    (45, [60, 64, 67, 69]),  # Am7
    (41, [60, 64, 65, 69]),  # Fmaj7
    (43, [59, 62, 64, 67]),  # G6
]
# the arpeggio over a chord's two bars, in eighths: an index into the voicing, or a rest
ARP = [0, 2, 3, 2, 1, None, 2, 3, 0, 2, 3, None, 2, 1, None, None]
ARP_FROM, BEAT_FROM, OUTRO = 5.0, 22.0, 12.0

rng = np.random.default_rng(7)


def hz(m):
    return 440.0 * 2 ** ((m - 69) / 12)


def pad(f, dur):
    n = int((dur + 1.6) * SR)
    t = np.arange(n) / SR
    s = np.zeros(n)
    for cents in (-6, 0, 6):
        ff = f * 2 ** (cents / 1200)
        ph = rng.uniform(0, 2 * np.pi)
        for k, a in ((1, 1.0), (2, 0.2), (3, 0.07)):
            s += a * np.sin(2 * np.pi * ff * k * t + k * ph)
    env = np.minimum(t / 0.9, 1.0) * (1 - np.clip((t - dur) / 1.5, 0, 1)) ** 2
    return s * env * (1 + 0.08 * np.sin(2 * np.pi * 0.23 * t)) / 3


def pluck(f):
    t = np.arange(int(1.6 * SR)) / SR
    s = (np.sin(2 * np.pi * f * t) * np.exp(-t / 0.45)
         + 0.28 * np.sin(2 * np.pi * 4 * f * t) * np.exp(-t / 0.05)
         + 0.12 * np.sin(2 * np.pi * 3 * f * t) * np.exp(-t / 0.12))
    return s * np.minimum(t / 0.003, 1)


def bass(f):
    t = np.arange(int(1.2 * SR)) / SR
    s = np.sin(2 * np.pi * f * t) + 0.25 * np.sin(4 * np.pi * f * t)
    return s * np.minimum(t / 0.01, 1) * np.exp(-t / 0.5)


def kick():
    t = np.arange(int(0.4 * SR)) / SR
    phase = 2 * np.pi * np.cumsum(45 + 75 * np.exp(-t / 0.03)) / SR
    return np.sin(phase) * np.exp(-t / 0.13) * np.minimum(t / 0.002, 1)


def shaker():
    n = int(0.08 * SR)
    t = np.arange(n) / SR
    return np.diff(rng.standard_normal(n), prepend=0.0) * np.exp(-t / 0.018) * 0.5


def convolve(x, ir):
    n = len(x) + len(ir) - 1
    nfft = 1 << (n - 1).bit_length()
    return np.fft.irfft(np.fft.rfft(x, nfft) * np.fft.rfft(ir, nfft), nfft)[: len(x)]


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else "film-music.wav"
    length = float(sys.argv[2]) if len(sys.argv) > 2 else 120.0
    n = int((length + 3) * SR)
    dry = np.zeros((2, n))
    send = np.zeros((2, n))

    def add(sig, t0, pan=0.0, wet=0.0):
        i = int(t0 * SR)
        if i >= n:
            return
        sig = sig[: n - i]
        g = (np.cos((pan + 1) * np.pi / 4), np.sin((pan + 1) * np.pi / 4))
        for ch in (0, 1):
            dry[ch, i:i + len(sig)] += sig * g[ch]
            send[ch, i:i + len(sig)] += sig * g[ch] * wet

    segments = int(np.ceil(length / CHORD))
    for seg in range(segments):
        t0 = seg * CHORD
        root, voicing = CHORDS[(seg - (segments - 1)) % 4]  # the last chord is C
        last = seg == segments - 1
        for m, pan in zip(voicing, (-0.45, -0.15, 0.15, 0.45)):
            add(pad(hz(m), CHORD + (2.5 if last else 0.0)) * 0.15, t0, pan, 0.55)
        beat_on = lambda t: BEAT_FROM <= t < length - OUTRO
        for b in range(8):
            tb = t0 + b * BEAT
            if tb >= length - 0.5:
                break
            if tb >= ARP_FROM and b % 2 == 0:
                add(bass(hz(root)) * 0.34, tb, 0.0, 0.05)
            if beat_on(tb) and b % 2 == 0:
                add(kick() * 0.45, tb)
        for s, step in enumerate(ARP):
            ts = t0 + s * BEAT / 2
            if ts >= length - 1.0:
                break
            if step is not None and ts >= ARP_FROM:
                vel = 1.0 if s % 4 == 0 else 0.7
                add(pluck(hz(voicing[step] + 12)) * 0.2 * vel, ts, 0.35 if s % 2 == 0 else -0.35, 0.35)
            if s % 2 == 1 and beat_on(ts):
                add(shaker() * 0.1, ts, 0.25, 0.1)

    # a small room: decorrelated decaying noise, a touch of predelay, softened highs
    t = np.arange(int(2.2 * SR)) / SR
    ir = rng.standard_normal((2, len(t))) * np.exp(-t / 0.55)
    ir[:, : int(0.012 * SR)] = 0
    ir = np.array([np.convolve(ch, np.ones(6) / 6, "same") for ch in ir])
    ir /= np.sqrt((ir ** 2).sum(axis=1, keepdims=True))
    mix = dry + 0.5 * np.array([convolve(send[ch], ir[ch]) for ch in (0, 1)])

    mix = mix[:, : int(length * SR)]
    t = np.arange(mix.shape[1]) / SR
    mix *= np.sin(np.pi / 2 * np.clip(t / 2.5, 0, 1))                  # fade in
    mix *= np.cos(np.pi / 2 * np.clip((t - (length - 5)) / 5, 0, 1))   # fade out
    mix = np.tanh(1.2 * mix / np.abs(mix).max()) / np.tanh(1.2)
    mix *= 0.89 / np.abs(mix).max()                                    # -1 dBFS

    pcm = (mix.T * 32767).astype("<i2")
    with wave.open(path, "wb") as w:
        w.setnchannels(2)
        w.setsampwidth(2)
        w.setframerate(SR)
        w.writeframes(pcm.tobytes())
    print(f"{path}: {length:.0f} s, 48 kHz stereo")


if __name__ == "__main__":
    main()
