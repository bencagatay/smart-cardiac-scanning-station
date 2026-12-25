"""Shared constants and signal-prep helpers for the MIT-BIH -> F411RE ML pipeline.

Two different resamplers exist on purpose:
  - own_recording_decimate(): the EXACT boxcar 10:1 decimation ml.c will run on
    real 1 kHz hardware samples. Used on our own recordings so the Stage 6
    offline dry-run tests the real on-device preprocessing, not an idealized one.
  - mitbih_resample_100hz(): polyphase resampling (360 Hz -> 100 Hz is a 5/18
    ratio, not an integer decimation) for the public pretraining set, which
    never touches the firmware and has no such bit-exactness requirement.
"""
import os
import io
import numpy as np
import pandas as pd
from scipy.signal import resample_poly

FS_OWN = 1000        # our hardware's native ADC rate
FS_MITBIH = 360       # MIT-BIH Arrhythmia Database native rate
FS_TARGET = 100       # shared model input rate
WIN_SEC = 5
WIN_LEN = WIN_SEC * FS_TARGET   # 500 samples

# de Chazal et al. (2004) inter-patient split. Records 102/104/107/217 carry
# paced rhythms and are excluded from both sets per the same protocol.
DS1_RECORDS = [101, 106, 108, 109, 112, 114, 115, 116, 118, 119,
               122, 124, 201, 203, 205, 207, 208, 209, 215, 220, 223, 230]
DS2_RECORDS = [100, 103, 105, 111, 113, 117, 121, 123, 200, 202,
               210, 212, 213, 214, 219, 221, 222, 228, 231, 232, 233, 234]

AAMI_NORMAL = set('NLRej')
AAMI_ABNORMAL = set('SAaJVEF/fQ')  # S, V, F, Q classes collapsed to one label

# Rhythm annotations (wfdb aux_note, '(' prefixed) serious enough to mark a
# window abnormal even when individual beat symbols inside it read as 'N' -
# MIT-BIH's paroxysmal-AFIB records are the classic case this guards against.
SERIOUS_RHYTHMS = {'(AFIB', '(AFL', '(VT', '(VFL', '(VF', '(B', '(T', '(SVTA', '(PREX'}
NORMAL_RHYTHM_MARKERS = {'(N', '(NSR'}


def own_recording_decimate(samples):
    """10:1 boxcar decimation, matching ml.c's ML_Step() accumulator exactly."""
    n = (len(samples) // 10) * 10
    return samples[:n].reshape(-1, 10).mean(axis=1)


def mitbih_resample_100hz(samples):
    """Resample MIT-BIH's 360 Hz to our own hardware's DECIMATION PATH, not
    just its final rate: 360 -> 1000 Hz via a proper polyphase anti-alias
    filter (360*25/9=1000, exact), then the SAME 10:1 boxcar own_recording_
    decimate() our own recordings and ml.c go through. Naively resampling
    360->100 directly (5/18) uses resample_poly's own anti-alias filter
    shape, which is NOT the same frequency response as a boxcar average -
    training and target domains would reach "100 Hz" through two differently
    -shaped low-pass filters, itself a domain-gap source distinct from any
    real hardware noise difference."""
    at_1khz = resample_poly(samples, up=25, down=9)  # 360 * 25/9 = 1000
    return own_recording_decimate(at_1khz)


def zscore_window(w):
    mu, sd = w.mean(), w.std()
    return (w - mu) / sd if sd > 1e-6 else w - mu


RECORDINGS_DIR = os.path.join(os.path.dirname(__file__), '..', 'recordings')


def list_own_recordings():
    return sorted(f for f in os.listdir(RECORDINGS_DIR) if f.endswith('.csv'))


def load_own_recording(csv_name):
    """ecg_filt (r.ecg_f's logged copy) + sqi, at the firmware's native 1 kHz -
    caller decimates with own_recording_decimate() before windowing.

    monitor.py records every line the serial port emits verbatim, including
    the once-a-second '#'-prefixed "# HRV ..." summary line interleaved into
    the same file (see host_tool/monitor.py) - NOT a missing/corrupt sample,
    just a different line format sharing the recording. A plain pd.read_csv
    parses those as a full row of NaN once every ~1000 rows, and z-scoring a
    window containing even one NaN NaNs the ENTIRE window (mean/std of any
    array containing NaN is NaN) - silently destroying ~1 in ~3 five-second
    windows. Filter '#' lines out before parsing; the remaining CSV rows are
    still a contiguous 1 kHz sequence (the firmware doesn't skip an ADC
    sample to emit a log line, it just interleaves an extra line).
    """
    path = os.path.join(RECORDINGS_DIR, csv_name)
    with open(path, 'r') as f:
        lines = [ln for ln in f if not ln.lstrip().startswith('#')]
    df = pd.read_csv(io.StringIO(''.join(lines)))
    return df['ecg_filt'].to_numpy(dtype=np.float64), df['sqi'].to_numpy(dtype=np.float64)


def own_recording_windows(csv_name):
    """Yield (window_z, mean_sqi) 5 s/100 Hz windows, non-overlapping."""
    ecg_filt, sqi = load_own_recording(csv_name)
    ecg_100hz = own_recording_decimate(ecg_filt)
    sqi_100hz = own_recording_decimate(sqi)
    n = len(ecg_100hz)
    for start in range(0, n - WIN_LEN + 1, WIN_LEN):
        end = start + WIN_LEN
        yield zscore_window(ecg_100hz[start:end].astype(np.float32)), float(sqi_100hz[start:end].mean())
