"""Build labeled 5 s / 100 Hz ECG windows from MIT-BIH for the segment-level
anomaly classifier (Stage 1 of the plan). Inter-patient DS1/DS2 split per
de Chazal et al. (2004) - DS1 trains (with a held-out-patient val slice),
DS2 is untouched until evaluation.

Label rule per window: abnormal if any beat inside it carries an AAMI
S/V/F/Q symbol, OR a serious rhythm (AFIB/AFL/VT/VFL/bigeminy/...) is active
at the window's start - MIT-BIH's paroxysmal-AFIB records annotate the
individual beats as 'N' during AFIB, so beat symbols alone would mislabel
those stretches as normal.
"""
import os
import bisect
import numpy as np
import wfdb

from common import (FS_TARGET, WIN_LEN, DS1_RECORDS, DS2_RECORDS,
                     AAMI_NORMAL, AAMI_ABNORMAL, SERIOUS_RHYTHMS,
                     mitbih_resample_100hz, zscore_window)

MITDB_DIR = os.path.join(os.path.dirname(__file__), 'mitdb')
OUT_PATH = os.path.join(os.path.dirname(__file__), 'dataset.npz')

# Patient-disjoint hold-out inside DS1 for model-selection/early-stopping,
# so validation never leaks the same patient's morphology into training.
DS1_VAL_RECORDS = [215, 220, 223, 230]


def load_serious_intervals(ann, resample_ratio):
    """Sorted (sample_at_100hz, is_serious) transitions from rhythm aux_notes."""
    transitions = []
    for samp, note in zip(ann.sample, ann.aux_note):
        if not note or note[0] != '(':
            continue
        tag = note.rstrip('\x00').split()[0]
        is_serious = tag in SERIOUS_RHYTHMS
        transitions.append((int(round(samp * resample_ratio)), is_serious))
    transitions.sort(key=lambda t: t[0])
    return transitions


def serious_at(transitions, sample_pos):
    if not transitions:
        return False
    idx = bisect.bisect_right([t[0] for t in transitions], sample_pos) - 1
    return transitions[idx][1] if idx >= 0 else False


def load_record_windows(record_id, stride):
    rec_path = os.path.join(MITDB_DIR, str(record_id))
    record = wfdb.rdrecord(rec_path)
    ann = wfdb.rdann(rec_path, 'atr')

    if 'MLII' not in record.sig_name:
        print(f'  record {record_id}: no MLII channel, skipping')
        return np.empty((0, WIN_LEN)), np.empty((0,), dtype=np.int64)
    ch = record.sig_name.index('MLII')

    sig_100hz = mitbih_resample_100hz(record.p_signal[:, ch])
    resample_ratio = FS_TARGET / record.fs  # e.g. 100/360

    beat_mask = np.array([s in AAMI_NORMAL or s in AAMI_ABNORMAL for s in ann.symbol])
    beat_samples_100hz = np.round(ann.sample[beat_mask] * resample_ratio).astype(np.int64)
    beat_abnormal = np.array([ann.symbol[i] in AAMI_ABNORMAL
                               for i in range(len(ann.symbol)) if beat_mask[i]])

    rhythm_transitions = load_serious_intervals(ann, resample_ratio)

    windows, labels = [], []
    n = len(sig_100hz)
    for start in range(0, n - WIN_LEN + 1, stride):
        end = start + WIN_LEN
        in_win = (beat_samples_100hz >= start) & (beat_samples_100hz < end)
        abnormal = bool(beat_abnormal[in_win].any()) or serious_at(rhythm_transitions, start)
        windows.append(zscore_window(sig_100hz[start:end]))
        labels.append(1 if abnormal else 0)

    return np.array(windows, dtype=np.float32), np.array(labels, dtype=np.int64)


def build_split(record_ids, stride, tag):
    Xs, ys, rec_ids = [], [], []
    for rid in record_ids:
        X, y = load_record_windows(rid, stride)
        n_abn = int(y.sum())
        print(f'  [{tag}] record {rid}: {len(y)} windows, {n_abn} abnormal ({100*n_abn/max(len(y),1):.1f}%)')
        Xs.append(X)
        ys.append(y)
        rec_ids.append(np.full(len(y), rid, dtype=np.int64))
    if not Xs:
        return np.empty((0, WIN_LEN), dtype=np.float32), np.empty((0,), dtype=np.int64), np.empty((0,), dtype=np.int64)
    return np.concatenate(Xs), np.concatenate(ys), np.concatenate(rec_ids)


if __name__ == '__main__':
    ds1_train_ids = [r for r in DS1_RECORDS if r not in DS1_VAL_RECORDS]

    print('Building DS1 train split (50% overlap)...')
    X_train, y_train, rec_train = build_split(ds1_train_ids, stride=WIN_LEN // 2, tag='train')

    print('Building DS1 val split (held-out patients, non-overlapping)...')
    X_val, y_val, rec_val = build_split(DS1_VAL_RECORDS, stride=WIN_LEN, tag='val')

    print('Building DS2 test split (non-overlapping, untouched until eval)...')
    X_test, y_test, rec_test = build_split(DS2_RECORDS, stride=WIN_LEN, tag='test')

    np.savez_compressed(
        OUT_PATH,
        X_train=X_train, y_train=y_train, rec_train=rec_train,
        X_val=X_val, y_val=y_val, rec_val=rec_val,
        X_test=X_test, y_test=y_test, rec_test=rec_test,
    )
    print(f'Saved {OUT_PATH}')
    print(f'train={len(y_train)} ({y_train.mean()*100:.1f}% abnormal), '
          f'val={len(y_val)} ({y_val.mean()*100:.1f}% abnormal), '
          f'test={len(y_test)} ({y_test.mean()*100:.1f}% abnormal)')
