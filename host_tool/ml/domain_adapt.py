"""Label-free domain adaptation onto our own hardware's noise profile
(Stage 3 of the plan). No clinical label ever exists for the 15 own
recordings, so nothing here invents one - this only fixes covariate shift
(this AD8232 front end's noise/electrode signature vs. MIT-BIH's clinical
leads), in two steps:

  1. BatchNorm recalibration: forward-only passes over our own windows so BN
     re-estimates activation statistics under this hardware's real signal.
     Conv/dense weights never move in this step.
  2. Confidence + SQI filtered normal-only fine-tune: only BN affine params
     and the final dense layer move, only on windows the pretrained model is
     already highly confident are normal AND the firmware's own SQI trusts -
     the same "trust this window" gate ml.c will use at inference time.

Three recordings are held out from BOTH steps and used only for the
before/after false-positive-rate check below, to catch adaptation that
memorized 27 minutes of two people instead of fixing a noise-domain gap.
"""
import os
import numpy as np
import tensorflow as tf

from common import list_own_recordings, own_recording_windows

MODEL_PATH = os.path.join(os.path.dirname(__file__), 'ecg_anomaly.keras')
ADAPTED_PATH = os.path.join(os.path.dirname(__file__), 'ecg_anomaly_adapted.keras')

SQI_MIN = 70          # only trust windows the firmware itself scores this well
CONF_MAX_ABNORMAL = 0.05  # only pseudo-normal if the pretrained model agrees strongly

# Fixed choice (not the 3 shortest by coincidence): spans 3 separate sessions
# so the held-out check isn't just one recording's noise character.
HOLDOUT_RECORDINGS = {
    'recording_20260718_132151.csv',
    'recording_20260718_014025.csv',
    'recording_20260718_010624.csv',
}


def gather_windows(recording_names):
    X, sqi = [], []
    for name in recording_names:
        for w, s in own_recording_windows(name):
            X.append(w)
            sqi.append(s)
    return np.array(X, dtype=np.float32), np.array(sqi, dtype=np.float32)


def false_positive_rate(model, X, threshold=0.5):
    if len(X) == 0:
        return float('nan')
    p = model.predict(X[..., None], verbose=0).ravel()
    return float((p >= threshold).mean())


if __name__ == '__main__':
    all_recordings = list_own_recordings()
    adapt_recordings = [r for r in all_recordings if r not in HOLDOUT_RECORDINGS]
    holdout_recordings = [r for r in all_recordings if r in HOLDOUT_RECORDINGS]
    print(f'adapting on {len(adapt_recordings)} recordings, '
          f'holding out {len(holdout_recordings)} for validation')

    model = tf.keras.models.load_model(MODEL_PATH)

    X_adapt, sqi_adapt = gather_windows(adapt_recordings)
    X_holdout, _ = gather_windows(holdout_recordings)

    fpr_adapt_before = false_positive_rate(model, X_adapt)
    fpr_holdout_before = false_positive_rate(model, X_holdout)
    print(f'before adaptation: FP rate adapt-set={fpr_adapt_before:.3f}, '
          f'holdout-set={fpr_holdout_before:.3f}')

    # --- Step 1: BN recalibration, forward-only, no gradients at all. -------
    ds = tf.data.Dataset.from_tensor_slices(X_adapt[..., None]).batch(64)
    for batch in ds:
        model(batch, training=True)  # updates BN moving stats only

    fpr_adapt_bn = false_positive_rate(model, X_adapt)
    fpr_holdout_bn = false_positive_rate(model, X_holdout)
    print(f'after BN recalibration: FP rate adapt-set={fpr_adapt_bn:.3f}, '
          f'holdout-set={fpr_holdout_bn:.3f}')
    bn_only_weights = model.get_weights()  # rollback point if fine-tune hurts

    # --- Step 2: confidence+SQI filtered normal-only fine-tune. -------------
    p_adapt = model.predict(X_adapt[..., None], verbose=0).ravel()
    keep = (p_adapt < CONF_MAX_ABNORMAL) & (sqi_adapt >= SQI_MIN)
    print(f'pseudo-normal fine-tune set: {keep.sum()}/{len(keep)} windows pass '
          f'(p<{CONF_MAX_ABNORMAL}, sqi>={SQI_MIN})')

    MIN_FT_WINDOWS = 50  # below this, a gradient step is fitting noise, not a distribution
    if keep.sum() < MIN_FT_WINDOWS:
        print(f'Too few confident windows ({keep.sum()} < {MIN_FT_WINDOWS}) to fine-tune '
              f'safely - skipping step 2, shipping the BN-recalibrated checkpoint as-is.')
        model.save(ADAPTED_PATH)
        print(f'Saved {ADAPTED_PATH} (BN-recalibration only, no fine-tune)')
        raise SystemExit(0)

    for layer in model.layers:
        layer.trainable = isinstance(layer, tf.keras.layers.BatchNormalization) \
            or layer.name == model.layers[-1].name

    model.compile(optimizer=tf.keras.optimizers.Adam(1e-4), loss='binary_crossentropy')
    X_ft = X_adapt[keep][..., None]
    y_ft = np.zeros(keep.sum(), dtype=np.float32)  # pseudo-normal, never pseudo-abnormal
    model.fit(X_ft, y_ft, epochs=5, batch_size=64, verbose=2,
              callbacks=[tf.keras.callbacks.EarlyStopping(monitor='loss', patience=2,
                                                            restore_best_weights=True)])

    fpr_adapt_after = false_positive_rate(model, X_adapt)
    fpr_holdout_after = false_positive_rate(model, X_holdout)
    print(f'after fine-tune: FP rate adapt-set={fpr_adapt_after:.3f}, '
          f'holdout-set={fpr_holdout_after:.3f}')

    if fpr_holdout_after > fpr_holdout_bn:
        print('WARNING: held-out FP rate got WORSE than BN-recalibration-only - this '
              'looks like memorization from too few fine-tune windows, not real '
              'adaptation. Rolling back to the BN-recalibrated checkpoint instead of '
              'shipping the fine-tuned one.')
        model.set_weights(bn_only_weights)

    model.save(ADAPTED_PATH)
    print(f'Saved {ADAPTED_PATH}')
    print('Re-run train_model.py-style DS2 evaluation on this checkpoint before '
          'exporting - reject it if DS2 sensitivity/specificity regressed.')
