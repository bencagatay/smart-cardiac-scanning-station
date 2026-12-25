"""Train the segment-level anomaly classifier on the MIT-BIH DS1 split
(Stage 2 of the plan). Strided convs instead of separate pooling layers
keep the CMSIS-NN op set small once this goes through X-CUBE-AI; filter
counts stay small (8/16/32) since this is a coarse "does this look off"
judgment - Pan-Tompkins still owns exact beat timing at full 1 kHz.
"""
import os
import numpy as np
import tensorflow as tf
from tensorflow.keras import layers, models

from common import WIN_LEN

DATASET_PATH = os.path.join(os.path.dirname(__file__), 'dataset.npz')
MODEL_PATH = os.path.join(os.path.dirname(__file__), 'ecg_anomaly.keras')


def build_model():
    """16/32/64 filters (doubled from the original 8/16/32 pass) - flash/RAM
    budget has generous headroom (Stage 2 estimate: tens of KB against ~438
    KB free flash), and the first pass's train/val gap (train AUC ~0.98 vs.
    val ~0.70) pointed at inter-patient generalization, not underfitting -
    but capacity was still cheap enough to rule out as a limiting factor
    before spending effort on harder domain-gap fixes."""
    inp = layers.Input(shape=(WIN_LEN, 1))
    x = layers.Conv1D(16, 15, strides=2, padding='same', use_bias=False)(inp)
    x = layers.BatchNormalization()(x)
    x = layers.ReLU()(x)
    x = layers.Conv1D(32, 11, strides=2, padding='same', use_bias=False)(x)
    x = layers.BatchNormalization()(x)
    x = layers.ReLU()(x)
    x = layers.Conv1D(64, 7, strides=2, padding='same', use_bias=False)(x)
    x = layers.BatchNormalization()(x)
    x = layers.ReLU()(x)
    x = layers.GlobalAveragePooling1D()(x)
    x = layers.Dense(32, activation='relu')(x)
    out = layers.Dense(1, activation='sigmoid')(x)
    return models.Model(inp, out, name='ecg_anomaly')


if __name__ == '__main__':
    d = np.load(DATASET_PATH)
    X_train, y_train = d['X_train'][..., None], d['y_train']
    X_val, y_val = d['X_val'][..., None], d['y_val']
    X_test, y_test = d['X_test'][..., None], d['y_test']

    # Normal-majority imbalance: class-weighted BCE, not resampling, so BN
    # (reused for domain adaptation later) still sees the true negative
    # distribution's statistics.
    n_pos, n_neg = y_train.sum(), len(y_train) - y_train.sum()
    class_weight = {0: 1.0, 1: n_neg / max(n_pos, 1)}
    print(f'train class weight: {class_weight}')

    model = build_model()
    model.compile(optimizer=tf.keras.optimizers.Adam(1e-3),
                   loss='binary_crossentropy',
                   metrics=[tf.keras.metrics.AUC(name='auc'),
                            tf.keras.metrics.Precision(name='precision'),
                            tf.keras.metrics.Recall(name='recall')])
    model.summary()

    callbacks = [
        tf.keras.callbacks.EarlyStopping(monitor='val_auc', mode='max',
                                          patience=8, restore_best_weights=True),
        tf.keras.callbacks.ReduceLROnPlateau(monitor='val_auc', mode='max',
                                              factor=0.5, patience=4),
    ]

    model.fit(X_train, y_train, validation_data=(X_val, y_val),
              class_weight=class_weight, epochs=60, batch_size=128,
              callbacks=callbacks, verbose=2)

    model.save(MODEL_PATH)
    print(f'Saved {MODEL_PATH}')

    print('\nDS2 (held-out) evaluation:')
    results = model.evaluate(X_test, y_test, verbose=0, return_dict=True)
    for k, v in results.items():
        print(f'  {k}: {v:.4f}')
