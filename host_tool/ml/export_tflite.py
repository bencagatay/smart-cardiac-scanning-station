"""Export the (adapted) Keras model to a fully-integer TFLite model for
X-CUBE-AI (Stage 4). PTQ over QAT here specifically because Stage 2's
footprint estimate showed generous flash/RAM headroom - QAT is strictly
more engineering effort and is only worth it if PTQ's accuracy hit (checked
below, against DS2) proves unacceptable.
"""
import os
import numpy as np
import tensorflow as tf

from common import list_own_recordings, own_recording_windows

DATASET_PATH = os.path.join(os.path.dirname(__file__), 'dataset.npz')
ADAPTED_PATH = os.path.join(os.path.dirname(__file__), 'ecg_anomaly_adapted.keras')
TFLITE_PATH = os.path.join(os.path.dirname(__file__), 'ecg_anomaly_int8.tflite')

N_REP_MITBIH = 300
N_REP_OWN = 200


def representative_dataset():
    d = np.load(DATASET_PATH)
    rng = np.random.default_rng(0)
    idx = rng.choice(len(d['X_train']), size=min(N_REP_MITBIH, len(d['X_train'])), replace=False)
    for i in idx:
        yield [d['X_train'][i][None, :, None].astype(np.float32)]

    own_windows = []
    for name in list_own_recordings():
        for w, _ in own_recording_windows(name):
            own_windows.append(w)
    rng.shuffle(own_windows)
    for w in own_windows[:N_REP_OWN]:
        yield [w[None, :, None].astype(np.float32)]


def quantize():
    model = tf.keras.models.load_model(ADAPTED_PATH)
    converter = tf.lite.TFLiteConverter.from_keras_model(model)
    converter.optimizations = [tf.lite.Optimize.DEFAULT]
    converter.representative_dataset = representative_dataset
    converter.target_spec.supported_ops = [tf.lite.OpsSet.TFLITE_BUILTINS_INT8]
    converter.inference_input_type = tf.int8
    converter.inference_output_type = tf.int8
    tflite_model = converter.convert()
    with open(TFLITE_PATH, 'wb') as f:
        f.write(tflite_model)
    print(f'Saved {TFLITE_PATH} ({len(tflite_model)} bytes)')
    return tflite_model


def evaluate_on_ds2(tflite_model):
    interpreter = tf.lite.Interpreter(model_content=tflite_model)
    interpreter.allocate_tensors()
    in_detail = interpreter.get_input_details()[0]
    out_detail = interpreter.get_output_details()[0]
    in_scale, in_zero = in_detail['quantization']
    out_scale, out_zero = out_detail['quantization']

    d = np.load(DATASET_PATH)
    X_test, y_test = d['X_test'], d['y_test']

    preds = np.zeros(len(y_test), dtype=np.float32)
    for i, x in enumerate(X_test):
        q = np.round(x / in_scale + in_zero).astype(np.int8).reshape(1, -1, 1)
        interpreter.set_tensor(in_detail['index'], q)
        interpreter.invoke()
        out_q = interpreter.get_tensor(out_detail['index'])[0, 0]
        preds[i] = (out_q.astype(np.float32) - out_zero) * out_scale

    pred_label = (preds >= 0.5).astype(np.int64)
    tp = int(((pred_label == 1) & (y_test == 1)).sum())
    tn = int(((pred_label == 0) & (y_test == 0)).sum())
    fp = int(((pred_label == 1) & (y_test == 0)).sum())
    fn = int(((pred_label == 0) & (y_test == 1)).sum())
    sens = tp / max(tp + fn, 1)
    spec = tn / max(tn + fp, 1)
    print(f'Quantized int8 model on DS2: sensitivity={sens:.3f} specificity={spec:.3f} '
          f'(tp={tp} tn={tn} fp={fp} fn={fn})')


if __name__ == '__main__':
    tflite_model = quantize()
    evaluate_on_ds2(tflite_model)
