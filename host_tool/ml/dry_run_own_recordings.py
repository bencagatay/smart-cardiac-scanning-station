"""Stage 6 offline dry-run: run the exact quantized int8 model, through the
exact preprocessing ml.c will use on-device, against every one of our own
15 recordings - BEFORE ever flashing firmware. Reports flagged-window rate
per recording and dumps a plot of each flagged window against the raw trace,
so a false-positive storm (one bad-contact stretch flagging a whole session)
can be told apart from sporadic, plausible flags by eye.
"""
import os
import numpy as np
import tensorflow as tf
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

from common import list_own_recordings, own_recording_windows, WIN_LEN

TFLITE_PATH = os.path.join(os.path.dirname(__file__), 'ecg_anomaly_int8.tflite')
PLOT_DIR = os.path.join(os.path.dirname(__file__), 'dry_run_plots')
FLAG_THRESHOLD = 0.60   # matches ML_Handle's Schmitt "set" edge in ml.c


def load_interpreter():
    interpreter = tf.lite.Interpreter(model_path=TFLITE_PATH)
    interpreter.allocate_tensors()
    return interpreter, interpreter.get_input_details()[0], interpreter.get_output_details()[0]


def infer(interpreter, in_d, out_d, window_z):
    in_scale, in_zero = in_d['quantization']
    out_scale, out_zero = out_d['quantization']
    q = np.round(window_z / in_scale + in_zero).astype(np.int8).reshape(1, -1, 1)
    interpreter.set_tensor(in_d['index'], q)
    interpreter.invoke()
    out_q = interpreter.get_tensor(out_d['index'])[0, 0]
    return float((out_q.astype(np.float32) - out_zero) * out_scale)


if __name__ == '__main__':
    os.makedirs(PLOT_DIR, exist_ok=True)
    interpreter, in_d, out_d = load_interpreter()

    total_windows = 0
    total_flagged = 0
    print(f'{"recording":40s} {"windows":>8s} {"flagged":>8s} {"rate":>7s}')
    for name in list_own_recordings():
        n = 0
        flagged_idx = []
        windows = []
        for i, (w, sqi) in enumerate(own_recording_windows(name)):
            p = infer(interpreter, in_d, out_d, w)
            windows.append((w, p, sqi))
            if p >= FLAG_THRESHOLD:
                flagged_idx.append(i)
            n += 1
        total_windows += n
        total_flagged += len(flagged_idx)
        rate = len(flagged_idx) / max(n, 1)
        print(f'{name:40s} {n:8d} {len(flagged_idx):8d} {rate:6.1%}')

        for i in flagged_idx:
            w, p, sqi = windows[i]
            fig, ax = plt.subplots(figsize=(8, 2.5))
            ax.plot(w)
            ax.set_title(f'{name} window {i}: p_abnormal={p:.2f} sqi={sqi:.0f}')
            fig.tight_layout()
            fig.savefig(os.path.join(PLOT_DIR, f'{name[:-4]}_w{i:04d}.png'), dpi=80)
            plt.close(fig)

    print(f'\nTOTAL: {total_flagged}/{total_windows} windows flagged '
          f'({total_flagged/max(total_windows,1):.1%})')
    print(f'Flagged-window plots written to {PLOT_DIR} - eyeball them for '
          f'"whole session flagged" (bad) vs. "sporadic, near motion/noise '
          f'stretches" (expected for a v1 telemetry-only signal).')
