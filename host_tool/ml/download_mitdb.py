"""One-time fetch of the MIT-BIH Arrhythmia Database (PhysioNet) into ./mitdb/."""
import os
import wfdb

DL_DIR = os.path.join(os.path.dirname(__file__), 'mitdb')

if __name__ == '__main__':
    os.makedirs(DL_DIR, exist_ok=True)
    wfdb.dl_database('mitdb', dl_dir=DL_DIR)
    print(f'Downloaded MIT-BIH to {DL_DIR}')
