SOUND RECOGNITION CODE - 3 TARGET CLASSES
========================================

This updated code only trains on these folders/classes:
  clap
  tap_water
  glass_break

Put all three scripts in the SAME folder:
  feature_vector.py
  wav_pipeline.py
  sound_monitor.py

Install dependencies:
  python -m pip install numpy scipy
For live microphone use, also install:
  python -m pip install sounddevice

DATASET FOLDER LAYOUT
---------------------
data/
  clap/
    clap01.wav
    clap02.wav
    ...
  tap_water/
    water01.wav
    water02.wav
    ...
  glass_break/
    glass01.wav
    glass02.wav
    ...

Use at least 2 separate usable WAV files in each class for training. More is better;
try to collect 6-10 or more different recordings per class for a more meaningful test.
Recordings can have different source sample rates; they are resampled to 48 kHz.

CLAP RECORDINGS
---------------
A long recording (for example, 15 seconds) may contain multiple claps with gaps between
them. The pipeline detects separate high-energy bursts and creates an individual
one-second training window for each detected clap. Keep claps well separated where
possible (about 1 second apart is a useful starting point).

GLASS-BREAK RECORDINGS
----------------------
Use real recordings, including suitable downloaded recordings, saved as WAV files in
data/glass_break/. A 1-1.5 second clip can be used; if shorter than one second, it is
padded. A clip around 1.5-2 seconds gives more context. Make sure the breaking event is
not clipped off. Respect the source recording's licensing/usage terms.

RUN COMMANDS
------------
1. Train the three-class model:
   python sound_monitor.py train data/ --out model.npz

2. Test one WAV file:
   python sound_monitor.py file path/to/test.wav --model model.npz

3. Test with verbose state updates:
   python sound_monitor.py file path/to/test.wav --model model.npz --verbose

4. Run the live microphone recognizer:
   python sound_monitor.py live --model model.npz
   Press Ctrl+C to stop.

5. Print features for one recording (clap event extraction):
   python wav_pipeline.py --one data/clap/clap01.wav --class clap

6. Print features for running tap water:
   python wav_pipeline.py --one data/tap_water/water01.wav --class tap_water

7. Print features for a glass-break recording:
   python wav_pipeline.py --one data/glass_break/glass01.wav --class glass_break

8. Offline evaluation of the dataset:
   python wav_pipeline.py data/

IMPORTANT NOTES
---------------
- Only clap, tap_water, and glass_break folders are included. Other folders are ignored.
- Training requires at least 2 usable WAV files in EACH of the three class folders.
- This is a compact nearest-class-mean baseline, not a guaranteed accurate recognizer.
  Recognition and the unknown threshold must be tested/tuned using real recordings.
- The 35-value feature vector uses 16 log-spaced FFT bands, mean and variance per band,
  mean zero-crossing rate, and two RMS-dynamics features. Log-compressed power is optional.
- If live microphone audio is always labelled silence, adjust --gate (default 0.005).
- For a fair test, use distinct recordings for training and held-out evaluation. Do not
  assume a high score on synthetic/generated examples reflects real-world accuracy.
