import queue
import time
import numpy as np
import sounddevice as sd

#FFT Implementation in python 
#The following fft function is a recursive function with O(nlogn) runtime

def fft(x):
    n = x.size
    if(n == 1):
        return x
    y_e = fft(x[::2])
    y_o = fft(x[1::2])
    y = [0]*n
    w = complex(np.cos(2*np.pi/n), np.sin(-2*np.pi/n))
    nby2 = int(n/2)
    for i in range(nby2):
        y[i] = y_e[i] + np.power(w,i)*y_o[i]
        y[i+nby2] = y_e[i] - np.power(w,i)*y_o[i]
    return np.array(y)

#Sampling frequency, N (number of samples) for fft
fs = 48000
N = 4096

# Test signal- three tones exactly on bin centres
t = np.arange(N) / fs
x = (
    1.0 * np.sin(2 * np.pi * (38 * fs / N) * t)
    + 0.4 * np.sin(2 * np.pi * (22 * fs / N) * t)
    + 0.2 * np.sin(2 * np.pi * (65 * fs / N) * t)
)

# Stage 1 - Periodic Hann window which reduces spectral leakage for off-bin tone
def hann(N):
    return 0.5 - 0.5 * np.cos(2 * np.pi * np.arange(N) / N)

WINDOW = hann(N)   # computed once, reused for every frame

# Stage 2: power spectrum. We avoid taking square root as it is computationally expensive
def power_spectrum(y):
    return y.real**2 + y.imag**2

# Stage 3: peak search + parabolic interpolation
def max_freq(y, min_bin=4, silence_thresh=100, sub_ratio=0.1):
    bin_size = fs / N
    p = power_spectrum(y)
    half = p[:N//2]

    #Find freq bin corresponding to max magnitude
    j = min_bin + int(np.argmax(half[min_bin:N//2 - 1]))

    #To avoid NaN
    if half[j] < silence_thresh:
        return None

    #Checking half frequencies to avoid octave errors 
    while j // 2 - 2 >= min_bin:
        lo, hi = j//2 - 2, j//2 + 3
        k = lo + int(np.argmax(half[lo:hi]))
        is_local_max = half[k] >= half[k-1] and half[k] >= half[k+1]
        if is_local_max and half[k] > sub_ratio * half[j]:
            j = k
        else:
            break

    #Parabolic interpolation
    mag = np.log(half[j-1:j+2] + 1e-30) #added 1e-30 to avoid log(0)
    prev, cur, nxt = mag
    denom = 2*cur - nxt - prev
    
    #Preventing division by 0
    if denom > 1e-12 and cur >=prev and cur>=nxt:
        freq = bin_size*(j-0.5) + bin_size*((cur - prev)/denom)
    else:
        freq = bin_size*j

    if not np.isfinite(freq) or freq <= 0:
        return None

    # Nearest note and cents deviation from it
    midi = 69 + 12*np.log2(freq/440.0)
    note = int(round(midi))
    cents = 100*(midi - note)
    return freq, note, cents

NOTE_NAMES = ['C','C#','D','D#','E','F','F#','G','G#','A','A#','B']
def note_name(midi):
    return f"{NOTE_NAMES[midi % 12]}{midi//12 - 1}"

# Processing chain for one frame
def process_frame(chunk):
    if not np.all(np.isfinite(chunk)):
        return None
    xw = chunk * WINDOW
    y = fft(xw)
    return max_freq(y)

# Fixed point stages mirroring the hardware (for generating test vectors)
def quantize(xf, bits=16):
    #Float [-1,1) -> signed integer, like the mic reader output.
    lo, hi = -2**(bits-1), 2**(bits-1) - 1
    return np.clip(np.round(xf * hi), lo, hi).astype(np.int64)

def window_fixed(xq, wbits=16):
    #Integer window multiply + shift (DSP48 multiply, then truncate)
    wq = np.round(WINDOW * (2**(wbits-1) - 1)).astype(np.int64)
    return (xq * wq) >> (wbits - 1)

def export_vectors(frame_float, prefix="vec"):
    #Write files for the Verilog testbenches.
    xq = quantize(frame_float)
    xw = window_fixed(xq)
    y = fft(xw.astype(np.float64))
    np.savetxt(f"{prefix}_mic_in.txt", xq, fmt="%d")
    np.savetxt(f"{prefix}_windowed.txt", xw, fmt="%d")
    np.savetxt(f"{prefix}_fft_expected.txt", np.column_stack([y.real, y.imag]), fmt="%.3f")

# Microphone stream 
def mic_stream(chunk_size=4096, samplerate=48000, channels=1, device=None):
    q = queue.Queue(maxsize=8)

    #Callback function which is called after a chunk of samples from the mic arrives
    def callback(indata, frames, time_info, status):
        if status:
            print(status)           
        try:
            q.put_nowait(indata[:, 0].copy())   
        except queue.Full:
            pass    

    with sd.InputStream(
        samplerate=samplerate,
        channels=channels,
        dtype="float32",
        blocksize=chunk_size,
        device=device,
        callback=callback,
    ):
        while True:
            chunk = q.get()
            dropped = 0
            while not q.empty():        
                chunk = q.get_nowait()
                dropped += 1
            yield chunk, dropped

# Offline self test: validates the custom FFT and the detector
def self_test():

    #On bin three-tone mix: around ~38*fs/N = 445.3 Hz
    r = process_frame(x)
    print("3-tone mix:", r[0], note_name(r[1]), f"{r[2]:+.1f} cents")

    # Off-bin tone with window: 440 Hz should read A4, ~0 cents
    x440 = 0.8*np.sin(2*np.pi*440*t)
    r = process_frame(x440)
    print("440 Hz   :", f"{r[0]:.2f} Hz", note_name(r[1]), f"{r[2]:+.1f} cents")

    # Low note E2 (82.41 Hz), the hard case for 11.7 Hz bins
    xe2 = 0.8*np.sin(2*np.pi*82.41*t)
    r = process_frame(xe2)
    print("E2       :", f"{r[0]:.2f} Hz", note_name(r[1]), f"{r[2]:+.1f} cents")

    # Silence
    print("silence  :", process_frame(np.zeros(N)))

    # Timing of the FFT (compare to the 85.3 ms chunk period)
    t0 = time.perf_counter(); fft(x); dt = (time.perf_counter() - t0)*1000
    print(f"FFT time = {dt:.1f} ms vs chunk period = {1000*N/fs:.1f} ms")

    export_vectors(x440, "vec_a440")

# Main loop
if __name__ == "__main__":

    #Tests for comparing against verilog
    self_test()
    
    #Printing the note detected from the microphone stream
    for chunk, dropped in mic_stream():
        t0 = time.perf_counter()
        r = process_frame(chunk)
        ms = (time.perf_counter() - t0)*1000
        if r is None:
            print(f"(silence)  [{ms:.0f} ms, dropped {dropped}]")
        else:
            f, n, c = r
            print(f"{f:8.2f} Hz  {note_name(n):>4} {c:+6.1f} cents  "
                  f"[{ms:.0f} ms, dropped {dropped}]")
