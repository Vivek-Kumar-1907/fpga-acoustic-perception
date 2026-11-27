import queue
import numpy as np
import sounddevice as sd

def fft(x):
    n = x.size
    if(n == 1):
        return x
    y_e = fft(x[::2])
    y_o = fft(x[1::2])
    y = [0]*n
    w = complex(np.cos(2*np.pi/n), np.sin(2*np.pi/n))
    nby2 = int(n/2)
    for i in range(nby2):
        y[i] = y_e[i] + np.power(w,i)*y_o[i]
        y[i+nby2] = y_e[i] - np.power(w,i)*y_o[i]
    return np.array(y)

def max_freq(y):
    bin_size = fs/N
    mag = np.log(np.abs(y))
    j = np.argmax(mag)
    if j > N/2:
        j = N - j
    n = y.size
    if(j == 0):
        prev = 0
        nxt = mag[1]
    elif(j == n-1):
        nxt = 0
        prev = mag[n-2]
    else:
        nxt = mag[j+1]
        prev = mag[j-1]
    freq = bin_size*(j-0.5) + bin_size*((mag[j]-prev)/(2*mag[j] - nxt - prev))
    return freq, 1200*np.log2(freq/(bin_size*j))

fs = 48000
N = 4096
t = np.arange(N) / fs

x = (
    1.0 * np.sin(2 * np.pi * (38 * fs / N) * t)
    + 0.4 * np.sin(2 * np.pi * (22 * fs / N) * t)
    + 0.2 * np.sin(2 * np.pi * (65 * fs / N) * t)
)

def mic_stream(chunk_size=4096, samplerate=48000, channels=1, device=None):
    """Yields np.float32 arrays of shape (chunk_size,) continuously."""
    q = queue.Queue()

    def callback(indata, frames, time, status):
        if status:
            print(status)  # e.g. input overflow
        q.put(indata[:, 0].copy())  # copy! indata is reused by PortAudio

    with sd.InputStream(
        samplerate=samplerate,
        channels=channels,
        dtype="float32",
        blocksize=chunk_size,
        device=device,
        callback=callback,
    ):
        while True:
            yield q.get()

if __name__ == "__main__":
    for chunk in mic_stream():
        y = fft(chunk)
        max_f, error = max_freq(y)
        print(f'{max_f:.2f}, {error:.2f}')
