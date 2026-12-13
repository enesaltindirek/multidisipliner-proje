"""Bench tests for the Team 25 bass reverb pedal.

Set-up: interface output -> pedal input, pedal output -> interface input (Windows, WASAPI, 48 kHz).
Results are written to analysis/results/<name>.* and appended to analysis/results/log.txt.

  python bench_tests.py ir      NAME        impulse response, octave-band T20/T30 (Mix 100 %)
  python bench_tests.py dry     NAME        level at 31-520 Hz; run once as "reference" with a cable
  python bench_tests.py thd     NAME        THD+N of a 100 Hz sine
  python bench_tests.py foot    NAME        41 Hz tone while the footswitch is pressed
  python bench_tests.py latency NAME        round trip of 20 clicks
  python bench_tests.py zin     NAME        input impedance, series-resistor method
  python bench_tests.py analyse FILE.wav    re-analyse a saved impulse response
"""
import argparse, csv, os, sys, time, wave
import numpy as np
from scipy.signal import butter, sosfilt, sosfiltfilt, fftconvolve, iirnotch, filtfilt

FS = 48000
LEVEL = -12                                   # dBFS
BANDS = [63, 125, 250, 500, 1000, 2000]
FREQS = [31, 41, 55, 98, 520]
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'results')


# Cihazlar
def devices():
    import sounddevice as sd
    apis = sd.query_hostapis()
    api = next((i for i, a in enumerate(apis) if a['name'] == 'Windows WASAPI'), sd.default.hostapi)
    def pick(kind):
        ids = [i for i, d in enumerate(sd.query_devices()) if d['hostapi'] == api and d['max_%s_channels' % kind] > 0]
        named = [i for i in ids if 'toneport' in sd.query_devices(i)['name'].lower()]
        return named[0] if named else apis[api]['default_%s_device' % kind]
    return pick('input'), pick('output')


# Oynatma
def playrec(x, extra=0.0):
    import sounddevice as sd
    i, o = devices()
    x = np.concatenate([x, np.zeros(int(extra * FS))]).astype(np.float32)
    n = min(2, sd.query_devices(o)['max_output_channels'])
    y = sd.playrec(np.repeat(x[:, None], n, axis=1), FS, device=(i, o), channels=1, dtype='float32', latency='high')
    sd.wait()
    return y[:, 0].astype(float)


# Yardımcılar
def path(name):
    os.makedirs(OUT, exist_ok=True)
    return os.path.join(OUT, name)

def log(line):
    with open(path('log.txt'), 'a', encoding='utf-8') as f:
        f.write(time.strftime('%Y-%m-%d %H:%M  ') + line + '\n')
    print(line)

def db(x):
    return 20 * np.log10(np.maximum(x, 1e-12))

def tone(f, secs, level=LEVEL):
    t = np.arange(int(secs * FS)) / FS
    return 10 ** (level / 20) * np.sin(2 * np.pi * f * t) * np.minimum(1, np.minimum(t, t[-1] - t) / 0.05)

def level_at(y, f, a, b):
    seg = y[a:b] * np.hanning(b - a)
    X = np.abs(np.fft.rfft(seg)) / (np.sum(np.hanning(b - a)) / 2)
    k = int(round(f * (b - a) / FS))
    return np.sqrt(np.sum(X[k - 2:k + 3] ** 2) / 1.5) / np.sqrt(2)

def save_wav(name, y):
    with wave.open(path(name), 'wb') as w:
        w.setnchannels(1); w.setsampwidth(2); w.setframerate(FS)
        w.writeframes((np.clip(y, -1, 1) * 32767).astype('<i2').tobytes())

def load_wav(file):
    with wave.open(file, 'rb') as w:
        sw, ch, raw = w.getsampwidth(), w.getnchannels(), w.readframes(w.getnframes())
    if sw == 3:
        b = np.frombuffer(raw, np.uint8).reshape(-1, 3).astype(np.int32)
        v = b[:, 0] | (b[:, 1] << 8) | (b[:, 2] << 16)
        v = np.where(v >= 2 ** 23, v - 2 ** 24, v) / 2 ** 23
    else:
        v = np.frombuffer(raw, '<i%d' % sw) / 2 ** (8 * sw - 1)
    return v.reshape(-1, ch)[:, 0]


# Sönüm
def decay(h, tail=15.0):
    for k in range(1, 21):                               # uğultu
        b, a = iirnotch(50.0 * k, 35, FS); h = filtfilt(b, a, h)
    end = min(len(h), int(tail * FS)); res, curves = {}, {}
    for fc in BANDS:
        e = sosfiltfilt(butter(3, [fc / 2 ** .5, fc * 2 ** .5], 'bandpass', fs=FS, output='sos'), h) ** 2
        noise = np.mean(e[end - 3 * FS:end - FS // 2])
        s = np.convolve(e, np.ones(FS // 20) / (FS // 20), 'same'); p = int(np.argmax(s))
        above = np.where(s[p:end] > 1.5 * noise)[0]
        x = np.maximum(e[p:p + (above[-1] if len(above) else end - p)] - noise, 0)
        L = 10 * np.log10(np.cumsum(x[::-1])[::-1] / np.sum(x) + 1e-30); t = np.arange(len(L)) / FS
        def fit(lo):
            i, j = np.argmax(L <= -5), np.argmax(L <= lo)
            return -60 / np.polyfit(t[i:j], L[i:j], 1)[0] if j > i else float('nan')
        res[fc] = (fit(-25), fit(-35)); curves[fc] = (t, L)
    return res, curves

def report_ir(h, name):
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    res, curves = decay(h)
    with open(path(name + '.csv'), 'w', newline='') as f:
        w = csv.writer(f); w.writerow(['band_Hz', 'T20_s', 'T30_s'])
        for fc in BANDS: w.writerow([fc, '%.2f' % res[fc][0], '%.2f' % res[fc][1]])
    fig, ax = plt.subplots(figsize=(7, 4))
    for fc in BANDS: ax.plot(*curves[fc], label='%d Hz' % fc)
    ax.set(ylim=(-60, 2), xlabel='Time (s)', ylabel='Energy decay (dB)', title=name); ax.grid(alpha=.3); ax.legend(fontsize=8)
    fig.tight_layout(); fig.savefig(path(name + '.png'), dpi=150); plt.close(fig)
    log('%s  T20/T30: ' % name + '  '.join('%d Hz %.2f/%.2f s' % (fc, *res[fc]) for fc in BANDS))


# Testler
def ir(name):
    T = 10.0; t = np.arange(int(T * FS)) / FS; L = T / np.log(1000)
    x = np.sin(2 * np.pi * 20 * L * (np.exp(t / L) - 1)) * 10 ** (LEVEL / 20)
    x[:960] *= np.linspace(0, 1, 960); x[-960:] *= np.linspace(1, 0, 960)
    inv = x[::-1] * np.exp(-t / L)
    h = fftconvolve(playrec(x, 15.0), inv)[len(x) - 1:][:16 * FS]
    h /= np.max(np.abs(h))
    save_wav(name + '.wav', 0.9 * h); report_ir(h, name)

def analyse(file):
    report_ir(load_wav(file), os.path.splitext(os.path.basename(file))[0])

def dry(name):
    x = np.concatenate([tone(f, 2.0) for f in FREQS]); y = playrec(x, 1.0)
    lag = int(np.argmax(np.abs(np.correlate(y[:FS // 2], x[:int(0.4 * FS)], 'valid'))))
    lv = [db(level_at(y, f, lag + int((2 * i + 0.5) * FS), lag + int((2 * i + 1.5) * FS))) for i, f in enumerate(FREQS)]
    with open(path(name + '.csv'), 'w', newline='') as f:
        w = csv.writer(f); w.writerow(['freq_Hz', 'level_dBFS']); w.writerows([[fr, '%.2f' % l] for fr, l in zip(FREQS, lv)])
    line = '%s  levels: ' % name + '  '.join('%d Hz %.2f dB' % (f, l) for f, l in zip(FREQS, lv))
    ref = path('reference.csv')
    if name != 'reference' and os.path.exists(ref):
        r = [float(row[1]) for row in list(csv.reader(open(ref)))[1:]]
        d = [a - b for a, b in zip(lv, r)]
        line += '  | re reference: ' + ' '.join('%+.2f' % v for v in d) + '  spread %.2f dB' % (max(d) - min(d))
    log(line)

def thd(name):
    y = playrec(tone(100.0, 4.0), 0.5)[int(1.5 * FS):int(3.5 * FS)]
    X = np.abs(np.fft.rfft(y * np.blackman(len(y)))) ** 2; f = np.fft.rfftfreq(len(y), 1 / FS)
    fund = np.sum(X[(f > 94) & (f < 106)]); total = np.sum(X[(f >= 20) & (f <= 20000)])
    log('%s  THD+N at 100 Hz: %.4f %%' % (name, 100 * np.sqrt(max(total - fund, 0) / fund)))

def foot(name, secs=45):
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    from scipy.signal import spectrogram
    print('41 Hz tone for %d s: press the footswitch repeatedly.' % secs)
    y = playrec(tone(41.0, secs), 0.5); save_wav(name + '.wav', y)
    f, t, S = spectrogram(y, FS, nperseg=2048, noverlap=1536)
    fig, ax = plt.subplots(figsize=(9, 4))
    ax.pcolormesh(t, f, 10 * np.log10(S + 1e-20), shading='auto', cmap='magma', vmin=-150, vmax=-40)
    ax.set(ylim=(0, 8000), xlabel='Time (s)', ylabel='Frequency (Hz)', title=name)
    fig.tight_layout(); fig.savefig(path(name + '.png'), dpi=150); plt.close(fig)
    hp = sosfilt(butter(4, 2000, 'highpass', fs=FS, output='sos'), y); n = FS // 200
    e = db(np.sqrt(np.mean(hp[:len(hp) // n * n].reshape(-1, n) ** 2, axis=1))); floor = np.median(e)
    hits = np.where(e > floor + 10)[0]
    log('%s  high-band events > floor + 10 dB: %d (floor %.1f dBFS)' % (name, 0 if len(hits) == 0 else 1 + int(np.sum(np.diff(hits) > 20)), floor))

def latency(name, clicks=20, gap=0.5):
    click = 0.5 * np.hanning(97)
    x = np.zeros(int((clicks + 2) * gap * FS))
    starts = [int(k * gap * FS) for k in range(1, clicks + 1)]
    for s in starts: x[s:s + len(click)] = click
    y = playrec(x)
    d = [np.argmax(np.correlate(np.abs(y[s:s + int(0.3 * FS)]), click, 'valid')) / FS * 1000 for s in starts]
    log('%s  round trip: median %.1f ms (min %.1f, max %.1f, %d clicks)' % (name, np.median(d), min(d), max(d), len(d)))

def zin(name, r=1e6):
    x = tone(100.0, 3.0)
    input('Interface output directly to the pedal input (Mix 0). Enter.')
    v1 = level_at(playrec(x, 0.3), 100, FS, int(2.5 * FS))
    input('Now %.0f ohm in series with the pedal input. Enter.' % r)
    v2 = level_at(playrec(x, 0.3), 100, FS, int(2.5 * FS))
    log('%s  Zin = %.0f kohm (V1 %.2f, V2 %.2f dBFS, R %.0f ohm)' % (name, r * v2 / (v1 - v2) / 1e3, db(v1), db(v2), r))


# Ana
if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('test', choices=['ir', 'dry', 'thd', 'foot', 'latency', 'zin', 'analyse'])
    p.add_argument('name')
    a = p.parse_args()
    {'ir': ir, 'dry': dry, 'thd': thd, 'foot': foot, 'latency': latency, 'zin': zin, 'analyse': analyse}[a.test](a.name)
