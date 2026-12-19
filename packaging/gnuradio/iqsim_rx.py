"""GNU Radio receivers for iqsim streams (prompt 19, docs/quickstart.md).

strict   reads the strict framed stream through the supplied adapter:
             sim bridge gnuradio <SIM ENDPOINT> --consumer gnuradio --push <ADDRESS> --tags
         with a ZMQ PULL Source (pass tags on). Every sample arrives in order, or the
         simulator's run fails. The guarantee ends at the bridge's PUSH queue (see
         docs/transport.md).
preview  reads a `zmq_preview` sink with a stock ZMQ SUB Source. Best effort: samples
         can be lost at start-up or when a queue overflows, and there are no tags.

Headless (default): counts samples, prints the first block's rx_time/rx_rate/rx_freq
tags and the strongest tone in the first 64 Ki samples, and ends after --samples
samples or --idle seconds without data once data has started. The last line on
stdout is a JSON summary. With --gui it shows a Qt frequency display instead and
runs until the window closes.

    python3 iqsim_rx.py strict tcp://127.0.0.1:5600
    python3 iqsim_rx.py preview tcp://127.0.0.1:5601 --rate 2e6
    python3 iqsim_rx.py strict tcp://127.0.0.1:5600 --gui --center 1090e6

The same blocks in GNU Radio Companion: ZMQ PULL Source (or ZMQ SUB Source), item
type "short" with vector length 2 for ci16_le streams ("complex", length 1, for
cf32_le), the address above, "pass tags" on for the bridge only; then IShort To
Complex (vector input on, scale 32768) for ci16. Requires GNU Radio 3.10 with
gr-zeromq. Not executable on purpose: run it with python3.
"""

import argparse
import json
import sys
import time

import numpy as np
import pmt
from gnuradio import blocks, gr, zeromq

SPECTRUM_SAMPLES = 1 << 16


class Counter(gr.sync_block):
    """Counts complex samples, keeps tags and the first SPECTRUM_SAMPLES samples."""

    def __init__(self):
        gr.sync_block.__init__(self, name="iqsim_counter", in_sig=[np.complex64], out_sig=None)
        self.count = 0
        self.first_time = None
        self.last_time = None
        self.tags = []
        self.head = []
        self.head_len = 0

    def work(self, input_items, output_items):
        x = input_items[0]
        n = len(x)
        if n:
            now = time.time()
            self.first_time = self.first_time or now
            self.last_time = now
        for t in self.get_tags_in_window(0, 0, n):
            self.tags.append([t.offset, pmt.symbol_to_string(t.key), to_python(t.value)])
        if self.head_len < SPECTRUM_SAMPLES and n:
            take = x[: SPECTRUM_SAMPLES - self.head_len].copy()
            self.head.append(take)
            self.head_len += len(take)
        self.count += n
        return n


def to_python(value):
    if pmt.is_tuple(value):
        return [to_python(pmt.tuple_ref(value, i)) for i in range(pmt.length(value))]
    return pmt.to_python(value)


def peak_offset_hz(head, rate):
    """Frequency of the strongest FFT bin, Hz from the centre."""
    if not head or not rate:
        return None
    x = np.concatenate(head)
    n = 1 << int(np.floor(np.log2(len(x)))) if len(x) else 0
    if n < 64:
        return None
    spectrum = np.abs(np.fft.fftshift(np.fft.fft(x[:n] * np.blackman(n))))
    return (int(np.argmax(spectrum)) - n // 2) * rate / n


def build(args):
    tb = gr.top_block()
    ci16 = args.datatype == "ci16"
    itemsize, vlen = (gr.sizeof_short, 2) if ci16 else (gr.sizeof_gr_complex, 1)
    if args.mode == "strict":
        source = zeromq.pull_source(itemsize, vlen, args.address, 100, True, -1)
    else:
        source = zeromq.sub_source(itemsize, vlen, args.address, 100, False, -1)
    head = source
    if ci16:
        convert = blocks.interleaved_short_to_complex(True, False, 32768.0)
        tb.connect(source, convert)
        head = convert
    return tb, head


def run_headless(args):
    tb, head = build(args)
    counter = Counter()
    tb.connect(head, counter)
    tb.start()
    started = time.time()
    try:
        while True:
            time.sleep(0.05)
            now = time.time()
            if args.samples and counter.count >= args.samples:
                break
            if counter.last_time is None:
                if now - started > args.timeout:
                    print(f"no data within {args.timeout} s", file=sys.stderr)
                    break
            elif now - counter.last_time > args.idle:
                break
    except KeyboardInterrupt:
        pass
    tb.stop()
    tb.wait()
    rate = args.rate
    for _, key, value in counter.tags:
        print(f"tag {key} = {value}")
        if key == "rx_rate" and not rate:
            rate = float(value)
    peak = peak_offset_hz(counter.head, rate)
    if peak is not None:
        print(f"strongest tone {peak / 1e3:+.3f} kHz from the centre")
    seconds = (counter.last_time - counter.first_time) if counter.first_time else 0.0
    print(f"{args.mode}: {counter.count} samples in {seconds:.2f} s")
    print(json.dumps({
        "mode": args.mode,
        "samples": counter.count,
        "tags": counter.tags,
        "peak_offset_hz": peak,
    }))
    return 0 if counter.count else 1


def run_gui(args):
    from PyQt5 import Qt
    from gnuradio import qtgui
    from gnuradio.fft import window
    import sip

    app = Qt.QApplication(sys.argv)
    tb, head = build(args)
    rate = args.rate or 2e6
    sink = qtgui.freq_sink_c(2048, window.WIN_BLACKMAN_hARRIS, args.center, rate,
                             f"iqsim {args.mode} {args.address}", 1, None)
    tb.connect(head, sink)
    widget = sip.wrapinstance(sink.qwidget(), Qt.QWidget)
    widget.show()
    tb.start()
    app.exec_()
    tb.stop()
    tb.wait()
    return 0


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("mode", choices=["strict", "preview"])
    p.add_argument("address", help="ZMQ address, e.g. tcp://127.0.0.1:5600")
    p.add_argument("--datatype", choices=["ci16", "cf32"], default="ci16")
    p.add_argument("--samples", type=int, default=0, help="stop after this many samples")
    p.add_argument("--idle", type=float, default=5.0, help="stop after this long without data")
    p.add_argument("--timeout", type=float, default=120.0, help="give up if no data starts")
    p.add_argument("--rate", type=float, default=0.0,
                   help="sample rate, S/s (strict streams carry it in rx_rate)")
    p.add_argument("--center", type=float, default=0.0, help="centre frequency for --gui, Hz")
    p.add_argument("--gui", action="store_true", help="show a Qt frequency display")
    args = p.parse_args()
    return run_gui(args) if args.gui else run_headless(args)


if __name__ == "__main__":
    sys.exit(main())
