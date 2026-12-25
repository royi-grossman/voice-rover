# Voice evaluation

Audio -> Silero VAD -> faster-whisper int8 (2 CPU threads, beam 5) -> intent parser, plus the stop keyword spotter. Speech is synthesised by Piper voices other than the robot's. Machine: x86_64, Intel(R) Core(TM) i5-8400 CPU @ 2.80GHz. Set: heldout, mode: full, seed 1.

Latency is compute time from the end of speech to the command; without push to talk the VAD also waits 0.6 s of silence before it closes an utterance. The keyword spotter, which reports a STOP, waits for neither.

## base.en, bias: hotwords

| SNR | Dev intent accuracy | Held-out intent accuracy | STOP recognised | Wrong motion commands | Chatter ignored | False stops, chatter | False stops, chatter with stop words |
|---|---|---|---|---|---|---|---|
| clean | - | 75.0% (30/40) | 100.0% (11/11) | 0 | 100.0% (8/8) | 0/8 | 4/6 |
| 10 dB | - | 62.5% (25/40) | 81.8% (9/11) | 1 | 100.0% (8/8) | 0/8 | 5/6 |
| 5 dB | - | 52.5% (21/40) | 81.8% (9/11) | 1 | 100.0% (8/8) | 0/8 | 4/6 |
| 0 dB | - | 42.5% (17/40) | 72.7% (8/11) | 1 | 87.5% (7/8) | 1/8 | 3/6 |
| all | - | 58.1% (93/160) | 84.1% (37/44) | 3 | 96.9% (31/32) | 1/32 | 16/24 |

Noise-only clips ignored: 100.0% (15/15). Clips in total: 231. Latency median 1.34 s, p95 2.77 s.
