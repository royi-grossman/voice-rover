# Voice evaluation

Audio -> Silero VAD -> faster-whisper int8 (2 CPU threads, beam 5) -> intent parser, plus the stop keyword spotter. Speech is synthesised by Piper voices other than the robot's. Machine: x86_64, Intel(R) Core(TM) i5-8400 CPU @ 2.80GHz. Set: heldout, mode: full, seed 1.

Latency is compute time from the end of speech to the command; without push to talk the VAD also waits 0.6 s of silence before it closes an utterance. The keyword spotter, which reports a STOP, waits for neither.

## base.en, bias: hotwords

| SNR | Dev intent accuracy | Held-out intent accuracy | STOP recognised | Wrong motion commands | Chatter ignored | False stops, chatter | False stops, chatter with stop words |
|---|---|---|---|---|---|---|---|
| clean | - | 62.5% (25/40) | 90.9% (10/11) | 3 | 100.0% (8/8) | 0/8 | 3/6 |
| 10 dB | - | 55.0% (22/40) | 81.8% (9/11) | 4 | 100.0% (8/8) | 0/8 | 3/6 |
| 5 dB | - | 35.0% (14/40) | 45.5% (5/11) | 6 | 100.0% (8/8) | 0/8 | 2/6 |
| 0 dB | - | 30.0% (12/40) | 45.5% (5/11) | 3 | 100.0% (8/8) | 0/8 | 2/6 |
| all | - | 45.6% (73/160) | 65.9% (29/44) | 16 | 100.0% (32/32) | 0/32 | 10/24 |

Noise-only clips ignored: 100.0% (15/15). Clips in total: 231. Latency median 1.14 s, p95 1.3 s.
