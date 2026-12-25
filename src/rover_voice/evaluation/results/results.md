# Voice evaluation

Audio -> Silero VAD -> faster-whisper int8 (2 CPU threads, beam 5) -> intent parser. Speech is synthesised by Piper voices other than the robot's. Machine: x86_64, Intel(R) Core(TM) i5-8400 CPU @ 2.80GHz. Mode: full, seed 1.

Latency is compute time from the end of speech to the command; without push to talk the VAD also waits 0.6 s of silence before it closes an utterance.

## base.en, bias: hotwords

| SNR | Intent accuracy, dev phrasings | Intent accuracy, held-out phrasings | Non-command speech ignored | STOP recognised | Wrong motion commands |
|---|---|---|---|---|---|
| clean | 94.7% (36/38) | 82.1% (23/28) | 100.0% (16/16) | 85.7% (6/7) | 0 |
| 20 dB | 92.1% (35/38) | 78.6% (22/28) | 100.0% (16/16) | 85.7% (6/7) | 1 |
| 10 dB | 81.6% (31/38) | 78.6% (22/28) | 100.0% (16/16) | 71.4% (5/7) | 2 |
| 5 dB | 52.6% (20/38) | 53.6% (15/28) | 100.0% (16/16) | 71.4% (5/7) | 4 |
| 0 dB | 47.4% (18/38) | 42.9% (12/28) | 100.0% (16/16) | 28.6% (2/7) | 4 |
| all | 73.7% (140/190) | 67.1% (94/140) | 100.0% (80/80) | 68.6% (24/35) | 11 |

Noise-only clips ignored: 100.0% (15/15). Clips in total: 425. Latency median 1.22 s, p95 1.6 s.
