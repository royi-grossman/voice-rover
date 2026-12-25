# Voice evaluation

Code at commit `b0d2629`. Audio -> Silero VAD -> recogniser (2 CPU threads) -> intent parser, plus the stop keyword spotter. Speech is synthesised by Piper voices other than the robot's. Machine: x86_64, Intel(R) Core(TM) i5-8400 CPU @ 2.80GHz. Set: heldout, mode: full, seed 1. Places taught in the session: loading bay, office, packing area; sign vocabulary: charging station, area A, area B, area C, area D. Every wrong motion intent in a clip counts.

Latency is recognition time after the utterance has closed; without push to talk the VAD first waits 0.6 s of silence before it closes an utterance. The keyword spotter, which reports a STOP, waits for neither.

## whisper base.en

| SNR | Dev intent accuracy | Held-out intent accuracy | STOP recognised | Wrong motion commands | Chatter ignored | Actions on chatter | False stops, chatter | False stops, chatter with stop words |
|---|---|---|---|---|---|---|---|---|
| clean | - | 75.0% (30/40) | 100.0% (11/11) | 0 | 100.0% (8/8) | 0 | 0/8 | 4/6 |
| 10 dB | - | 62.5% (25/40) | 81.8% (9/11) | 1 | 100.0% (8/8) | 0 | 0/8 | 5/6 |
| 5 dB | - | 52.5% (21/40) | 81.8% (9/11) | 1 | 100.0% (8/8) | 0 | 0/8 | 4/6 |
| 0 dB | - | 42.5% (17/40) | 72.7% (8/11) | 1 | 87.5% (7/8) | 1 | 1/8 | 3/6 |
| all | - | 58.1% (93/160) | 84.1% (37/44) | 3 | 96.9% (31/32) | 1 | 1/32 | 16/24 |

Noise-only clips ignored: 100.0% (15/15) (actions: 0). Clips in total: 231. Latency median 1.17 s, p95 2.52 s.
