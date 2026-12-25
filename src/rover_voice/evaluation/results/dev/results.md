# Voice evaluation

Code at commit `13ad042`. Audio -> Silero VAD -> recogniser (2 CPU threads) -> intent parser, plus the stop keyword spotter. Speech is synthesised by Piper voices other than the robot's. Machine: x86_64, Intel(R) Core(TM) i5-8400 CPU @ 2.80GHz. Set: dev, mode: full, seed 1. Places taught in the session: loading bay, office, packing area; sign vocabulary: charging station, area A, area B, area C, area D. Every wrong motion intent in a clip counts.

Latency is recognition time after the utterance has closed; without push to talk the VAD first waits 0.6 s of silence before it closes an utterance. The keyword spotter, which reports a STOP, waits for neither.

## parakeet, hotword score 2.5

| SNR | Dev intent accuracy | Held-out intent accuracy | STOP recognised | Wrong motion commands | Chatter ignored | Actions on chatter | False stops, chatter | False stops, chatter with stop words |
|---|---|---|---|---|---|---|---|---|
| clean | 92.4% (61/66) | - | 71.4% (5/7) | 0 | 100.0% (16/16) | 0 | 0/16 | 4/6 |
| 20 dB | 89.4% (59/66) | - | 71.4% (5/7) | 0 | 100.0% (16/16) | 0 | 0/16 | 4/6 |
| 10 dB | 84.8% (56/66) | - | 85.7% (6/7) | 1 | 100.0% (16/16) | 0 | 0/16 | 4/6 |
| 5 dB | 65.2% (43/66) | - | 71.4% (5/7) | 2 | 100.0% (16/16) | 0 | 0/16 | 4/6 |
| 0 dB | 50.0% (33/66) | - | 42.9% (3/7) | 0 | 100.0% (16/16) | 0 | 0/16 | 4/6 |
| all | 76.4% (252/330) | - | 68.6% (24/35) | 3 | 100.0% (80/80) | 0 | 0/80 | 20/30 |

Noise-only clips ignored: 100.0% (15/15) (actions: 0). Clips in total: 455. Latency median 0.66 s, p95 1.09 s.
