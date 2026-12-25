# Voice evaluation

Audio -> Silero VAD -> faster-whisper int8 (2 CPU threads, beam 5) -> intent parser. Speech is synthesised by Piper voices other than the robot's. Machine: x86_64, Intel(R) Core(TM) i5-8400 CPU @ 2.80GHz. Mode: full, seed 1.

Latency is compute time from the end of speech to the command; without push to talk the VAD also waits 0.6 s of silence before it closes an utterance.

## Comparison

| Model | Bias | Dev | Held-out | Non-commands ignored | Noise ignored | Wrong motion | Median s | p95 s |
|---|---|---|---|---|---|---|---|---|
| base.en | prompt | 89.5% (68/76) | 78.6% (44/56) | 100.0% (32/32) | 100.0% (15/15) | 0 | 0.9 | 1.65 |
| base.en | none | 84.2% (64/76) | 78.6% (44/56) | 100.0% (32/32) | 100.0% (15/15) | 1 | 1.1 | 1.46 |

## base.en, bias: prompt

| SNR | Intent accuracy, dev phrasings | Intent accuracy, held-out phrasings | Non-command speech ignored | STOP recognised | Wrong motion commands |
|---|---|---|---|---|---|
| clean | 92.1% (35/38) | 82.1% (23/28) | 100.0% (16/16) | 71.4% (5/7) | 0 |
| 10 dB | 86.8% (33/38) | 75.0% (21/28) | 100.0% (16/16) | 71.4% (5/7) | 0 |
| all | 89.5% (68/76) | 78.6% (44/56) | 100.0% (32/32) | 71.4% (10/14) | 0 |

Noise-only clips ignored: 100.0% (15/15). Clips in total: 179. Latency median 0.9 s, p95 1.65 s.

## base.en, bias: none

| SNR | Intent accuracy, dev phrasings | Intent accuracy, held-out phrasings | Non-command speech ignored | STOP recognised | Wrong motion commands |
|---|---|---|---|---|---|
| clean | 86.8% (33/38) | 82.1% (23/28) | 100.0% (16/16) | 71.4% (5/7) | 1 |
| 10 dB | 81.6% (31/38) | 75.0% (21/28) | 100.0% (16/16) | 57.1% (4/7) | 0 |
| all | 84.2% (64/76) | 78.6% (44/56) | 100.0% (32/32) | 64.3% (9/14) | 1 |

Noise-only clips ignored: 100.0% (15/15). Clips in total: 179. Latency median 1.1 s, p95 1.46 s.
