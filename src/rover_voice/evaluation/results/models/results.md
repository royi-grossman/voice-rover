# Voice evaluation

Audio -> Silero VAD -> faster-whisper int8 (2 CPU threads, beam 5) -> intent parser. Speech is synthesised by Piper voices other than the robot's. Machine: x86_64, Intel(R) Core(TM) i5-8400 CPU @ 2.80GHz. Mode: full, seed 1.

Latency is compute time from the end of speech to the command; without push to talk the VAD also waits 0.6 s of silence before it closes an utterance.

## Comparison

| Model | Bias | Dev | Held-out | Non-commands ignored | Noise ignored | Wrong motion | Median s | p95 s |
|---|---|---|---|---|---|---|---|---|
| tiny.en | hotwords | 82.9% (63/76) | 71.4% (40/56) | 100.0% (32/32) | 100.0% (15/15) | 1 | 0.7 | 1.0 |
| base.en | hotwords | 88.2% (67/76) | 76.8% (43/56) | 100.0% (32/32) | 100.0% (15/15) | 0 | 1.12 | 1.68 |
| small.en | hotwords | 88.2% (67/76) | 76.8% (43/56) | 100.0% (32/32) | 100.0% (15/15) | 0 | 4.85 | 6.3 |

## tiny.en, bias: hotwords

| SNR | Intent accuracy, dev phrasings | Intent accuracy, held-out phrasings | Non-command speech ignored |
|---|---|---|---|
| clean | 94.7% (36/38) | 78.6% (22/28) | 100.0% (16/16) |
| 10 dB | 71.1% (27/38) | 64.3% (18/28) | 100.0% (16/16) |
| all | 82.9% (63/76) | 71.4% (40/56) | 100.0% (32/32) |

STOP recognised: 71.4% (10/14). Noise-only clips ignored: 100.0% (15/15). Wrong motion commands: 1 of 179 clips. Latency median 0.7 s, p95 1.0 s.

## base.en, bias: hotwords

| SNR | Intent accuracy, dev phrasings | Intent accuracy, held-out phrasings | Non-command speech ignored |
|---|---|---|---|
| clean | 94.7% (36/38) | 82.1% (23/28) | 100.0% (16/16) |
| 10 dB | 81.6% (31/38) | 71.4% (20/28) | 100.0% (16/16) |
| all | 88.2% (67/76) | 76.8% (43/56) | 100.0% (32/32) |

STOP recognised: 71.4% (10/14). Noise-only clips ignored: 100.0% (15/15). Wrong motion commands: 0 of 179 clips. Latency median 1.12 s, p95 1.68 s.

## small.en, bias: hotwords

| SNR | Intent accuracy, dev phrasings | Intent accuracy, held-out phrasings | Non-command speech ignored |
|---|---|---|---|
| clean | 92.1% (35/38) | 78.6% (22/28) | 100.0% (16/16) |
| 10 dB | 84.2% (32/38) | 75.0% (21/28) | 100.0% (16/16) |
| all | 88.2% (67/76) | 76.8% (43/56) | 100.0% (32/32) |

STOP recognised: 64.3% (9/14). Noise-only clips ignored: 100.0% (15/15). Wrong motion commands: 0 of 179 clips. Latency median 4.85 s, p95 6.3 s.
