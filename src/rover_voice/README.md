# rover_voice

Offline voice control for the rover. No cloud service, no keys, no network at run time.

```
/voice/audio_in ──> stop_node: keyword spotter ──> /voice/command (STOP)
/voice/audio_in ──> stt_node: Silero VAD ──> recogniser (sherpa-onnx) ──> /voice/transcript
/voice/transcript, /voice/text_in ──> intent_node ──> /voice/command   (reads /places)
/voice/say ──> tts_node: Piper ──> /voice/audio_out
```

`stop_node` listens for "stop", "halt" and "freeze" in its own process and publishes STOP about
0.4 s after the word, without waiting for the sentence to end. Nothing said before a STOP can move
the robot afterwards: `stt_node` discards every utterance that began before it, including one still
waiting for the recogniser, and `intent_node` ignores a motion command from a transcript that was
already on its way.

A recording ends with a chunk marked `last`. If the stream breaks off without one, `stt_node`
discards the sentence in progress after `idle_timeout` (1 s), so half a sentence is not acted on.
`stop_node` still reports a stop word heard in it.

The recogniser is NVIDIA Parakeet TDT 0.6b v2 (int8), chosen by the `recogniser` parameter of
`stt_node` (`parakeet` or `moonshine`). It needs about 1 GB of RAM and 630 MB of disk.

The logic (`audio`, `vad`, `spotter`, `stt`, `intent`, `stopgate`, `tts`) does not import ROS and is tested on its own;
`nodes/` only moves messages.

## Run

```bash
python3 scripts/download_models.py          # into $ROVER_MODELS_DIR, default /opt/rover/models
ros2 launch rover_voice voice.launch.py
ros2 run rover_voice play_wav command.wav   # a WAV file as microphone input, in real time
ros2 topic pub --once /voice/text_in std_msgs/msg/String "{data: go to area B}"
```

Install `requirements.txt` with pip first. `piper-tts` is GPL-3.0: it is installed separately and is
not part of this MIT-licensed repository. Run the download during the image build so that the robot
needs no internet.

## What it understands

| Command | Examples |
|---|---|
| Go to a place | "go to area B", "take me to the loading bay", "could you head over to area bee please" |
| Go to several places | "go to area A and then area C", "go to areas B, C and D, then home" |
| Patrol until stopped | "patrol areas A, B and D", "patrol" (all known areas) |
| Stop | "stop", "halt", "cancel that", "don't go to area B" |
| Pause, resume | "hold on", "wait a moment", "carry on" |
| Return home | "go back home", "return to base" |
| Charge | "go charge", "charge yourself" |
| Explore | "explore the warehouse", "have a look around" |
| Status, places | "what's your status", "what places do you know" |
| Remember | "remember this spot as the coffee corner" |

Safety rules of the parser:

- STOP wins over everything else in the sentence.
- A negated movement never moves the robot; with no alternative given it counts as STOP.
- Other than STOP, a command counts only if its verb opens a clause, so conversation is ignored.
- The robot sets off only for a name in `vocabulary` (what its signs can say) or in `/places`. Any
  other name gives UNKNOWN with the name in `place`, and the mission says it does not know it.
- Two areas given as alternatives ("area B or area D") give UNKNOWN with that as `place`, and the
  mission asks which one was meant. The recogniser never produces this on its own.
- A list counts only if every name in it is clear. One unknown name, or an "or", gives UNKNOWN for
  the whole sentence, so the robot asks and does not set off on the rest.
- Below the confidence threshold the result is UNKNOWN and the robot asks again.
- UNKNOWN with one known place in the sentence makes the mission ask "Did you mean I should go to
  coffee corner?". Only a clear "yes" within 10 s makes it an order.
  With the voice `en_US-joe`, "go to the coffee corner" was understood in 49 of 82 simulated recordings; the other 33 all
  led to the right question, and a spoken "yes" to the right place. No wrong drives, before or after.
- A place said on its own ("coffee corner") is an order, without a question. The recogniser listens out for the known
  names, so a lone short word can come out as one: with `en_US-joe`, "yes" was heard as "Coffee corner." in 5 of 78
  recordings, and in the hall with a "north corner", "no" as "North corner." in most. So while the robot waits for an answer
  it asks about such a name instead of driving there.

There is no echo cancellation: use push to talk, or the robot may hear itself.

## Results on the held-out set

Run once for this version, after the recogniser and its settings were chosen on the development
set. **The set is no longer fresh:** the previous system had been measured on it before. Nothing was
tuned on its results. Same 231 clips (three voices used nowhere else, clean to 0 dB) and the same
scoring for both:

| | Whisper `base.en` (`b0d2629`) | Parakeet (`13ad042`) |
|---|---|---|
| Intent accuracy, clean / 10 dB / 5 dB / 0 dB | 75.0 / 62.5 / 52.5 / 42.5% | 77.5 / 67.5 / 52.5 / 45.0% |
| Intent accuracy, all | 58.1% | 60.6% |
| STOP recognised, clean / 10 dB / 0 dB | 100 / 81.8 / 72.7% | 100 / 81.8 / 72.7% |
| Wrong motion commands | 3 | 2 |
| False stops on chatter | 1/32 | 1/32 |
| False stops on chatter containing a stop word | 16/24 | 16/24 |
| Latency, median / p95 | 1.17 / 2.52 s | 0.77 / 1.16 s |

The gain in accuracy is small, four sentences in 160. Three quarters right in clean audio is still
far from good, and the STOP figures rest on 11 clips per noise level. Full tables:
[`results`](evaluation/results/results.md), [`before`](evaluation/results/before/results.md); the
development set: [now](evaluation/results/dev/results.md),
[before](evaluation/results/dev/before/results.md).

## Choosing the recogniser

Chosen on the development set alone (455 clips, clean to 0 dB, 2 threads of an i5-8400). "Areas"
is "go to area X" in its several phrasings, clean to 10 dB. All rows come from one comparison run
with the parser of `13ad042`; only the chosen and the previous system have stored result files,
whose latencies are higher because the machine was busier.

| Recogniser | Accuracy | Areas | Wrong motion | Median / p95 | Memory |
|---|---|---|---|---|---|
| faster-whisper `base.en`, previous | 76.4% | 40/45 | 3 | 0.89 / 1.86 s | 0.5 GB |
| **Parakeet TDT 0.6b v2, hotwords 2.5** | 76.4% | 43/45 | 3 | 0.46 / 0.71 s | 1.0 GB |
| Parakeet, greedy, no hotwords | 70.9% | 33/45 | 2 | 0.36 / 0.53 s | 1.0 GB |
| Parakeet TDT 0.6b v3, beam search | 71.5% | | 2 | 0.71 / 1.51 s | 1.0 GB |
| Zipformer GigaSpeech, hotwords | 65.8% | | 1 | 0.13 / 0.20 s | 0.3 GB |
| Moonshine base.en | 61.8% | 26/45 | 1 | 0.10 / 0.16 s | 0.5 GB |
| Parakeet TDT-CTC 110m | 60.9% | | 1 | 0.08 / 0.11 s | 0.4 GB |

Parakeet and Whisper are equal overall. Parakeet was chosen because it gets "go to area X" through
more often, answers in half the time and needs none of the Whisper workarounds (echo filter,
second decoding to compare area letters, rewrites of misheard words). It is worse in clean audio
(92.4% against 95.5%), with one of the eleven voices, and it uses 0.5 GB more memory.

Hotwords matter. The model writes "Area B", and matching is case-sensitive, so both spellings are
listed; with lower-case words only they had no effect. A score of 3.0 gave the same accuracy, 3.5
less, and 5.0 made the model recite the list.

## "Go to area A", again and again

Piper says the same sentence a little differently every time, and some of these came out as "good to area A" or
"Go to area, eh?". The names of the places were hotwords of the recogniser, "go to" was not. It is now, and a letter
that a comma has torn off its area is put back. The commonest order, 8 times per area and voice, by the three voices of
the held-out set, half of it with noise at 10 dB (`evaluation/area_orders.py --set heldout --repeats 8`, simulated speech):

| | Before (`981ee24`) | After |
|---|---|---|
| Understood, clean | 84 of 96 | 95 of 96 |
| Understood, 10 dB | 70 of 96 | 81 of 96 |
| Hardest voice (`en_GB-cori`) | 31 of 64 | 52 of 64 |
| Drives to a wrong place | 3 of 192 | 3 of 192 |

The change was chosen on the eleven development voices (142 to 159 of 176, wrong places 2 and 2), after an order by
`en_GB-cori` had failed in a simulated run. The three wrong places are "area D" heard as "area B" in noise. On the mixed
sentences of the held-out set nothing else changed: 97 to 98 of 160 understood, STOP 37 of 44, wrong drives 2, both before
and after. The development set stayed at 192 of 276.

What did not help, on the development voices: silence added at the end (more noisy orders understood, but 4 to 5
instead of 2 wrong places), a little noise added, a fixed loudness.

## Every place of both halls

"Send a robot to the south gate" was once heard as "the south. 8." three times running. So every name a robot can be
sent to was measured: 7 in the small hall, 10 in the large one, and 20 with two robots, ten of those named by hand
(`fleet_check`). The recogniser listens for the names known there (`evaluation/place_orders.py`, simulated speech, half of it
with noise at 10 dB). The words heard are the same in both columns; only the parser differs.

| Understood | Before (`e7c4431`) | After |
|---|---|---|
| Development voices (11, twice) | 1310 of 1628 | 1468 of 1628 |
| Held-out voices (3, six times) | 1138 of 1332 | 1214 of 1332 |
| ... "send a robot to the south gate" | 22 of 36 | 34 of 36 |
| ... "send a robot to the north gate" | 23 of 36 | 31 of 36 |
| Drives to a wrong place, development / held-out | 14 / 22 | 14 / 23 |

- **"Send the robot to"** was no order at all, only "send a robot to". It was the commonest failure. It now also works with
  one robot.
- **"South. 8."** is the south gate, and "East Inn" the east end, but only where a place of that name is known.
- "Go to the pick-up" is enough when only one known name begins like that.

The rules were chosen on the development voices, except the one for the gate, which came from the failed run. Of the other
commands and the chatter of both sets (595 clips, clean to 0 dB), one changed, from not understood to right. Silence added
before the sentence did not help.

What is left is mostly the first word lost ("Curve home", "though to area C") and letters: "area E" is heard as "area A" 6 times in
36 by the held-out voices, and the robot then drives to A.

## "Pause", tried and left as it is

In a simulated run "pause" was heard as "Because", and the robot paused only after the second try. Two remedies were measured
on simulated speech, clean to 0 dB (`evaluation/pause_words.py`). False pauses are counted in talk that is no order but
contains words like "because", "paws" or "a long pause":

| | "Pause" understood | False pauses in talk |
|---|---|---|
| **As it is**, development voices | 161 of 308 | 0 of 704 |
| A keyword listener like the one for "stop" | 169 of 308 | 151 of 704 |
| ... accepted only at the start of a sentence | 112 of 308 | 11 of 704 |
| "Pause" as a hotword of the recogniser, score 2.5 | 204 of 308 | 1 of 704 |
| ... score 1.5 | 181 of 308 | 0 of 704 |
| **As it is**, held-out voices | 118 of 252 | 0 of 432 |
| ... score 1.5 | 130 of 252 | 0 of 432 |

The listener is quicker (0.4 s after the word, not 1.1 s), but "there was a long pause" would halt the robot. In the
same listener as "stop" it also cost one stop in 308. The weak hotword looked right on the development voices, but on the
held-out ones a "halt" that nothing had caught before became "pause". The rule set beforehand was no additional false
pause, so nothing was changed. If the robot does not react, say it again; "stop" is the dependable word.

## Known limits

- Recognition falls sharply in loud noise, STOP included. Voice is not an emergency stop.
- A stop word in ordinary conversation ("the bus stop") stops the robot. This is deliberate.
- A lone word ("stop", "pause") is sometimes not recognised at all; the spotter covers STOP.
- An area letter is sometimes heard as another one (B for D) in noise, and the robot does not ask.
- "wait" is left to the recogniser: it is too common in conversation to act on early.
- Noise suppression ahead of the recogniser is not used.

## Test and evaluate

```bash
python3 -m pytest src/rover_voice/test
python3 src/rover_voice/scripts/download_models.py --evaluation   # add --all-recognisers to compare
export PYTHONPATH=src/rover_voice
python3 src/rover_voice/evaluation/evaluate.py --quick --commit $(git rev-parse --short HEAD)
python3 src/rover_voice/evaluation/evaluate.py --set heldout --snrs clean 10 5 0 --commit ...
```

The speech is synthetic (Piper voices other than the robot's, with added noise), so treat the
numbers as a regression measure, not as accuracy for real people and microphones. The parser gets
the sign names as vocabulary and three places the user is assumed to have taught (loading bay,
office, packing area). Results with the commit they measured are in
[`evaluation/results`](evaluation/results).

## Models and licences

| Component | Used for | Licence |
|---|---|---|
| [Silero VAD](https://github.com/snakers4/silero-vad) v6.2 | speech detection | MIT |
| [Parakeet TDT 0.6b v2](https://huggingface.co/nvidia/parakeet-tdt-0.6b-v2) by NVIDIA, int8 ONNX from sherpa-onnx | speech to text | **CC BY 4.0**, attribution below |
| [Moonshine](https://github.com/moonshine-ai/moonshine) base.en (optional) | speech to text | MIT |
| [Piper](https://github.com/OHF-Voice/piper1-gpl) (`piper-tts`, includes espeak-ng) | speech synthesis | **GPL-3.0** |
| [sherpa-onnx](https://github.com/k2-fsa/sherpa-onnx) and its `zipformer-gigaspeech-3.3M` keyword model | inference, stop words | Apache-2.0 (model trained on GigaSpeech) |
| Voice `en_US-ljspeech-medium` ([LJ Speech](https://keithito.com/LJ-Speech-Dataset/)) | the robot's voice | public domain |

Attribution for the speech recognition model: "Parakeet TDT 0.6B V2" © NVIDIA Corporation, licensed
under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). Used in the int8-quantised ONNX
form published by the [sherpa-onnx](https://github.com/k2-fsa/sherpa-onnx) project; not otherwise
modified. An image or product that contains the model must keep this notice.

The robot's voice was chosen because its recordings are public domain, so it can appear in a public
video without conditions. `tts_node` imports the GPL-licensed Piper package: distributing an image
that contains it carries the GPL's obligations for Piper.

Voices used only by the evaluation (never shipped in the robot image): `libritts_r` (CC BY 4.0),
`alba` (CC BY 4.0), `cori-medium` (CC BY 4.0), `sam` (Apache-2.0), `bryce` (public domain), `northern_english_male` (CC BY-SA 4.0), `joe` (CC0), `norman`, `kristin` and
`john` (public domain). Licences are as stated in each voice's model card in
[rhasspy/piper-voices](https://huggingface.co/rhasspy/piper-voices).
