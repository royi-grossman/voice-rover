# rover_voice

Offline voice control for the rover. No cloud service, no keys, no network at run time.

```
/voice/audio_in ──> stop_node: keyword spotter ──> /voice/command (STOP)
/voice/audio_in ──> stt_node: Silero VAD ──> faster-whisper (int8) ──> /voice/transcript
/voice/transcript, /voice/text_in ──> intent_node ──> /voice/command   (reads /places)
/voice/say ──> tts_node: Piper ──> /voice/audio_out
```

`stop_node` listens for "stop", "halt" and "freeze" in its own process and publishes STOP about
0.4 s after the word, without waiting for the sentence to end. `intent_node` drops the STOP that
Whisper reports for the same words a moment later.

The logic (`audio`, `vad`, `spotter`, `stt`, `intent`, `tts`) does not import ROS and is tested on its own;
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
| Stop | "stop", "halt", "cancel that", "don't go to area B" |
| Pause, resume | "hold on", "wait a moment", "carry on" |
| Return home | "go back home", "return to base" |
| Explore | "explore the warehouse", "have a look around" |
| Status, places | "what's your status", "what places do you know" |
| Remember | "remember this spot as the coffee corner" |

Safety rules of the parser:

- STOP wins over everything else in the sentence.
- A negated movement never moves the robot; with no alternative given it counts as STOP.
- Other than STOP, a command counts only if its verb opens a clause, so conversation is ignored.
- The robot sets off only for a name in `vocabulary` (what its signs can say) or in `/places`. Any
  other name gives UNKNOWN with the name in `place`, and the mission says it does not know it.
- If the decoder scores two area letters almost equally, the result is UNKNOWN with
  `place: area B or area D`, and the mission asks which one was meant.
- Below the confidence threshold the result is UNKNOWN and the robot asks again.

There is no echo cancellation: use push to talk, or the robot may hear itself.

## Results on the held-out set

Same 231 clips (new phrasings, three voices used nowhere else, clean to 0 dB) through the previous
version ([`before`](evaluation/results/before/results.md)) and this one
([full table](evaluation/results/results.md)):

| | Before | Now |
|---|---|---|
| Intent accuracy, clean / 10 dB / 0 dB | 62.5 / 55.0 / 30.0% | 75.0 / 62.5 / 42.5% |
| STOP recognised, clean / 10 dB / 0 dB | 90.9 / 81.8 / 45.5% | 100 / 81.8 / 72.7% |
| Wrong motion commands | 16 | 3 |
| False stops on chatter | 0/32 | 1/32 |
| False stops on chatter containing a stop word | 10/24 | 16/24 |

The STOP figures rest on 11 clips per noise level. A command naming a lettered area is decoded a
second time, which raises the 95th percentile latency from 1.3 s to 2.8 s on 1.5 CPUs.

## Choosing the speech model

All 82 sentences, clean and at 10 dB, int8 on 2 threads of an i5-8400
([full table](evaluation/results/models/results.md), [bias comparison](evaluation/results/bias/results.md)):

| Model | Dev | Held-out | Wrong motion commands | Median latency |
|---|---|---|---|---|
| tiny.en | 82.9% | 71.4% | 1 | 0.70 s |
| **base.en** (default) | 88.2% | 76.8% | 0 | 1.12 s |
| small.en | 88.2% | 76.8% | 0 | 4.85 s |

The vocabulary is passed as hotwords. An initial prompt scores the same within one or two clips; no
bias at all is worse. Because bias can make Whisper recite the list on noise, a segment naming three
or more vocabulary entries is discarded.

## Known limits

- Recognition falls sharply in loud noise, STOP included. Voice is not an emergency stop.
- A stop word in ordinary conversation ("the bus stop") stops the robot. This is deliberate.
- "wait" is left to Whisper: it is too common in conversation to act on early.
- Noise suppression ahead of Whisper is not used.

## Test and evaluate

```bash
python3 -m pytest src/rover_voice/test
python3 src/rover_voice/scripts/download_models.py --evaluation   # add --all-whisper to compare
PYTHONPATH=src/rover_voice python3 src/rover_voice/evaluation/evaluate.py --quick
PYTHONPATH=src/rover_voice python3 src/rover_voice/evaluation/evaluate.py --set heldout --snrs clean 10 5 0
```

Results of the last full run are in [`evaluation/results`](evaluation/results/results.md). The speech
is synthetic (Piper voices other than the robot's, with added noise), so treat the numbers as a
regression measure, not as accuracy for real people and microphones. The held-out set
(`heldout.yaml`, its own voices) was written before the second round of changes and run once, but by
the same author who then made them, so it is not blind. `results` compares the current version with
the previous one (`before`) on identical audio. The model and bias tables below are from the first
round.

## Models and licences

| Component | Used for | Licence |
|---|---|---|
| [Silero VAD](https://github.com/snakers4/silero-vad) v6.2 | speech detection | MIT |
| [Whisper](https://github.com/openai/whisper) `base.en`, converted by Systran | speech to text | MIT |
| [faster-whisper](https://github.com/SYSTRAN/faster-whisper), CTranslate2 | inference | MIT |
| [Piper](https://github.com/OHF-Voice/piper1-gpl) (`piper-tts`, includes espeak-ng) | speech synthesis | **GPL-3.0** |
| [sherpa-onnx](https://github.com/k2-fsa/sherpa-onnx) and its `zipformer-gigaspeech-3.3M` keyword model | stop words | Apache-2.0 (model trained on GigaSpeech) |
| Voice `en_US-ljspeech-medium` ([LJ Speech](https://keithito.com/LJ-Speech-Dataset/)) | the robot's voice | public domain |

The robot's voice was chosen because its recordings are public domain, so it can appear in a public
video without conditions. `tts_node` imports the GPL-licensed Piper package: distributing an image
that contains it carries the GPL's obligations for Piper.

Voices used only by the evaluation (never shipped in the robot image): `libritts_r` (CC BY 4.0),
`alba` (CC BY 4.0), `cori-medium` (CC BY 4.0), `sam` (Apache-2.0), `bryce` (public domain), `northern_english_male` (CC BY-SA 4.0), `joe` (CC0), `norman`, `kristin` and
`john` (public domain). Licences are as stated in each voice's model card in
[rhasspy/piper-voices](https://huggingface.co/rhasspy/piper-voices).
