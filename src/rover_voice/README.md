# rover_voice

Offline voice control for the rover. No cloud service, no keys, no network at run time.

```
/voice/audio_in ──> stt_node: Silero VAD ──> faster-whisper (int8) ──> /voice/transcript
/voice/transcript, /voice/text_in ──> intent_node ──> /voice/command   (reads /places)
/voice/say ──> tts_node: Piper ──> /voice/audio_out
```

The logic (`audio`, `vad`, `stt`, `intent`, `tts`) does not import ROS and is tested on its own;
`nodes/` only moves messages.

## Run

```bash
python3 scripts/download_models.py          # into $ROVER_MODELS_DIR, default /opt/rover/models
ros2 launch rover_voice voice.launch.py
ros2 run rover_voice play_wav command.wav   # a WAV file as microphone input, in real time
ros2 topic pub --once /voice/text_in std_msgs/msg/String "{data: go to area B}"
```

Install `requirements.txt` with pip first. Run the download during the image build so that the robot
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
- A destination not seen yet is kept by name, so the mission node can go looking for it.
- Below the confidence threshold the result is UNKNOWN and the robot asks again.

There is no echo cancellation: use push to talk, or the robot may hear itself.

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

- Accuracy falls sharply below 10 dB SNR, STOP included. Do not treat voice as an emergency stop.
- "B" and "D" are sometimes confused in noise. The mission should say the destination back, so that
  it can be stopped.
- A misheard word after "to" can be taken for the name of a place not seen yet.

## Test and evaluate

```bash
python3 -m pytest src/rover_voice/test
python3 src/rover_voice/scripts/download_models.py --evaluation   # add --all-whisper to compare
PYTHONPATH=src/rover_voice python3 src/rover_voice/evaluation/evaluate.py --quick
```

Results of the last full run are in [`evaluation/results`](evaluation/results/results.md). The speech
is synthetic (Piper voices other than the robot's, with added noise), so treat the numbers as a
regression measure, not as accuracy for real people and microphones. The held-out phrasings were not
used to tune the parser, but were written by the same author.

## Models and licences

| Component | Used for | Licence |
|---|---|---|
| [Silero VAD](https://github.com/snakers4/silero-vad) v6.2 | speech detection | MIT |
| [Whisper](https://github.com/openai/whisper) `base.en`, converted by Systran | speech to text | MIT |
| [faster-whisper](https://github.com/SYSTRAN/faster-whisper), CTranslate2 | inference | MIT |
| [Piper](https://github.com/OHF-Voice/piper1-gpl) (`piper-tts`, includes espeak-ng) | speech synthesis | **GPL-3.0** |
| Voice `en_US-ljspeech-medium` ([LJ Speech](https://keithito.com/LJ-Speech-Dataset/)) | the robot's voice | public domain |

The robot's voice was chosen because its recordings are public domain, so it can appear in a public
video without conditions. `tts_node` imports the GPL-licensed Piper package: distributing an image
that contains it carries the GPL's obligations for Piper.

Voices used only by the evaluation (never shipped in the robot image): `libritts_r` (CC BY 4.0),
`alba` (CC BY 4.0), `northern_english_male` (CC BY-SA 4.0), `joe` (CC0), `norman`, `kristin` and
`john` (public domain). Licences are as stated in each voice's model card in
[rhasspy/piper-voices](https://huggingface.co/rhasspy/piper-voices).
