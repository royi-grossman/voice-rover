// What the benchmark judged, unchanged: report.json of the same run.
window.REPORT = {
 "variant": 0,
 "input": "audio",
 "world": "high",
 "first": "area c",
 "second": "area a",
 "seed": 1,
 "voice": {
  "sentences": 7,
  "understood_first_try": 6,
  "utterances": [
   {
    "said": "go to area c",
    "heard": "Go to Area C.",
    "understood": true,
    "attempt": 1
   },
   {
    "said": "go to area a",
    "heard": "Go to Area A.",
    "understood": true,
    "attempt": 1
   },
   {
    "said": "stop",
    "heard": "<stop keyword>",
    "understood": true,
    "attempt": 1
   },
   {
    "said": "go to area a",
    "heard": "Good rare, eh?",
    "understood": false,
    "attempt": 1
   },
   {
    "said": "go to area a",
    "heard": "Good to Area, eh?",
    "understood": false,
    "attempt": 2
   },
   {
    "said": "go to area a",
    "heard": "Good to Area A.",
    "understood": false,
    "attempt": 3
   },
   {
    "said": "remember this spot as the coffee corner",
    "heard": "Remember this spot as the coffee corner.",
    "understood": true,
    "attempt": 1
   },
   {
    "said": "go back home",
    "heard": "Go back home.",
    "understood": true,
    "attempt": 1
   },
   {
    "said": "go to the coffee corner",
    "heard": "Go to the coffee corner.",
    "understood": true,
    "attempt": 1
   }
  ]
 },
 "steps_passed": 5,
 "steps_total": 6,
 "collisions": [],
 "camera": {
  "pictures": 2265,
  "images": 2266,
  "depth": 2265,
  "blind": []
 },
 "people_observed": [
  "person_1",
  "person_2"
 ],
 "sim_seconds": 226.5,
 "real_time_factor": 0.28,
 "driven_m": 99.1,
 "audio_out_samples": 684032,
 "plans": 709,
 "places": [
  "area a",
  "area b",
  "area c",
  "charging station",
  "coffee corner",
  "home"
 ],
 "steps": [
  {
   "step": "go to unseen area c",
   "error_m": 0.49,
   "was_known": false,
   "explored": true,
   "said_not_seen": true,
   "said_arrived": true,
   "ok": true,
   "seconds": 110.5,
   "driven_m": 51.3,
   "min_clearance_m": 0.242,
   "closest_to": "person_2",
   "speed_when_closest": 0.44,
   "min_person_clearance_moving_m": 0.242
  },
  {
   "step": "stop on the way to area a",
   "ok": true,
   "moving_when_said": true,
   "reaction_s": 0.44,
   "reaction_from_first_word_s": 0.44,
   "travel_after_word_m": 0.17,
   "drift_m": 0.0,
   "seconds": 10.7,
   "driven_m": 1.8,
   "min_clearance_m": 0.363,
   "closest_to": "wall_east",
   "speed_when_closest": 0.0,
   "min_person_clearance_moving_m": 8.611
  },
  {
   "step": "go to area a, pause, carry on",
   "ok": false,
   "why": "never understood 'go to area a'",
   "seconds": 9.1,
   "driven_m": 0.0,
   "min_clearance_m": 1.589,
   "closest_to": "wall_east",
   "speed_when_closest": 0.0,
   "min_person_clearance_moving_m": null
  },
  {
   "step": "remember the coffee corner",
   "ok": true,
   "map_error_m": 0.06,
   "seconds": 0.6,
   "driven_m": 0.0,
   "min_clearance_m": 1.589,
   "closest_to": "wall_east",
   "speed_when_closest": 0.0,
   "min_person_clearance_moving_m": null
  },
  {
   "step": "go back home",
   "ok": true,
   "error_m": 0.08,
   "seconds": 48.5,
   "driven_m": 23.2,
   "min_clearance_m": 1.215,
   "closest_to": "wall_west",
   "speed_when_closest": 0.08,
   "min_person_clearance_moving_m": 1.685
  },
  {
   "step": "go to the coffee corner",
   "ok": true,
   "error_m": 0.17,
   "seconds": 47.1,
   "driven_m": 22.8,
   "min_clearance_m": 0.349,
   "closest_to": "person_2",
   "speed_when_closest": 0.53,
   "min_person_clearance_moving_m": 0.349
  }
 ],
 "robot_said": [
  [
   7.3,
   "I haven't seen area C yet. I'll look for it."
  ],
  [
   13.0,
   "I found charging station."
  ],
  [
   55.0,
   "I found area A."
  ],
  [
   78.0,
   "I found area B."
  ],
  [
   107.5,
   "Found area C. Heading there now."
  ],
  [
   115.3,
   "I've arrived at area C."
  ],
  [
   118.0,
   "Heading to area A."
  ],
  [
   124.4,
   "Stopping."
  ],
  [
   128.4,
   "Sorry, I didn't catch that. Could you say it again?"
  ],
  [
   130.8,
   "Sorry, I didn't catch that. Could you say it again?"
  ],
  [
   133.1,
   "Sorry, I didn't catch that. Could you say it again?"
  ],
  [
   135.04,
   "Stopping."
  ],
  [
   137.7,
   "Got it. This is coffee corner."
  ],
  [
   138.1,
   "Heading home."
  ],
  [
   184.2,
   "I'm back where I started."
  ],
  [
   186.8,
   "Heading to coffee corner."
  ],
  [
   231.57,
   "I've arrived at coffee corner."
  ]
 ],
 "crashed_processes": [],
 "passed": false
};
