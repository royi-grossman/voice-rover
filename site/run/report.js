// What the benchmark judged, unchanged: report.json of the same run.
window.REPORT = {
 "variant": 0,
 "input": "audio",
 "world": "high",
 "first": "area c",
 "second": "area a",
 "seed": 1,
 "voice": {
  "sentences": 9,
  "understood_first_try": 9,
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
    "heard": "Go to Area A.",
    "understood": true,
    "attempt": 1
   },
   {
    "said": "pause",
    "heard": "Pause.",
    "understood": true,
    "attempt": 1
   },
   {
    "said": "carry on",
    "heard": "Carry on.",
    "understood": true,
    "attempt": 1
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
 "steps_passed": 6,
 "steps_total": 6,
 "collisions": [],
 "camera": {
  "pictures": 2532,
  "images": 2533,
  "depth": 2533,
  "blind": []
 },
 "people_observed": [
  "person_1",
  "person_2"
 ],
 "sim_seconds": 253.2,
 "real_time_factor": 0.27,
 "driven_m": 108.5,
 "audio_out_samples": 549888,
 "plans": 851,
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
   "error_m": 0.78,
   "was_known": false,
   "explored": true,
   "said_not_seen": true,
   "said_arrived": true,
   "ok": true,
   "seconds": 123.2,
   "driven_m": 54.5,
   "min_clearance_m": 0.272,
   "closest_to": "rack_2",
   "speed_when_closest": 0.6,
   "min_person_clearance_moving_m": 0.476
  },
  {
   "step": "stop on the way to area a",
   "ok": true,
   "moving_when_said": true,
   "reaction_s": 0.44,
   "reaction_from_first_word_s": 0.44,
   "travel_after_word_m": 0.18,
   "drift_m": 0.0,
   "seconds": 10.5,
   "driven_m": 1.8,
   "min_clearance_m": 0.65,
   "closest_to": "wall_east",
   "speed_when_closest": 0.0,
   "min_person_clearance_moving_m": 4.699
  },
  {
   "step": "go to area a, pause, carry on",
   "ok": true,
   "error_m": 0.42,
   "pause_reaction_s": 0.51,
   "seconds": 40.5,
   "driven_m": 16.8,
   "min_clearance_m": 0.263,
   "closest_to": "person_1",
   "speed_when_closest": 0.13,
   "min_person_clearance_moving_m": 0.274
  },
  {
   "step": "remember the coffee corner",
   "ok": true,
   "map_error_m": 0.02,
   "seconds": 1.1,
   "driven_m": 0.0,
   "min_clearance_m": 0.321,
   "closest_to": "wall_north",
   "speed_when_closest": 0.0,
   "min_person_clearance_moving_m": null
  },
  {
   "step": "go back home",
   "ok": true,
   "error_m": 0.02,
   "seconds": 41.5,
   "driven_m": 18.2,
   "min_clearance_m": 0.321,
   "closest_to": "wall_north",
   "speed_when_closest": 0.0,
   "min_person_clearance_moving_m": 0.909
  },
  {
   "step": "go to the coffee corner",
   "ok": true,
   "error_m": 0.18,
   "seconds": 36.5,
   "driven_m": 17.2,
   "min_clearance_m": 0.244,
   "closest_to": "sign_1",
   "speed_when_closest": 0.07,
   "min_person_clearance_moving_m": 0.65
  }
 ],
 "robot_said": [
  [
   6.7,
   "I haven't seen area C yet. I'll look for it."
  ],
  [
   58.5,
   "I found area B."
  ],
  [
   94.0,
   "I found area A."
  ],
  [
   118.5,
   "Found area C. Heading there now."
  ],
  [
   127.2,
   "I've arrived at area C."
  ],
  [
   130.25,
   "Heading to area A."
  ],
  [
   136.0,
   "Stopping."
  ],
  [
   140.4,
   "Heading to area A."
  ],
  [
   142.94,
   "Pausing."
  ],
  [
   145.9,
   "Carrying on."
  ],
  [
   178.27,
   "I've arrived at area A."
  ],
  [
   181.44,
   "Got it. This is coffee corner."
  ],
  [
   182.06,
   "Heading home."
  ],
  [
   207.0,
   "I found charging station."
  ],
  [
   221.1,
   "I'm back where I started."
  ],
  [
   223.4,
   "Heading to coffee corner."
  ],
  [
   257.1,
   "I've arrived at coffee corner."
  ]
 ],
 "crashed_processes": [],
 "passed": true
};
