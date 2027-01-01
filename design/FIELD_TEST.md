# First field test: cigarette butts on a sidewalk in Israel

**Setup:** one rover with **one front arm** and a tweezer, the mast camera and the computer. No radio between rovers, no grass, no curbs, no gripper changes. This arm is the same part in the two-arm and the four-arm design, so nothing here depends on that choice.

**Goal:** 90% of the butts on 3 x 10 m of dry, flat sidewalk end up in the bin, in 3 runs, with no contact with people or objects. Butts in joints and cracks are counted separately.

## Order of work

Each step has a check that must pass before money is spent on the next.

| # | Step | Buy | Check |
|---|---|---|---|
| 1 | Train the detector on a GPU (Colab) | | found and wrong-grab rates on the real-photo test set |
| 2 | Film the ground ([guide](../vision/RECORDING.md)) | | detector tested on your clips; retrain if it finds under 90% of butts in a full pass |
| 3 | Weigh, measure and squeeze 30 real butts | small scale | replaces guesses in the simulation |
| 4 | Servo bench test (`BENCH_TEST.md` in `arms`) | about $165 | both servos pass level B |
| 5 | Camera and computer on a stand 77 cm high | $828 | finds butts live; speed and heat of the computer; depth still right in direct midday sun, which the maker gives no figure for |
| 6 | One arm on a table, calibrated to the camera | about $500 (estimate, half an arm pair without its wrist camera) | aim within 5 mm; 45 of 50 butts picked from a paving stone |
| 7 | Rover base, driven by remote first | $1,600 | drives straight; drift over 50 m logged; total mass weighed |
| 8 | Wireless stop, arm supply, battery, bin | not priced yet | stop works at 30 m with the computer switched off |
| 9 | Everything together in a yard, then the sidewalk | | goal above |

Prices leave out shipping, import tax and VAT. JPL says the rover takes at least 100 person-hours to build, so step 7 can start alongside step 4 if the base is wanted in any case.

Thin flat items (`HAND_TEST.md`) and the wrist camera for cracks come after this test.

## Conditions in Israel

Assumptions from general knowledge, to be confirmed on site.

| Condition | Consequence |
|---|---|
| Pavement is often interlocking paving stones with sandy joints, not large slabs with wide cracks | simulate narrow joints (2 to 8 mm) and slightly raised stones; film several sidewalks |
| Strong sun and hard shadows | film and test in full sun, low sun and shade. Check the depth camera in direct sun |
| Summer: 35 C air, ground far hotter | servo limit is set for a 35 C day; computer and battery need shade and airflow. Test in the morning |
| Winter: rain between dry days | test only on dry ground; electronics splash-proof before longer outings |
| Dust and sand | covers on gearboxes and couplings, lens cleaned before each run |
| Local look-alikes: sunflower seed shells, pine needles, carob and eucalyptus debris, olive stones | add them to the hard scenes and to the training photos |
| Radio between rovers | not needed for this test; the allowed band must be confirmed first |

## On the day

- Ask the owner or the municipality before working in a public place. Start in a private yard.
- One person holds the stop, a second keeps people, children and dogs at least 3 m away.
- Before each run: battery, lens, bin empty, stop tested, calibration checked on the printed marker.
- Record for each butt: seen, tried, binned, and why not. Keep camera video and arm logs of every run.
- Stop if a servo passes 60 C, the arm touches something it should not, or the ground gets wet.
