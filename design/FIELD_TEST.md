# First field test: cigarette butts on a sidewalk in Israel

**Setup:** one arm with the needle hand, the body camera and the computer **on a cart pushed by hand**. The driving base comes afterwards, because the arm is the weak spot and no base is chosen yet. No radio, grass, curbs or gripper changes.

**Goal:** 90% of the butts on 3 x 10 m of dry, flat sidewalk end up in the bin, in 3 runs, with no contact with people or objects. Butts in joints and cracks are counted separately.

## Order of work

Each step has a check that must pass before money is spent on the next.

| # | Step | Buy | Check |
|---|---|---|---|
| 1 | Train the detector on a GPU (Colab) | | found and wrong-grab rates on the real-photo test set |
| 2 | Film the ground ([guide](../vision/RECORDING.md)) | | detector tested on your clips; retrain if it finds under 90% of butts in a full pass |
| 3 | Weigh, measure and squeeze 30 real butts | small scale | replaces guesses in the simulation |
| 3b | Needles by hand in 60 dry butts (`TEST_PLAN.md` in `arms`, step 1) | | holds 18 of 20 of each kind, and comes off cleanly |
| 4 | One servo with a stick, then one printed joint in the sun (`TEST_PLAN.md`, steps 2 and 3) | $27 plus a 12 V supply (₪128), then about $10 of plastic | play closed to 0.2 degrees; dead band and lag measured; 60 C or less; joint bends 0.5 mm or less |
| 5 | Camera and computer on a stand 77 cm high | $828 | finds butts live; speed and heat of the computer; depth still right in direct midday sun, which the maker gives no figure for |
| 6 | Our printed arm on a table, with a camera at the tip, calibrated to the body camera | about $450 in all for butts; cans add about $61 for the rake and a second elbow servo (estimates, landed) | aim within 6 mm in 19 of 20 tries with the tweezer, 3 mm with needles; 18 of 20 butts picked, and 9 of 10 empty cans with the rake |
| 7 | The same arm, camera and computer on a hand cart, stopped for each pick | cart about $220, battery not priced yet | 45 of 50 butts on a real sidewalk, in sun and shade; before going out: needles stay in when the main computer is switched off or restarted (D19) |
| 8 | Driving base ([needs](DESIGN.md#what-a-base-must-do)) and wireless stop | about $490 to $670 with battery and stop (estimate) | drives straight; drift over 50 m logged; stop works at 30 m with the computer switched off |
| 9 | Everything together in a yard, then the sidewalk | | goal above |

Prices leave out shipping, import tax and VAT. Steps 7 and 8 are separate on purpose: step 7 is already a first field test.

Thin flat items (`HAND_TEST.md`) and picking from cracks come after this test.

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
