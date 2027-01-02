# Calibrate the body camera to the picker

Works for any tool that can touch a mark and tell its own position: an arm, or a nozzle on a rail. About 20 minutes. Tested on
rendered pictures only so far. Repeat it whenever the camera or the tool has been moved or bumped.

**You need:** the camera and the tool fixed to the same table or cart, a printer, a pointed tip for the tool, and something stiff for the board.

1. **Print** the board at 100 %, without "fit to page": `python scripts/calibrate.py board --out board.pdf`. The line at the bottom must
   measure 100 mm. Glue the page to a flat board.
2. **Save the lens numbers** in `lens.json`, for the picture size you use (OAK camera, DepthAI v2, not run yet):

   ```python
   import depthai as dai, json
   W, H = 1920, 1440
   with dai.Device() as d:
       c = d.readCalibration()
       K, k = c.getCameraIntrinsics(dai.CameraBoardSocket.CAM_A, W, H), c.getDistortionCoefficients(dai.CameraBoardSocket.CAM_A)
   json.dump(dict(width=W, height=H, fx=K[0][0], fy=K[1][1], cx=K[0][2], cy=K[1][2], dist=k), open("lens.json", "w"))
   ```
3. **Lay the board** flat where the tool picks, all of it in view and without glare. Take a picture, `place1.png`. Don't move the board.
4. **Touch crosses** 1 to 5 with the tip, always coming from the same side. Write what the tool reads, in mm, to `touches1.csv`:

   ```
   cross,x,y,z
   1,412.0,105.5,0.0
   ```
5. **Move the board** to the other end of the tool's area, turned by about 90 degrees, and repeat steps 3 and 4 as `place2.png` and `touches2.csv`.
6. **Solve:** `python scripts/calibrate.py solve --lens lens.json --shot place1.png touches1.csv --shot place2.png touches2.csv --out camera.json`.
   The worst left-out cross should be within 3 mm for jaws. For a nozzle that tolerates 10 mm, `--limit 6` is enough.
7. **Check** at a new place: `python scripts/calibrate.py check --camera camera.json --picture new.png` prints where each cross should be. Send the
   tool there. It should land on the cross.

**On a cart:** do the same on the cart, on flat ground, with the wheels blocked and the cart's normal load. Use x forward, y left and z up.
If the cart tilts on its tyres when it is loaded, repeat step 7 with and without the load.
