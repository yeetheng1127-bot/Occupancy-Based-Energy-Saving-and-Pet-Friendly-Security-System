# Occupancy-Based Energy-Saving and Pet-Friendly Security System

DERN2153 Microcontroller – Final Report project (ESP32 + Wokwi simulation + Blynk IoT).

This repository is a static GitHub Pages site showing the pinout table, Arduino sketch and Wokwi `diagram.json`.

## Files
- `index.html` – the web page
- `sketch.ino` – ESP32 Arduino code
- `diagram.json` – Wokwi circuit definition
- `lasttcpinout.csv` – pinout table (rendered on the page)

## Publish
Settings → Pages → Source: `Deploy from a branch` → Branch `main` / `(root)` → Save.
Your link will be `https://<username>.github.io/<repo-name>/`.

To preview locally, run `python -m http.server` in this folder and open http://localhost:8000
(opening `index.html` directly with file:// cannot load the data files).
