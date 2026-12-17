# PID tuning page

`index.html` is the phone page for live PID tuning (KP, KI, KD sliders, link and motor status, KILL button). The same page is built into `Quadcopter_Tuning.ino`, so on the real drone it is served by the ESP32 over its own WiFi access point.

It only works while the phone is connected to the quadcopter's ESP32, so it cannot be opened from the internet.

## Try it without the drone
`mock_server.py` pretends to be the ESP32 so you can test the page on a PC:

```
python3 mock_server.py
```
Then open `http://localhost:8000` in a browser (or use the address it prints for a phone on the same WiFi).
