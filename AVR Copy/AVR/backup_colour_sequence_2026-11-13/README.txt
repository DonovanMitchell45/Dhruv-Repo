The funnel's COLOUR SEQUENCE version (Green/Blue first 30 deg, then 60 deg steps the same
way, Red button, 0-360 wrap), saved 2026-11-13 before going back to the committed
"Green / Blue: out and back" version (git commit d63ef27) that worked 11-05 to 11-07.
To use it again, copy these files back:
  servo_control.py -> backend/flows/   app.py -> backend/   dashboard.html -> frontend/
  test_avr.py -> backend/
Note: the drone refuses angles above 180 ("Invalid angle. Must be between 0 and 180").
