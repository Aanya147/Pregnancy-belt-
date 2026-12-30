# Pregnancy-belt-
The Pregnancy Abdominal Support Optimizer is a smart wearable belt that uses pressure sensors to monitor support distribution across the abdomen. It provides real-time feedback to help users adjust belt fit, aiming to improve comfort and reduce uneven pressure during different postures and activities.

## How it works

1. **Sense:** 8 force-sensitive resistors (2 per abdominal quadrant) measure how pressure is spread across the front panel.
2. **Process:** an ESP32 reads the sensors through an 8:1 multiplexer, and a 6-axis IMU tracks posture (sitting, standing, walking).
3. **Feedback:** if pressure is uneven, a small vibration motor alerts the wearer to adjust the straps.
