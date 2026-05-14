# virtual-ais-clock

Python tools for generating simulated AIS and NMEA 0183 data.

<img width="1044" height="755" alt="Image" src="https://github.com/user-attachments/assets/9d0b8490-b3ae-4874-bdf3-d26178d0eff8" />

## Files

- `virtual_ais_clock.py`  
  Generate virtual AIS targets that look like an analog clock.

- `virtual_ais_clock_nmea_combined.py`  
  Output both virtual AIS clock targets and own-ship NMEA sentences.

- `nmea_position_output.py`  
  Output standard NMEA 0183 GPS position sentences to a serial port.

## Notes

- No RF is transmitted.
- These tools only generate text-based NMEA/AIS sentences on a PC.
- Useful for OpenCPN tests, serial input tests, and lab experiments.

## Requirement

```bash
pip install pyserial
```
