# SPM V2 FIRMWARE FOR TEENSY 4.1

## OVERVIEW

This is still an underdevelopment version of the firmware for the spm-v2 hardware platform, primarily characterized by its belt-driven design (as opposed to v1, spur-gear driven and future v3, direct-drive).

## HARDWARE

- teensy 4.1
- tmc2209 x3
- AM26LV32 x3
- 17HS15-1504D-E1K x3
- bno085
- esp32c6
- spm-v2 (not available for purchase)

## FIX THIS STUFF

### Teensystep4 locks up when writing 0 rpm to a motor
- currently implemented is a workaround, which writes a very low speed ('cutoff'). I believe this is the #1 current source of tracking error in the firmware
- This is a known bug in teensystep4; teensystep v3 just came out and I'll likely migrate to that in the near future

### Tune feedforward + pid controller (better)


### Formal homing sequence

### Add task-space feedback to controller

### 