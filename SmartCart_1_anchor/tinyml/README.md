# SmartCart TinyML - Level 1 (offline, simulation data)

Data: `gen.c` runs the real firmware control logic (`main/follow/follow_logic.c`) in 300 randomized
simulated runs (25 s each, 5 samples/s = 37,500 samples). This is SIMULATION data, not cart data.

    gcc -std=c11 -O2 -I../main/follow gen.c ../main/follow/follow_logic.c -lm -o gen && ./gen 300 > data.csv
    python3 train.py      # model A: full controller (wheel duties L, R)
    python3 train2.py     # model B: steering only (L-R) on moving samples

Inputs (8): UWB distance, phone azimuth, phone-upright flag, bearing rate, closing speed,
front/left/right ultrasonic. Model: MLP 8-16-16-2 (ReLU), 450 parameters.
Split: whole runs held out (240 train / 60 test) so neighbouring samples never leak.
Results: results.json, results_steering.json.
