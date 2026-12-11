# On-board fault detection (ML)

The final software goal is machine learning running on the STM32. This folder holds the first complete pipeline for that: a small neural network that watches IMU vibration and motor commands and reports whether the aircraft looks **healthy**, has a **damaged propeller**, or has a **weak motor**.

The detector only advises. It never commands the motors. Its output is for logging, warnings and the failsafe logic to consider. Flight control stays in the tested PID code.

Everything currently runs on **simulated** data. The pipeline is built so that real logs can replace the simulator once the IMU and motors are on the bench.

## How it fits together

```text
simulated flight (C)               real flight logs (C, from January)
quad model + sensor model           LSM6DSO raw samples + motor commands
            \                                  /
             fault_features.c  (same C code on the Mac and the STM32)
                         |
                         v
     generate_fault_dataset  ->  CSV, one row per 0.256 s window
                         |
                         v
     train_fault_model.py  (Python, scikit-learn, on the Mac)
                         |
                         v
     src/ml/fault_model_weights.h  (generated, committed)
                         |
                         v
     fault_detector.c  ->  runs in CTest on the Mac, and on the STM32
```

The features come from the same C file in training and on the chip, so the model always sees inputs computed in the same way.

## Rebuild the model

From the repository root, after building in CLion or with CMake:

```bash
python3 -m pip install -r software/ml/requirements.txt

mkdir -p data
build/software/flight-controller/generate_fault_dataset 200 1      > data/train.csv
build/software/flight-controller/generate_fault_dataset 60 100000  > data/test.csv

python3 software/ml/train_fault_model.py --train data/train.csv --test data/test.csv
```

In CLion the tool is in `cmake-build-debug/software/flight-controller/` instead of `build/...`.

The two seed ranges never overlap, so the test flights are never seen in training. The script rewrites `fault_model_weights.h` and `results.md`. Rebuild and run CTest afterwards. `test_fault_detector` checks that the C network gives the same probabilities as Python, and flies 15 fresh simulated flights through the whole stack.

`data/` is ignored by git, because the CSVs can be regenerated in a couple of seconds.

## Current results

See [results.md](results.md). On held-out simulated flights, about 96 % of 0.256-second windows are classified correctly, and about 99 % of flights are classified correctly by majority vote. The network has 323 parameters (about 1.3 KB). One prediction takes under a microsecond on a laptop. Expect tens of microseconds on the STM32, which is small beside the 1 ms control period. Measure it on the chip, as was done for the tilt replay.

**These numbers describe the simulator, not the aircraft.** The simulated faults are cleaner than real ones. Accuracy will drop on real data, and that drop is the interesting result to report.

## Moving to real data

1. Log at the full IMU rate: `Lsm6dsoRaw` counts, the four motor commands and a timestamp. Raw counts let the conversion be redone later.
2. Record labelled sessions on the guarded rig: healthy props, a deliberately unbalanced prop on each corner (a small piece of tape on one blade), and a motor limited in firmware to imitate weakness. Note the label for each session.
3. Feed the logs through `fault_features.c` (a small C tool like `generate_fault_dataset` that reads the log instead of simulating) to get the same CSV format.
4. Train on a mix of simulated and real data, and keep whole sessions out for testing.

## Possible next steps

- Add a frequency feature (for example a small FFT or Goertzel filter at the rotor frequency) to tell which corner is faulty.
- Compare against a plain threshold on vibration energy. If the network cannot clearly beat it, report that honestly.
- Try ST's X-CUBE-AI or TensorFlow Lite Micro with CMSIS-NN for larger models, and compare their speed with this hand-written C.
