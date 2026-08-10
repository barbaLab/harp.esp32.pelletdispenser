# Camera pellet detector

The detector uses image differencing to localize a region of interest and TensorFlow Lite Micro to classify pellet state.

## Processing pipeline

1. Capture a grayscale 160 × 120 frame; discard the first framebuffer and use the second.
2. Compare it with a saved background using an absolute-difference threshold of 100.
3. Compute the changed-pixel centroid.
4. Extract/prepare a 48 × 48 signed 8-bit model input around the relevant region.
5. Invoke the embedded TensorFlow Lite Micro model.
6. Store the argmax class and its score.
7. emit an event on `DETECTOR_OPERATION`; the host reads class and confidence.

The tensor arena is 40 KiB and is allocated in PSRAM.

## Required operating sequence

Capture a background before requesting detection. The background should represent the empty, stable dispenser under the same lighting and camera position used for inference. Then request a one-shot or enable 500 ms monitoring.

If detection is requested before a background/previous centroid exists, the current code can reach inference without refreshing the input tensor.

## Results

The class register reports Invalid, Multiple, NoPellet, Single, or Unknown. Confidence is the largest model output score. No firmware threshold converts low confidence to Unknown, so host software should define and validate a policy for uncertain results.

## Environmental constraints

Background subtraction is sensitive to illumination, camera movement, occlusion, vibration, and dispenser wear. Validate the model across expected pellets, lighting, contamination, and mechanical tolerances.

## Current lifecycle limitations

- Detector reset frees some image buffers but retains interpreter/tensor-arena allocations before initialization is attempted again.
- PSRAM is required for the arena.
- The monitor task uses a single-slot queue; busy requests are ignored.