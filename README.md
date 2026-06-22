# Visual Odometry in C

I built a complete monocular visual odometry pipeline in pure C, from scratch, without using OpenCV for any of the core algorithms. You give it two camera frames and it tells you how the camera moved between them: the rotation R and translation t.

It was a genuinely hard project. The most painful part was getting LAPACK's Fortran column-major memory layout.

---

## What It Does

Given two grayscale images of the same scene taken from slightly different positions, the pipeline outputs:
- **R** — a 3×3 rotation matrix describing how the camera rotated
- **t** — a 3×1 translation vector describing where the camera moved

The five stages are:

```
Frame 1 + Frame 2
       │
       ▼
  FAST-9 Corner Detection
  └─ 16-pixel Bresenham circle test around each candidate pixel
       │
       ▼
  Non-Maximum Suppression
  └─ Keep only the strongest corner within a 5px radius
       │
       ▼
  BRIEF 256-bit Binary Descriptors
  └─ 256 random pixel pair comparisons → stored as uint64_t[4]
       │
       ▼
  Hamming Distance Matching + Lowe's Ratio Test
  └─ best_dist / second_best_dist < 0.75 to filter bad matches
       │
       ▼
  8-Point Algorithm + RANSAC (1000 iterations)
  └─ Sampson distance inlier counting → Essential Matrix E
       │
       ▼
  SVD Decomposition + Cheirality Check
  └─ 4 candidate (R, t) pairs → pick the one with points in front
       │
       ▼
  Camera Pose: R (3×3) + t (3×1)
```

---

## Dependencies

```bash
sudo apt install gcc make liblapack-dev libopenblas-dev imagemagick
```

No OpenCV. The only external dependency for math is LAPACK/OpenBLAS for SVD.

---

## Build

```bash
git clone https://github.com/AdityaSaini06/vo_project.git
cd vo_project
make
```

---

## Running It

```bash
./vo image1.pgm image2.pgm camera.txt
```

Images need to be in **PGM grayscale** format. If you have a JPG or PNG:

```bash
convert your_image.jpg -colorspace gray image1.pgm
```

The `camera.txt` file holds your camera intrinsics on one line — `fx fy cx cy`:

```
800.0 800.0 540.0 540.0
```

If you haven't calibrated your camera, a reasonable starting point is `fx = fy = 0.8 × image_width` and `cx = cy = image_width / 2`. Results will be approximate but the pipeline will work.

After every run, `matches.ppm` is saved automatically. To view it:

```bash
convert matches.ppm matches.jpg
```

---

## Sample Output

```
Intrinsics: fx=800.0 fy=800.0 cx=540.0 cy=540.0
Image1: 2670 keypoints after NMS
Image2: 2679 keypoints after NMS
Matches: 2626
RANSAC inliers: 2626 / 2626
Rotation:
  [ 1.0000  0.0000  0.0001]
  [-0.0000  1.0000 -0.0012]
  [-0.0001  0.0012  1.0000]
Translation: [0.9992 0.0371 0.0122]
```

Rotation near identity + translation pointing mostly in x — correctly identifying a pure horizontal shift.

---

## Results

I tested it on several synthetic image pairs generated from the same base image using ImageMagick. Here's how it held up:

| Test | Keypoints | Matches | Inliers | Outcome |
|---|---|---|---|---|
| Brightness change | 896 / 1013 | 754 | 754 / 754 | ✅ |
| Pure translation | 2670 / 2679 | 2626 | 2626 / 2626 | ✅ |
| 5° rotation | 2670 / 2459 | 999 | 999 / 999 | ✅ |
| 10% zoom | 2670 / 2143 | 802 | 800 / 802 | ✅ |
| Large rotation | 896 / 953 | 130 | — | ❌ sanity check* |
| Completely different scene | 896 / 27088 | 5 | — | ❌ rejected |

*The large rotation case is correctly rejected — BRIEF isn't rotation invariant so matches degrade, and the 45° sanity threshold flags anything implausible for consecutive frames.

---

## Match Visualizations

Each image shows two frames side by side with lines connecting matched keypoint pairs.

### Brightness change — 754 matches
Dense horizontal lines. BRIEF handles illumination variation well.

![Brightness](BRIGHTNESS.png)

### Scale change — 802 matches
Correspondences stay consistent across a 10% zoom difference.

![Scaling](SCALING.png)

### 5° rotation — 999 matches
Lines are slightly diagonal, consistent with the applied rotation.

![Rotation](ROTATION.png)

### Pure translation — 2626 matches
Nearly horizontal lines, 100% inlier ratio. Best case for this pipeline.

![Translation](TRANSLATION.png)

### Completely different scene — 0 matches
Zero correspondences. Correctly rejected before geometry even runs.

![Different scenes](DIFF_IMAGES.png)

---

## Project Structure

```
vo_project/
├── Makefile
├── main.c                ← entry point, wires everything together
├── camera.txt            ← intrinsics: fx fy cx cy
├── include/
│   ├── image.h
│   ├── detector.h
│   ├── matcher.h
│   └── geometry.h
└── src/
    ├── image.c           ← PGM load/save, pixel access, draw utils
    ├── detector.c        ← FAST-9, NMS, keypoint visualization
    ├── matcher.c         ← BRIEF, Hamming matching, match visualization
    └── geometry.c        ← normalization, 8-pt+RANSAC, SVD, pose recovery
```

---

## Things I Learned the Hard Way

**LAPACK column-major layout** — LAPACK is written in Fortran and stores matrices column by column. If you feed it a C row-major matrix directly, the SVD comes out wrong and your rotation matrix is garbage. The fix is storing `A[col * num_rows + row]` and reading `U[i][j] = ue[j*3 + i]`. Took me longer than I'd like to admit.

**Two-call LAPACK workspace query** — `dgesvd_` doesn't know how much scratch space it needs until you ask. You call it once with `lwork = -1`, it tells you the optimal size, then you allocate and call again.

**VPATH + `$<` in Makefiles** — `VPATH` helps Make find source files in subdirectories, but the compiler still gets the literal filename from your rule unless you use `$<`.

**AddressSanitizer** — `-fsanitize=address` caught a heap buffer overflow inside LAPACK's `dlacpy_` that was caused by the column-major bug.

---

## Limitations

- BRIEF is not rotation invariant — performance drops significantly beyond ~15° in-plane rotation
- No image pyramid, so scale changes beyond ~20% reduce match quality
- Processes one image pair at a time — no trajectory accumulation yet
- Works best with calibrated camera intrinsics

---

## References

- Rosten & Drummond, *Machine Learning for High-Speed Corner Detection*, ECCV 2006
- Calonder et al., *BRIEF: Binary Robust Independent Elementary Features*, ECCV 2010
- Lowe, *Distinctive Image Features from Scale-Invariant Keypoints*, IJCV 2004
- Nistér, *An Efficient Solution to the Five-Point Relative Pose Problem*, IEEE TPAMI 2004
- Hartley & Zisserman, *Multiple View Geometry in Computer Vision*, Cambridge 2003
- Fischler & Bolles, *Random Sample Consensus*, Commun. ACM 1981

---